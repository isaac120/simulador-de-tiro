// Panel ESP32-S3 - fase 1. Protocolo por USB serie (COM nativo).
// Paquete: A5 5A | tipo u8 | largo u32 LE | payload | CRC16 LE (CCITT, init FFFF, sobre tipo+largo+payload)
// ESP32 -> PC: 0x01 STATUS, 0x02 EVENTO disparo, 0x03 FRAME (JPEG), 0x04 HELLO
//             0x05 PULSO (u16 ms, u32 total, u32 us medidos, u8 pin leido alto; ms=0: rechazado)
// PC -> ESP32: 0x81 PREVIEW(u8), 0x82 TAMANO(u8: 0=QQVGA 1=QVGA 2=VGA), 0x83 RESET_CONTADOR, 0x84 PING
//             0x87 EXPOSICION(u8 modo: 0=auto 1=manual 2=manual gris (IR), u16 exposicion, u8 ganancia 0-64)
//             0x88 REGISTRO(u16 dir, u8 valor): escribe un registro de la OV5640 y lo reaplica tras cambiar tamano
//             0x89 LEER_REGISTRO(u16 dir) -> responde 0x06 (u16 dir, u8 valor)   0x8A BORRAR_REGISTROS (vuelve a lo normal)
//             0x8B ZOOM(u8: 1 o 2), solo en VGA
//             0x85 PULSO_SOLENOIDE(u16 ms), 0x86 RETROCESO_AL_DISPARAR(u16 ms, 0=apagado)
#include "esp_camera.h"
#include "soc/gpio_reg.h"
#include "soc/gpio_periph.h"
#include "soc/io_mux_reg.h"
#include "esp_timer.h"
#include "driver/ledc.h"

#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM   4
#define SIOC_GPIO_NUM   5
#define PIN_GATILLO    14
#define PIN_SOLENOIDE  47          // base del TIP120 por 330 ohm, con 10k a GND
const uint16_t PULSO_MAX_MS = 60;  // limite de seguridad: nunca mas largo
const uint32_t PAUSA_MIN_MS = 500; // limite de seguridad: descanso entre pulsos
const bool BLOQUEADO_ES_ALTO = true;
const unsigned long ANTIRREBOTE_MS = 5, STATUS_MS = 100, PREVIEW_MS = 33;

struct __attribute__((packed)) Estado {
  uint32_t uptime_ms, heap_libre, psram_libre; float temp_c;
  uint16_t cpu_mhz; uint8_t motivo_reset, cam_ok;
  uint16_t fps10, ancho, alto; uint32_t disparos, gpio_lo, gpio_hi;
  uint8_t preview, crudo, estable, pulsos;
};

bool camOk = false, camEncendida = false, preview = false, estable = false, ultimaLectura = false;
unsigned long tCambio = 0, tStatus = 0, tFrame = 0, disparos = 0;
esp_err_t camErr = ESP_OK;
uint16_t fps10 = 0, ancho = 320, alto = 240; uint32_t framesVentana = 0; unsigned long tFps = 0;

// ---- solenoide: lo apaga un temporizador de hardware, aunque loop() este ocupado
esp_timer_handle_t timerSolenoide = nullptr;
volatile bool pulsoActivo = false, pulsoTerminado = false;
volatile int64_t usInicio = 0, usFin = 0;
uint32_t pulsos = 0; uint16_t msPulso = 0, msRetroceso = 0;
uint8_t pinSubio = 0;   // lectura real del pin durante el ultimo pulso

void apagarSolenoide(void *) {
  digitalWrite(PIN_SOLENOIDE, LOW);
  usFin = esp_timer_get_time(); pulsoActivo = false; pulsoTerminado = true;
}
void enviar(uint8_t tipo, const uint8_t *p, uint32_t n);
void avisarPulso(uint16_t ms, uint32_t us) {
  uint8_t e[11]; memcpy(e, &ms, 2); memcpy(e + 2, &pulsos, 4); memcpy(e + 6, &us, 4); e[10] = ms ? pinSubio : 0;
  enviar(0x05, e, sizeof(e));
}
void pulsoSolenoide(uint16_t ms) {
  if (ms == 0 || !timerSolenoide) return;
  if (ms > PULSO_MAX_MS) ms = PULSO_MAX_MS;
  if (pulsoActivo || (usFin && esp_timer_get_time() - usFin < PAUSA_MIN_MS * 1000LL)) { avisarPulso(0, 0); return; }
  pulsoActivo = true; usInicio = esp_timer_get_time();
  // primero se programa el apagado; si falla, no se enciende
  if (esp_timer_start_once(timerSolenoide, ms * 1000ULL) != ESP_OK) { pulsoActivo = false; return; }
  msPulso = ms; pulsos++;
  digitalWrite(PIN_SOLENOIDE, HIGH);
  delayMicroseconds(10);
  pinSubio = (REG_READ(GPIO_IN1_REG) >> (PIN_SOLENOIDE - 32)) & 1;
}

uint16_t crc16(const uint8_t *d, size_t n, uint16_t c = 0xFFFF) {
  while (n--) { c ^= (uint16_t)(*d++) << 8; for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (c << 1) ^ 0x1021 : (c << 1); }
  return c;
}
void enviar(uint8_t tipo, const uint8_t *p, uint32_t n) {
  uint8_t cab[7] = {0xA5, 0x5A, tipo, (uint8_t)n, (uint8_t)(n >> 8), (uint8_t)(n >> 16), (uint8_t)(n >> 24)};
  uint16_t c = crc16(cab + 2, 5); c = crc16(p, n, c);
  Serial.write(cab, 7); if (n) Serial.write(p, n);
  uint8_t t[2] = {(uint8_t)c, (uint8_t)(c >> 8)}; Serial.write(t, 2);
}
uint8_t expModo = 0, expGan = 0; uint16_t expValor = 0;
void aplicarExposicion() {
  if (!camEncendida) return;
  sensor_t *s = esp_camera_sensor_get();
  bool autom = expModo == 0;
  s->set_exposure_ctrl(s, autom); s->set_gain_ctrl(s, autom);
  s->set_whitebal(s, expModo != 2); s->set_awb_gain(s, expModo != 2);
  s->set_special_effect(s, expModo == 2 ? 2 : 0);   // 2 = escala de grises
  if (expModo == 2) {            // IR: si piden mas exposicion que lo que dura un cuadro, se alarga el cuadro (bajan los FPS)
    int vts = s->get_reg(s, 0x380e, 0xff) << 8 | s->get_reg(s, 0x380f, 0xff);
    if (expValor + 8 > vts) { s->set_reg(s, 0x380e, 0xff, (expValor + 8) >> 8); s->set_reg(s, 0x380f, 0xff, (expValor + 8) & 0xff); }
  }
  if (!autom) { s->set_aec_value(s, expValor); s->set_agc_gain(s, expGan); }
}
uint16_t regDir[12]; uint8_t regVal[12], nReg = 0;   // registros puestos a mano (pruebas de FPS)
void aplicarRegistros() {
  if (!camEncendida) return;
  sensor_t *s = esp_camera_sensor_get();
  for (int i = 0; i < nReg; i++) s->set_reg(s, regDir[i], 0xff, regVal[i]);
}
uint8_t zoom = 1;   // 2 = recorte central del sensor a la mitad (solo VGA): mismo 640x480 con el doble de detalle
void aplicarZoom() {
  if (!camEncendida || zoom != 2 || ancho != 640) return;
  sensor_t *s = esp_camera_sensor_get();
  // ventana central 1344x992 de 2624x1952, con binning 2x2: 672x496, menos margen = 640x480. Mismos tiempos de cuadro que VGA.
  s->set_res_raw(s, 640, 480, 1983, 1471, 16, 8, 2060, 984, 640, 480, true, true);
}
void tamano(uint8_t i) {
  framesize_t f = i == 0 ? FRAMESIZE_QQVGA : i == 2 ? FRAMESIZE_VGA : FRAMESIZE_QVGA;
  ancho = i == 0 ? 160 : i == 2 ? 640 : 320; alto = i == 0 ? 120 : i == 2 ? 480 : 240;
  if (camEncendida) esp_camera_sensor_get()->set_framesize(esp_camera_sensor_get(), f);
  aplicarZoom();
  aplicarExposicion();   // cambiar el tamano reinicia registros del sensor
  aplicarRegistros();
}
void iniciarCamara() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = 11; c.pin_d1 = 9; c.pin_d2 = 8; c.pin_d3 = 10; c.pin_d4 = 12; c.pin_d5 = 18; c.pin_d6 = 17; c.pin_d7 = 16;
  c.pin_xclk = XCLK_GPIO_NUM; c.pin_pclk = 13; c.pin_vsync = 6; c.pin_href = 7;
  c.pin_sccb_sda = SIOD_GPIO_NUM; c.pin_sccb_scl = SIOC_GPIO_NUM; c.pin_pwdn = -1; c.pin_reset = -1;
  c.xclk_freq_hz = 16000000; c.pixel_format = PIXFORMAT_JPEG; c.frame_size = FRAMESIZE_VGA;   // buffers para el tamano mayor
  c.jpeg_quality = 12; c.fb_count = 2; c.fb_location = CAMERA_FB_IN_PSRAM; c.grab_mode = CAMERA_GRAB_LATEST;
  camErr = esp_camera_init(&c);
  camEncendida = camErr == ESP_OK;
  if (camEncendida) { camOk = true; sensor_t *s = esp_camera_sensor_get(); s->set_vflip(s, 1); s->set_hmirror(s, 1); s->set_framesize(s, FRAMESIZE_QVGA); }
}
// La camara solo esta encendida mientras hay vista previa: apagada no se calienta.
void apagarCamara() {
  if (!camEncendida) return;
  sensor_t *s = esp_camera_sensor_get();
  s->set_reg(s, 0x3008, 0xff, 0x42);     // OV5640 en reposo (software standby)
  esp_camera_deinit(); camEncendida = false;
  ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, 0);   // sin reloj XCLK
  pinMode(XCLK_GPIO_NUM, OUTPUT); digitalWrite(XCLK_GPIO_NUM, LOW);
}
void encenderCamara() {
  if (camEncendida) return;
  iniciarCamara();
  if (camEncendida) tamano(ancho == 160 ? 0 : ancho == 640 ? 2 : 1);   // devuelve tamano y exposicion
}
void comando(uint8_t t, const uint8_t *p, uint32_t n) {
  if (t == 0x81 && n >= 1) { preview = p[0]; if (preview) encenderCamara(); else apagarCamara(); fps10 = 0; framesVentana = 0; tFps = millis(); }
  else if (t == 0x82 && n >= 1) tamano(p[0]);
  else if (t == 0x83) disparos = 0;
  else if (t == 0x87 && n >= 4) {
    expModo = p[0]; expValor = p[1] | p[2] << 8; expGan = p[3];
    if (camEncendida) tamano(ancho == 160 ? 0 : ancho == 640 ? 2 : 1);   // restaura la duracion normal del cuadro y aplica
  }
  else if (t == 0x88 && n >= 3) {
    uint16_t d = p[0] | p[1] << 8; int i = 0;
    while (i < nReg && regDir[i] != d) i++;
    if (i < 12) { regDir[i] = d; regVal[i] = p[2]; if (i == nReg) nReg++; }
    aplicarRegistros();
  }
  else if (t == 0x89 && n >= 2 && camEncendida) {
    uint16_t d = p[0] | p[1] << 8; sensor_t *s = esp_camera_sensor_get();
    uint8_t r[3] = {p[0], p[1], (uint8_t)s->get_reg(s, d, 0xff)}; enviar(0x06, r, 3);
  }
  else if (t == 0x8B && n >= 1) {
    zoom = p[0] == 2 ? 2 : 1;
    if (camEncendida) tamano(ancho == 160 ? 0 : ancho == 640 ? 2 : 1);
  }
  else if (t == 0x8A) { nReg = 0; if (camEncendida) tamano(ancho == 160 ? 0 : ancho == 640 ? 2 : 1); }
  else if (t == 0x85 && n >= 2) pulsoSolenoide(p[0] | p[1] << 8);
  else if (t == 0x86 && n >= 2) msRetroceso = p[0] | p[1] << 8;
  else if (t == 0x84) {   // HELLO + codigo de esp_camera_init
    char h[32]; int m = snprintf(h, sizeof(h), "HELLO cam=0x%x", (unsigned)camErr);
    enviar(0x04, (const uint8_t *)h, m);
  }
}
// Receptor de comandos (maquina de estados)
void leerComandos() {
  static uint8_t buf[16]; static uint8_t est = 0; static uint32_t n = 0, i = 0; static uint8_t tipo = 0, cab[4];
  while (Serial.available()) {
    uint8_t b = Serial.read();
    switch (est) {
      case 0: if (b == 0xA5) est = 1; break;
      case 1: est = (b == 0x5A) ? 2 : 0; break;
      case 2: tipo = b; i = 0; est = 3; break;
      case 3: cab[i++] = b; if (i == 4) { n = cab[0] | cab[1] << 8; i = 0; est = (n > sizeof(buf)) ? 0 : (n ? 4 : 5); i = 0; } break;
      case 4: buf[i++] = b; if (i == n) { i = 0; est = 5; } break;
      case 5: i++; if (i == 2) { comando(tipo, buf, n); est = 0; } break;
    }
  }
}
// Solo entradas: para que el panel lea el nivel real de los pines de las filas.
void prepararLecturaPines() {
  const int libres[] = {1, 2, 21, 41, 42};            // en bajo salvo que se conecten a 3V3
  for (int g : libres) pinMode(g, INPUT_PULLDOWN);
  pinMode(0, INPUT_PULLUP);                                // boton BOOT: bajo al presionar
  const int leer[] = {3, 15, 38, 39, 40, 43, 45, 46, PIN_SOLENOIDE};      // solo se activa la lectura
  for (int g : leer) PIN_INPUT_ENABLE(GPIO_PIN_MUX_REG[g]);
}
void setup() {
  pinMode(PIN_SOLENOIDE, OUTPUT); digitalWrite(PIN_SOLENOIDE, LOW);   // antes que nada
  esp_timer_create_args_t args = {}; args.callback = apagarSolenoide; args.name = "solenoide";
  if (esp_timer_create(&args, &timerSolenoide) != ESP_OK) timerSolenoide = nullptr;
  neopixelWrite(48, 0, 0, 0);
  pinMode(43, OUTPUT); digitalWrite(43, HIGH);
  Serial.begin(2000000); Serial.setTxTimeoutMs(20);
  pinMode(PIN_GATILLO, INPUT);
  iniciarCamara();        // se prueba al arrancar (cam_ok) y se apaga hasta que pidan vista previa
  apagarCamara();
  prepararLecturaPines();
  tFps = millis();
}
void loop() {
  unsigned long ahora = millis();
  leerComandos();
  // gatillo con antirrebote
  bool crudo = digitalRead(PIN_GATILLO) == HIGH, bloq = crudo == BLOQUEADO_ES_ALTO;
  if (bloq != ultimaLectura) { ultimaLectura = bloq; tCambio = ahora; }
  if (ahora - tCambio >= ANTIRREBOTE_MS && bloq != estable) {
    estable = bloq;
    if (estable) { pulsoSolenoide(msRetroceso); disparos++; uint32_t e[2] = {(uint32_t)disparos, (uint32_t)ahora}; enviar(0x02, (uint8_t *)e, 8); }
  }
  if (pulsoTerminado) { pulsoTerminado = false; avisarPulso(msPulso, (uint32_t)(usFin - usInicio)); }
  // vista previa (cada 33 ms como maximo = tope de 30 FPS; el ritmo real lo marca la camara)
  if (preview && camEncendida && ahora - tFrame >= PREVIEW_MS) {
    tFrame = ahora;
    camera_fb_t *fb = esp_camera_fb_get();
    if (fb) { enviar(0x03, fb->buf, fb->len); esp_camera_fb_return(fb); framesVentana++; }
    if (ahora - tFps >= 1000) { fps10 = framesVentana * 10000UL / (ahora - tFps); framesVentana = 0; tFps = ahora; }
  }
  // estado
  if (ahora - tStatus >= STATUS_MS) {
    tStatus = ahora;
    Estado s = {ahora, ESP.getFreeHeap(), ESP.getFreePsram(), temperatureRead(), (uint16_t)getCpuFrequencyMhz(),
      (uint8_t)esp_reset_reason(), (uint8_t)camOk, fps10, ancho, alto, (uint32_t)disparos,
      REG_READ(GPIO_IN_REG), REG_READ(GPIO_IN1_REG), (uint8_t)preview, (uint8_t)crudo, (uint8_t)estable, (uint8_t)pulsos};
    enviar(0x01, (uint8_t *)&s, sizeof(s));
  }
}
