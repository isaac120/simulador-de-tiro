SIMULADOR DE TIRO - ESP32-S3 + camara OV5640 + LEDs rojos

Abrir simulador.bat           -> simulador (ventana del tirador + ventana del instructor)
Abrir simulador grabando.bat  -> igual, pero guarda cada cuadro y disparo en la carpeta "grabaciones"
Ver camara.bat                -> visor de la camara en modo "LEDs rojos" (para ajustar umbral y ver las luces)

Antes: cierra cualquier otro programa que use el puerto de la placa (COM7).
Requiere Python con: pip install pyserial pillow opencv-python numpy

Teclas del simulador: espacio = disparar (sin gatillo), C = calibrar centro, R = nueva serie,
M = mostrar/ocultar mira al tirador, X / Y = invertir ejes, F11 = pantalla completa del tirador.
La configuracion de la mira (2 senales, eje, inversiones) se guarda en config_mira.json.

firmware_panel_fw/panel_fw.ino: firmware de la placa (si se cargo otro, hay que volver a cargar este).
Placa en Arduino: ESP32S3 Dev Module, USB CDC On Boot = Enabled, PSRAM = OPI PSRAM, Flash 16MB,
Partition = 16M Flash (3MB APP/9.9MB FATFS). Core esp32 3.3.13.
