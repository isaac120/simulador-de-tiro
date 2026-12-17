"""Simulador de tiro de prueba - ESP32-S3 + OV5640 + 3 o 4 LEDs rojos en las esquinas de la pantalla.
Dos ventanas: la del TIRADOR (blanco, va en la pantalla con los LEDs) y la del INSTRUCTOR (impactos, puntaje, camara).
Dispara con el gatillo real (evento 0x02 del firmware panel_fw). Para probar sin camara: clic en el blanco o barra espaciadora.
Requiere: pip install pyserial pillow opencv-python numpy. Cierra "Ver cámara" y el panel antes (comparten el puerto).
Teclas: F11 pantalla completa del tirador, K calibracion exacta (9 puntos), C ajuste rapido al centro, R nueva serie,
M mostrar/ocultar mira.

Calibracion exacta: la camara va en el canon, alineada mas o menos con el alza y el guion. Para que el impacto caiga
donde apuntan los organos de punteria, el tirador apunta con el alza y el guion a 9 puntos que aparecen en su pantalla
y dispara en cada uno. Con esas 9 parejas (lo que mide la camara -> donde apuntaba de verdad) se calcula una
correccion (homografia) que se guarda en config_mira.json. No centra los tiros: corrige la diferencia entre la camara
y la punteria, y despues cada tiro cae donde se apunto."""
import binascii, collections, ctypes, math, os, struct, sys, threading, time, tkinter as tk
import numpy as np, cv2
import serial
from PIL import Image, ImageTk
from ver_camara import buscar_puerto, enviar, calcular_mira, leer_config, guardar_config

EXPOSICION, GANANCIA, UMBRAL = 60, 0, 80           # exposicion y ganancia: las del modo "LEDs rojos" del visor
ROJEZ = 15                                         # cuanto mas rojo que verde que su alrededor debe ser un LED
RELOJ_RAPIDO = (0x3035, 0x21)                      # OV5640: divisor del reloj 4 -> 2 = ~16 FPS en vez de 8 (exposicion x2 para compensar)
ESTABILIZACION = 2                                 # 0 = temblor real sin filtrar; mas alto = mas estable (y mas lento)


class UnEuro:
    """Filtro "One Euro": quieto filtra mucho el temblor, al mover rapido casi no retrasa."""
    def __init__(s): s.x = None; s.dx = np.zeros(2); s.t = 0.0
    def __call__(s, u, v, nivel):
        t = time.time(); p = np.array([u, v])
        if nivel <= 0 or s.x is None or t - s.t > 0.3: s.x, s.dx, s.t = p, np.zeros(2), t; return u, v
        dt = max(1e-3, t - s.t); s.t = t
        a = lambda c: 1 / (1 + 1 / (2 * math.pi * c * dt))
        s.dx = a(1.0) * (p - s.x) / dt + (1 - a(1.0)) * s.dx
        al = np.array([a(c) for c in 2.0 / nivel + 1.5 * np.abs(s.dx)])
        s.x = al * p + (1 - al) * s.x
        return float(s.x[0]), float(s.x[1])
ANILLOS = 10
RETENCION = 0.3                                    # segundos que se conserva la mira si un cuadro pierde las luces
PUNTOS_CAL = [(x, y) for y in (0.15, 0.5, 0.85) for x in (0.15, 0.5, 0.85)]   # 9 puntos de la calibracion exacta
VENTANA_CAL = 0.5                                  # segundos de lecturas antes del disparo que se promedian en cada punto


def aplicar_h(H, u, v):
    """Aplica la homografia de calibracion a un punto (u, v)."""
    p = H @ np.array([u, v, 1.0])
    return float(p[0] / p[2]), float(p[1] / p[2])


def detectar_rojo(a, umbral):
    """Centros de las luces rojas, de la mas fuerte a la mas debil. Un LED lejano mide 2-4 px y sale casi blanco:
    se busca un punto pequeno mas rojo que lo que lo rodea, no un rojo puro."""
    rg = np.clip(a[..., 0].astype(np.int16) - a[..., 1], 0, 255).astype(np.uint8)
    punto = cv2.morphologyEx(rg, cv2.MORPH_TOPHAT, np.ones((11, 11), np.uint8))   # quita fondo y zonas grandes
    m = ((punto >= ROJEZ) & (a[..., 0] >= umbral)).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(cv2.dilate(m, np.ones((3, 3), np.uint8)), connectivity=8)
    r = []
    for i in range(1, n):
        x0, y0, an, al, area = st[i]
        if area > 150: continue                                  # demasiado grande para ser un LED
        caja = (slice(y0, y0 + al), slice(x0, x0 + an))
        mm = (lab[caja] == i) & (m[caja] > 0)
        w = punto[caja][mm].astype(np.float64)
        ys, xs = np.nonzero(mm)
        r.append((float(w.sum()), float(x0 + (xs * w).sum() / w.sum()), float(y0 + (ys * w).sum() / w.sum()), int(mm.sum())))
    return [(x, y, ar) for _, x, y, ar in sorted(r, reverse=True)]


class Camara(threading.Thread):
    """Lee la placa: cuadros JPEG -> punto de mira (u, v de 0 a 1) y eventos de gatillo."""
    def __init__(s, ser, al_disparar, cfg):
        super().__init__(daemon=True)
        s.ser, s.al_disparar, s.parar, s.cfg = ser, al_disparar, threading.Event(), cfg
        s.mira = None; s.luces = []; s.cuadro = None; s.fps = 0.0; s.t_mira = 0.0; s.grab = None; s.ncuadro = 0; s.filtro = UnEuro(); s.estab = ESTABILIZACION; s.umbral = UMBRAL; s.desconectada = False
        s.hist = collections.deque(maxlen=60)        # lecturas crudas (tiempo, u, v) para la calibracion

    def run(s):
        buf = bytearray(); n = 0; t0 = time.time()
        while not s.parar.is_set():
            try: buf += s.ser.read(s.ser.in_waiting or 1)
            except (serial.SerialException, OSError): s.desconectada = True; return
            while True:
                i = buf.find(b"\xA5\x5A")
                if i < 0: buf = buf[-1:]; break
                if i: del buf[:i]
                if len(buf) < 7: break
                largo = struct.unpack_from("<I", buf, 3)[0]
                if largo > 2_000_000: del buf[:2]; continue
                if len(buf) < 9 + largo: break
                if binascii.crc_hqx(bytes(buf[2:7 + largo]), 0xFFFF) != struct.unpack_from("<H", buf, 7 + largo)[0]:
                    del buf[:2]; continue
                tipo, datos = buf[2], bytes(buf[7:7 + largo]); del buf[:9 + largo]
                if tipo == 0x02:
                    s.al_disparar()
                    if s.grab: s.grab[1].write(f"{time.time():.3f};gatillo\n"); s.grab[1].flush()
                elif tipo == 0x03:
                    img = cv2.imdecode(np.frombuffer(datos, np.uint8), cv2.IMREAD_COLOR)
                    if img is None: continue
                    rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
                    luces = detectar_rojo(rgb, s.umbral)
                    if s.cfg["senales"] == 2: luces = luces[:2]   # un LED por lado: los 2 puntos mas fuertes
                    ap = calcular_mira(luces, rgb.shape[1], rgb.shape[0], s.cfg)
                    if ap:
                        u, v = ap[0], ap[1]
                        s.hist.append((time.time(), u, v))
                        if s.mira and abs(u - s.mira[0]) + abs(v - s.mira[1]) > 0.3: s.mira = None   # salto grande: sin suavizar
                        u, v = s.filtro(u, v, s.estab)
                        s.mira = (u, v); s.t_mira = time.time()
                    elif time.time() - s.t_mira > RETENCION: s.mira = None   # cortes breves: conserva la ultima mira
                    s.luces, s.cuadro = luces, rgb
                    if s.grab:                        # grabacion: cuadro tal cual + lo que se detecto
                        s.ncuadro += 1; open(os.path.join(s.grab[0], f"{s.ncuadro:05d}.jpg"), "wb").write(datos)
                        s.grab[1].write(f"{time.time():.3f};cuadro;{s.ncuadro};{len(luces)};"
                                        + "|".join(f"{x:.1f},{y:.1f},{a}" for x, y, a in luces) + ";"
                                        + (f"{ap[0]:.4f},{ap[1]:.4f}" if ap else "") + ";"
                                        + (f"{s.mira[0]:.4f},{s.mira[1]:.4f}" if s.mira else "") + "\n"); s.grab[1].flush()
                    n += 1
                    if time.time() - t0 >= 1: s.fps = n / (time.time() - t0); n = 0; t0 = time.time()


def monitores():
    """Rectangulos (x, y, ancho, alto) de cada monitor en Windows; el principal primero."""
    r = []
    try:
        Proc = ctypes.WINFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(ctypes.c_long * 4), ctypes.c_double)
        def cb(_h, _dc, rc, _d): x0, y0, x1, y1 = rc.contents; r.append((x0, y0, x1 - x0, y1 - y0)); return 1
        ctypes.windll.user32.EnumDisplayMonitors(None, None, Proc(cb), 0)
    except Exception: pass
    return sorted(r, key=lambda m: (m[0] != 0 or m[1] != 0))


class Simulador:
    def __init__(s, root):
        s.root = root; s.ser = None; s.cam = None
        s.impactos = []                       # (u, v, puntos) en coordenadas del blanco (0-1 de la ventana del tirador)
        s.calib = (0.0, 0.0); s.mostrar_mira = True; s.pendiente = 0; s.retroceso = tk.BooleanVar(value=False)
        s.mira_mouse = None; s.ultimo_disparo = 0.0
        s.cal = None                          # calibracion exacta en curso: {"i": punto, "med": [(u, v)...]}
        s.H = None                            # homografia guardada (camara -> punteria)

        # ---------- ventana del TIRADOR
        s.tir = tk.Toplevel(root); s.tir.title("Tirador"); s.tir.configure(bg="black")
        s.lienzo = tk.Canvas(s.tir, bg="#0b0f0b", highlightthickness=0); s.lienzo.pack(fill="both", expand=True)
        mons = monitores()
        if len(mons) > 1:                     # si hay segunda pantalla, el tirador va ahi en pantalla completa
            x, y, w, h = mons[1]; s.tir.geometry(f"{w}x{h}+{x}+{y}"); s.tir.after(300, lambda: s.tir.attributes("-fullscreen", True))
        else: s.tir.geometry("960x540+40+40")
        s.lienzo.bind("<Motion>", lambda e: setattr(s, "mira_mouse", (e.x / max(1, s.lienzo.winfo_width()), e.y / max(1, s.lienzo.winfo_height()))))
        s.lienzo.bind("<Leave>", lambda e: setattr(s, "mira_mouse", None))
        s.lienzo.bind("<Button-1>", lambda e: s.disparar(raton=True))

        # ---------- ventana del INSTRUCTOR: blanco grande a la izquierda, dos columnas a la derecha
        root.title("Instructor - simulador de tiro"); root.configure(bg="#111"); root.state("zoomed")   # del tamano de la pantalla
        osc = dict(bg="#111", fg="white")
        opc = tk.Frame(root, bg="#111"); opc.pack(side="right", padx=8, pady=8, anchor="n")     # columna de opciones
        der = tk.Frame(root, bg="#111"); der.pack(side="right", padx=8, pady=8, anchor="n")     # columna de camara y puntaje
        s.mini = tk.Canvas(root, bg="#0b0f0b", highlightthickness=1, highlightbackground="#444")
        s.mini.pack(side="left", fill="both", expand=True, padx=8, pady=8)
        s.vcam = tk.Label(der, bg="black", width=320, height=240); s.vcam.pack(anchor="w", pady=(0, 6))
        s.estado = tk.Label(der, text="conectando…", fg="#aaa", bg="#111", justify="left"); s.estado.pack(anchor="w")
        s.puntaje = tk.Label(der, text="0", font=("Segoe UI", 40, "bold"), **osc); s.puntaje.pack(anchor="w", pady=(10, 0))
        tk.Label(der, text="puntos", fg="#888", bg="#111").pack(anchor="w")
        s.lista = tk.Label(der, text="", font=("Consolas", 11), fg="#7CFC9A", bg="#111", justify="left"); s.lista.pack(anchor="w", pady=8)

        s.cfg = leer_config()
        if s.cfg.get("calibracion"): s.H = np.array(s.cfg["calibracion"], dtype=float)
        s.v_sen = tk.IntVar(value=s.cfg["senales"]); s.v_eje = tk.StringVar(value=s.cfg["eje"])
        s.v_ix = tk.BooleanVar(value=s.cfg["invertir_x"]); s.v_iy = tk.BooleanVar(value=s.cfg["invertir_y"])
        op = dict(selectcolor="#333", activebackground="#111", command=s.cambiar_config, **osc)
        ejes = tk.LabelFrame(opc, text=" Ejes de la mira ", fg="#FFD866", bg="#111", font=("Segoe UI", 10, "bold"), padx=8, pady=4)
        ejes.pack(anchor="w", fill="x")
        tk.Checkbutton(ejes, text="Invertir eje X  (tecla X)", variable=s.v_ix, font=("Segoe UI", 11), **op).pack(anchor="w")
        tk.Checkbutton(ejes, text="Invertir eje Y  (tecla Y)", variable=s.v_iy, font=("Segoe UI", 11), **op).pack(anchor="w")
        tk.Button(opc, text="Calibración exacta, 9 puntos (K)", command=s.empezar_cal, width=32, anchor="w",
                  bg="#FFD866", font=("Segoe UI", 10, "bold")).pack(anchor="w", pady=(6, 2))
        for t, f in (("Nueva serie (R)", s.nueva_serie), ("Ajuste rápido al centro (C)", s.calibrar), ("Borrar calibración", s.borrar_calib),
                     ("Mostrar/ocultar mira al tirador (M)", s.alternar_mira), ("Pantalla completa tirador (F11)", s.pantalla_completa)):
            tk.Button(opc, text=t, command=f, width=32, anchor="w").pack(anchor="w", pady=2)
        tk.Label(opc, text="Calibración exacta: el tirador apunta con alza y guion\na cada punto que aparece y dispara. Esc cancela.",
                 fg="#888", bg="#111", justify="left").pack(anchor="w", pady=(2, 0))
        tk.Checkbutton(opc, text="Retroceso (solenoide 30 ms)", variable=s.retroceso, command=s.enviar_retroceso,
                       selectcolor="#333", activebackground="#111", **osc).pack(anchor="w", pady=(6, 0))
        s.v_zoom = tk.BooleanVar(value=True)
        tk.Checkbutton(opc, text="Zoom 2x de la cámara  (tecla Z)", variable=s.v_zoom, command=s.enviar_zoom,
                       selectcolor="#333", activebackground="#111", **osc).pack(anchor="w")
        tk.Label(opc, text="Señales", **osc).pack(anchor="w", pady=(8, 0))
        tk.Radiobutton(opc, text="2 señales (LEDs juntos se promedian)", variable=s.v_sen, value=2, **op).pack(anchor="w")
        tk.Radiobutton(opc, text="3 o 4 LEDs en las esquinas", variable=s.v_sen, value=3, **op).pack(anchor="w")
        tk.Label(opc, text="Las 2 señales están", **osc).pack(anchor="w", pady=(6, 0))
        tk.Radiobutton(opc, text="izquierda y derecha (horizontal)", variable=s.v_eje, value="horizontal", **op).pack(anchor="w")
        tk.Radiobutton(opc, text="arriba y abajo (vertical)", variable=s.v_eje, value="vertical", **op).pack(anchor="w")
        tk.Label(opc, text="Umbral (más bajo = luces más débiles)", **osc).pack(anchor="w", pady=(6, 0))
        s.v_umb = tk.Scale(opc, from_=40, to=250, orient="horizontal", length=260, highlightthickness=0,
                           command=lambda v: setattr(s.cam, "umbral", int(v)) if s.cam else None, **osc)
        s.v_umb.set(UMBRAL); s.v_umb.pack(anchor="w")
        tk.Label(opc, text="Estabilización (0 = temblor real)", **osc).pack(anchor="w", pady=(6, 0))
        s.v_est = tk.Scale(opc, from_=0, to=10, orient="horizontal", length=260, highlightthickness=0,
                           command=lambda v: setattr(s.cam, "estab", int(v)) if s.cam else None, **osc)
        s.v_est.set(ESTABILIZACION); s.v_est.pack(anchor="w")
        for w in (root, s.tir):
            w.bind("<space>", lambda e: s.disparar(raton=True)); w.bind("<F11>", lambda e: s.pantalla_completa())
            w.bind("<Escape>", lambda e: s.cancelar_cal() if s.cal else s.tir.attributes("-fullscreen", False))
            w.bind("k", lambda e: s.empezar_cal())
            w.bind("c", lambda e: s.calibrar()); w.bind("r", lambda e: s.nueva_serie()); w.bind("m", lambda e: s.alternar_mira())
            w.bind("z", lambda e: (s.v_zoom.set(not s.v_zoom.get()), s.enviar_zoom()))
            w.bind("x", lambda e: (s.v_ix.set(not s.v_ix.get()), s.cambiar_config())); w.bind("y", lambda e: (s.v_iy.set(not s.v_iy.get()), s.cambiar_config()))
            w.protocol("WM_DELETE_WINDOW", s.cerrar)
        s.conectar(); s.dibujar_blanco(); s.bucle()

    # ---------- placa
    def conectar(s):
        p = buscar_puerto()
        if not p: s.estado.config(text="sin placa: usa el mouse y la barra espaciadora"); return
        try: s.ser = serial.Serial(p, 2000000, timeout=0.2)
        except Exception as e: s.estado.config(text=f"no pude abrir {p} (¿Ver cámara abierto?)\n{e}"); return
        s.cam = Camara(s.ser, lambda: setattr(s, "pendiente", s.pendiente + 1), s.cfg); s.puerto = p
        if "--grabar" in sys.argv:
            d = os.path.join(os.path.dirname(os.path.abspath(__file__)), "grabaciones", time.strftime("%Y%m%d_%H%M%S"))
            os.makedirs(d, exist_ok=True); s.cam.grab = (d, open(os.path.join(d, "registro.csv"), "w", encoding="utf-8"))
            s.cam.grab[1].write(f"# config={s.cfg} umbral={UMBRAL}\ntiempo;tipo;cuadro;n_luces;luces x,y,area;mira_cruda;mira_suavizada\n")
            s.root.title("Instructor - GRABANDO")
        s.cam.start()
        enviar(s.ser, 0x81, b"\x01"); enviar(s.ser, 0x82, b"\x02")
        enviar(s.ser, 0x87, struct.pack("<BHB", 1, EXPOSICION, GANANCIA)); enviar(s.ser, 0x88, struct.pack("<HB", *RELOJ_RAPIDO))
        s.enviar_retroceso(); s.enviar_zoom()

    def enviar_zoom(s):
        if not s.ser: return
        enviar(s.ser, 0x8B, b"\x02" if s.v_zoom.get() else b"\x01")
        if s.cam:
            s.cam.mira = None
            if s.cam.grab: s.cam.grab[1].write(f"{time.time():.3f};zoom;{2 if s.v_zoom.get() else 1}\n")

    def enviar_retroceso(s):
        if s.ser: enviar(s.ser, 0x86, struct.pack("<H", 30 if s.retroceso.get() else 0))

    # ---------- logica
    def mira(s):
        """Punto de mira corregido (u, v) o None. Con camara manda la camara; sin luces, el mouse."""
        if s.cam and s.cam.mira:
            u, v = aplicar_h(s.H, *s.cam.mira) if s.H is not None else s.cam.mira
            return u - s.calib[0], v - s.calib[1]
        return s.mira_mouse

    def puntos(s, u, v):
        w, h = s.lienzo.winfo_width(), s.lienzo.winfo_height()
        r = 0.42 * min(w, h); d = math.hypot((u - 0.5) * w, (v - 0.5) * h)
        return max(0, ANILLOS - int(d / r * ANILLOS)) if d <= r else 0

    def disparar(s, raton=False):
        if s.cal: s.punto_cal(); return
        m = s.mira_mouse if raton and not (s.cam and s.cam.mira) else s.mira()
        if time.time() - s.ultimo_disparo < 0.15: return        # evita dobles (clic + gatillo)
        s.ultimo_disparo = time.time()
        if s.cam and s.cam.grab: s.cam.grab[1].write(f"{time.time():.3f};disparo;{'' if m is None else f'{m[0]:.4f},{m[1]:.4f}'};calib={s.calib}\n")
        if m is None: s.impactos.append((None, None, 0))          # disparo sin ver los LEDs: cuenta como fallo
        else: s.impactos.append((m[0], m[1], s.puntos(*m)))
        s.dibujar_blanco(); s.actualizar_lista()
        s.lienzo.configure(bg="#3a2a10"); s.tir.after(60, lambda: s.lienzo.configure(bg="#0b0f0b"))   # destello

    def calibrar(s):
        """Ajuste rapido: corrige solo el desplazamiento, con el tirador apuntando al centro."""
        m = s.mira()
        if m: s.calib = (s.calib[0] + m[0] - 0.5, s.calib[1] + m[1] - 0.5)

    # ---------- calibracion exacta de 9 puntos
    def empezar_cal(s):
        s.cal = {"i": 0, "med": []}; s.msg_cal = ""; s.dibujar_blanco()

    def cancelar_cal(s):
        s.cal = None; s.msg_cal = "calibración cancelada"; s.dibujar_blanco()

    def punto_cal(s):
        if time.time() - s.ultimo_disparo < 0.4: return
        s.ultimo_disparo = time.time()
        if not s.cam: s.msg_cal = "sin cámara no se puede calibrar"; return
        t = time.time(); lect = [(u, v) for tt, u, v in list(s.cam.hist) if t - tt <= VENTANA_CAL]
        if len(lect) < 3: s.msg_cal = "no veo las señales: apunta otra vez y dispara"; return
        s.cal["med"].append(tuple(np.median(np.array(lect), axis=0)))
        s.cal["i"] += 1; s.msg_cal = ""
        if s.cal["i"] >= len(PUNTOS_CAL): s.terminar_cal()
        else: s.dibujar_blanco()

    def terminar_cal(s):
        med = np.float32(s.cal["med"]); obj = np.float32(PUNTOS_CAL)
        H, _ = cv2.findHomography(med, obj, 0)
        s.cal = None
        if H is None: s.msg_cal = "no pude calcular la calibración: repítela"; s.dibujar_blanco(); return
        err = [math.hypot(*(np.array(aplicar_h(H, *m)) - o)) for m, o in zip(med, obj)]
        s.H = H; s.calib = (0.0, 0.0)
        s.cfg["calibracion"] = H.tolist(); guardar_config(s.cfg)
        s.msg_cal = f"calibración lista: error medio {np.mean(err) * 100:.1f}% (máx {max(err) * 100:.1f}%) del ancho"
        s.dibujar_blanco()

    def cambiar_config(s):
        s.cfg.update(senales=s.v_sen.get(), eje=s.v_eje.get(), invertir_x=s.v_ix.get(), invertir_y=s.v_iy.get())
        s.cfg.pop("calibracion", None); s.H = None           # la calibracion anterior ya no vale
        guardar_config(s.cfg); s.calib = (0.0, 0.0)
        if s.cam: s.cam.mira = None

    def borrar_calib(s):
        s.calib = (0.0, 0.0); s.H = None; s.cfg.pop("calibracion", None); guardar_config(s.cfg)
    def nueva_serie(s): s.impactos = []; s.dibujar_blanco(); s.actualizar_lista()
    def alternar_mira(s): s.mostrar_mira = not s.mostrar_mira
    def pantalla_completa(s): s.tir.attributes("-fullscreen", not s.tir.attributes("-fullscreen"))

    # ---------- dibujo
    def blanco(s, c, w, h):
        c.delete("blanco"); r = 0.42 * min(w, h); cx, cy = w / 2, h / 2
        for i in range(ANILLOS, 0, -1):
            rr = r * i / ANILLOS; negro = i <= 4
            c.create_oval(cx - rr, cy - rr, cx + rr, cy + rr, fill="#111" if negro else "#eee",
                          outline="#eee" if negro else "#111", width=1, tags="blanco")
            if i > 1: c.create_text(cx + rr - r / ANILLOS / 2, cy, text=str(ANILLOS - i + 1), fill="#eee" if negro else "#111",
                                    font=("Segoe UI", max(7, int(r / 28))), tags="blanco")
        for k, (u, v, _p) in enumerate(s.impactos):
            if u is None: continue
            x, y = u * w, v * h; rad = max(3, r / 40); ult = k == len(s.impactos) - 1
            c.create_oval(x - rad, y - rad, x + rad, y + rad, fill="#ff3030" if ult else "#d08020", outline="white", tags="blanco")

    def dibujar_blanco(s):
        w, h = max(1, s.lienzo.winfo_width()), max(1, s.lienzo.winfo_height())
        if s.cal:                                   # pantalla de calibracion: solo el punto al que hay que apuntar
            s.lienzo.delete("blanco"); x, y = PUNTOS_CAL[s.cal["i"]][0] * w, PUNTOS_CAL[s.cal["i"]][1] * h; r = max(14, h / 30)
            s.lienzo.create_oval(x - r, y - r, x + r, y + r, fill="#eee", outline="", tags="blanco")
            s.lienzo.create_oval(x - r / 3, y - r / 3, x + r / 3, y + r / 3, fill="#111", outline="", tags="blanco")
            s.lienzo.create_text(w / 2, h - 30, text=f"Calibración {s.cal['i'] + 1} de {len(PUNTOS_CAL)}: apunte con el alza y el guion al punto y dispare",
                                 fill="#FFD866", font=("Segoe UI", max(12, int(h / 45))), tags="blanco")
        else: s.blanco(s.lienzo, w, h)
        s.blanco(s.mini, max(1, s.mini.winfo_width()), max(1, s.mini.winfo_height()))

    def actualizar_lista(s):
        tot = sum(p for *_, p in s.impactos)
        s.puntaje.config(text=str(tot))
        ult = s.impactos[-8:]; ini = len(s.impactos) - len(ult)
        s.lista.config(text="\n".join(f"#{ini + i + 1:>2}  {'fallo (sin LEDs)' if u is None else f'{p:>2} pts'}"
                                      for i, (u, v, p) in enumerate(ult)))

    def bucle(s):
        while s.pendiente: s.pendiente -= 1; s.disparar()
        w, h = s.lienzo.winfo_width(), s.lienzo.winfo_height()
        mw, mh = s.mini.winfo_width(), s.mini.winfo_height()
        if (w, h, mw, mh) != getattr(s, "_tam", None): s._tam = (w, h, mw, mh); s.dibujar_blanco()
        for c, cw, ch, ver in ((s.lienzo, w, h, s.mostrar_mira and not s.cal), (s.mini, mw, mh, True)):
            c.delete("mira"); m = s.mira()
            if m and ver:
                x, y = m[0] * cw, m[1] * ch; k = max(10, ch / 30)
                c.create_oval(x - k, y - k, x + k, y + k, outline="#40ff60", width=2, tags="mira")
                c.create_line(x - 2 * k, y, x + 2 * k, y, fill="#40ff60", tags="mira"); c.create_line(x, y - 2 * k, x, y + 2 * k, fill="#40ff60", tags="mira")
        if s.cam:
            if s.cam.desconectada: s.estado.config(text="placa desconectada")
            else:
                n = len(s.cam.luces)
                s.estado.config(text=f"{s.puerto} · {s.cam.fps:.0f} FPS · señales: {n}" + ("" if s.cam.mira else f"  (necesito {s.cfg['senales'] if s.cfg['senales'] == 2 else '3 o 4'})")
                                + (f"\nGRABANDO cuadro {s.cam.ncuadro}" if s.cam.grab else "") + (f"\nCALIBRANDO punto {s.cal['i'] + 1} de {len(PUNTOS_CAL)}" if s.cal else
                                   "\ncalibración exacta" + (" + ajuste al centro" if s.calib != (0.0, 0.0) else "") if s.H is not None else
                                   "\najuste al centro" if s.calib != (0.0, 0.0) else "\nsin calibrar")
                                + (f"\n{s.msg_cal}" if getattr(s, "msg_cal", "") else ""))
            if s.cam.cuadro is not None and getattr(s, "_ult", None) is not s.cam.cuadro:
                s._ult = img = s.cam.cuadro; a = cv2.resize(img, (320, 240))
                for x, y, _ in s.cam.luces: cv2.circle(a, (int(x / 2), int(y / 2)), 7, (0, 255, 0), 1)
                cv2.drawMarker(a, (160, 120), (255, 216, 102), cv2.MARKER_CROSS, 14, 1)
                t = ImageTk.PhotoImage(Image.fromarray(a)); s.vcam.config(image=t); s.vcam.image = t
        s.root.after(16, s.bucle)

    def cerrar(s):
        try:
            if s.cam:
                s.cam.parar.set()
                if s.cam.grab: time.sleep(0.2); s.cam.grab[1].close()
            if s.ser:
                enviar(s.ser, 0x86, b"\x00\x00"); enviar(s.ser, 0x8A); enviar(s.ser, 0x8B, b"\x01"); enviar(s.ser, 0x87, bytes(4)); enviar(s.ser, 0x81, b"\x00"); time.sleep(0.1); s.ser.close()
        except Exception: pass
        s.root.destroy()


if __name__ == "__main__":
    try: ctypes.windll.shcore.SetProcessDpiAwareness(1)    # coordenadas reales de cada monitor
    except Exception: pass
    r = tk.Tk(); Simulador(r); r.mainloop()
