"""Ver camara ESP32-S3 - solo vista previa. Usa el firmware panel_fw ya cargado.
Requiere: pip install pyserial pillow. Cierra el Panel ESP32-S3 antes (comparten el puerto)."""
import binascii, io, math, queue, struct, threading, time, tkinter as tk
from tkinter import ttk, messagebox
import serial
from serial.tools import list_ports
import numpy as np, cv2
from PIL import Image, ImageTk, ImageOps

def buscar_puerto():
    for p in list_ports.comports():
        if p.vid == 0x303A: return p.device      # Espressif
    for p in list_ports.comports():
        if p.device == "COM7": return p.device
    return None

def enviar(ser, tipo, payload=b""):
    cuerpo = bytes([tipo]) + struct.pack("<I", len(payload)) + payload
    ser.write(b"\xA5\x5A" + cuerpo + struct.pack("<H", binascii.crc_hqx(cuerpo, 0xFFFF)))

def lector(ser, cola, parar):
    buf = bytearray()
    while not parar.is_set():
        try: buf += ser.read(ser.in_waiting or 1)
        except (serial.SerialException, OSError): cola.put(None); return
        while True:
            i = buf.find(b"\xA5\x5A")
            if i < 0: buf = buf[-1:]; break
            if i: del buf[:i]
            if len(buf) < 7: break
            n = struct.unpack_from("<I", buf, 3)[0]
            if n > 2_000_000: del buf[:2]; continue
            if len(buf) < 9 + n: break
            if binascii.crc_hqx(bytes(buf[2:7 + n]), 0xFFFF) == struct.unpack_from("<H", buf, 7 + n)[0]:
                if buf[2] == 0x03: cola.put(bytes(buf[7:7 + n]))
                del buf[:9 + n]
            else: del buf[:2]

# modo: (codigo del firmware 0=auto 1=manual 2=gris, exposicion, ganancia, umbral, solo rojo)
MODOS = {"Normal": (0, 300, 4, 230, False), "Manual": (1, 100, 0, 150, False),
         "LEDs rojos": (1, 60, 0, 120, True), "Infrarrojo": (2, 1500, 64, 25, False)}

import json, os
CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "config_mira.json")
def leer_config():
    c = {"senales": 2, "eje": "horizontal", "invertir_x": False, "invertir_y": False}
    try: c.update(json.load(open(CONFIG, encoding="utf-8")))
    except Exception: pass
    return c
def guardar_config(c): json.dump(c, open(CONFIG, "w", encoding="utf-8"), indent=1)

def calcular_mira(puntos, w, h, cfg):
    """Punto de mira (u, v, puntos usados) segun la configuracion: 2 senales o 3-4 LEDs en las esquinas; aplica la inversion."""
    ap = apuntar2(puntos, w, h, cfg["eje"]) if cfg["senales"] == 2 else apuntar(puntos, w, h)
    if not ap: return None
    u, v, q = ap
    return (1 - u if cfg["invertir_x"] else u), (1 - v if cfg["invertir_y"] else v), q

def dos_grupos(puntos, eje):
    """Con mas de 2 luces: las parte en 2 grupos por el hueco mas grande a lo largo del eje y promedia cada grupo (por area)."""
    q = sorted(puntos, key=lambda t: t[eje])
    if len(q) > 2:
        corte = 1 + max(range(len(q) - 1), key=lambda i: q[i + 1][eje] - q[i][eje])
        grupos = [q[:corte], q[corte:]]
    else: grupos = [[q[0]], [q[1]]]
    return np.array([[sum(t[k] * t[2] for t in g) / sum(t[2] for t in g) for k in (0, 1)] for g in grupos], dtype=np.float64)

def apuntar2(puntos, w, h, eje="horizontal", aspecto=16 / 9):
    """2 senales: en el centro de los bordes de la pantalla (horizontal = izquierda y derecha, vertical = arriba y abajo).
    El punto medio es el centro de la pantalla; la separacion da la escala y el angulo corrige el giro de la camara."""
    if len(puntos) < 2: return None
    vert = eje == "vertical"
    p = dos_grupos(puntos, 1 if vert else 0)
    a, b = sorted(p, key=lambda q: q[1] if vert else q[0])     # a = arriba/izquierda, b = abajo/derecha
    d = b - a; sep = float(np.hypot(*d))
    if sep < 4: return None
    giro = math.atan2(d[1], d[0]) - (math.pi / 2 if vert else 0.0)
    o = np.array([w / 2, h / 2]) - (a + b) / 2
    c, s_ = math.cos(-giro), math.sin(-giro)
    ox, oy = o[0] * c - o[1] * s_, o[0] * s_ + o[1] * c
    if vert: u, v = 0.5 + ox / (sep * aspecto), 0.5 + oy / sep
    else: u, v = 0.5 + ox / sep, 0.5 + oy * aspecto / sep
    return float(u), float(v), np.float32([a, b])

def apuntar(puntos, w, h):
    """Con 4 LEDs en las esquinas de la pantalla: a que punto de la pantalla mira el centro de la camara.
    Devuelve (u, v, esquinas) con u, v de 0 a 1 (0,0 = arriba izquierda), o None si no hay 4 luces validas."""
    if len(puntos) == 3: return apuntar3(puntos, w, h)
    if len(puntos) < 4: return None
    p = np.array([(x, y) for x, y, _ in puntos[:4]], dtype=np.float32)
    c = p.mean(axis=0)
    p = p[np.argsort(np.arctan2(p[:, 1] - c[1], p[:, 0] - c[0]))]   # vuelta en orden (sentido horario en la imagen)
    p = np.roll(p, -int(np.argmin(p.sum(axis=1))), axis=0)           # empieza arriba a la izquierda: ai, ad, bd, bi
    if not cv2.isContourConvex(p.reshape(-1, 1, 2)): return None
    m = cv2.getPerspectiveTransform(p, np.float32([[0, 0], [1, 0], [1, 1], [0, 1]]))
    u, v = cv2.perspectiveTransform(np.float32([[[w / 2, h / 2]]]), m)[0, 0]
    return float(u), float(v), p

def apuntar3(puntos, w, h):
    """3 LEDs en forma de L en 3 esquinas de la pantalla (cualquiera puede faltar).
    La esquina de la L es la opuesta al lado mas largo; la que falta se deduce. Transformacion afin (sin perspectiva)."""
    p = np.array([(x, y) for x, y, _ in puntos[:3]], dtype=np.float32)
    def coseno(i):                                             # angulo recto = coseno 0
        u, v = p[(i + 1) % 3] - p[i], p[(i + 2) % 3] - p[i]
        return abs(float(u @ v)) / (np.linalg.norm(u) * np.linalg.norm(v) + 1e-9)
    ai = min(range(3), key=coseno); a, b, c = p[ai], p[(ai + 1) % 3], p[(ai + 2) % 3]
    d = b + c - a                                              # esquina sin LED
    ua, va = (0.0 if d[0] > a[0] else 1.0), (0.0 if d[1] > a[1] else 1.0)   # donde esta la esquina de la L
    if abs((b - a)[0]) < abs((c - a)[0]): b, c = c, b          # b = vecino horizontal, c = vecino vertical
    m = cv2.getAffineTransform(np.float32([a, b, c]), np.float32([[ua, va], [1 - ua, va], [ua, 1 - va]]))
    u, v = m @ np.float32([w / 2, h / 2, 1])
    return float(u), float(v), np.float32([a, b, d, c])

class App:
    def __init__(s, root):
        s.root = root; root.title("Ver cámara"); root.configure(bg="#111"); root.geometry("+10+0")
        s.ser = None; s.cola = queue.Queue(maxsize=3); s.parar = threading.Event(); s.n = 0; s.t0 = time.time()
        s.img = tk.Label(root, bg="black", width=80, height=30); s.img.pack(side="left", anchor="n", padx=8, pady=8)
        c = tk.Frame(root, bg="#111"); c.pack(side="left", anchor="n", fill="y", padx=(0, 8), pady=8)   # controles a la derecha
        osc = dict(bg="#111", fg="white")
        def texto(t): tk.Label(c, text=t, **osc).pack(anchor="w", pady=(6, 0))
        def casilla(t, var): tk.Checkbutton(c, text=t, variable=var, selectcolor="#333", activebackground="#111", **osc).pack(anchor="w")
        def desliza(t, a, b, **kw):
            texto(t); w = tk.Scale(c, from_=a, to=b, orient="horizontal", length=260, highlightthickness=0, **osc, **kw); w.pack(anchor="w"); return w
        s.estado = tk.Label(c, text="conectando…", bg="#111", fg="#aaa"); s.estado.pack(anchor="w")
        texto("Modo")
        s.modo = ttk.Combobox(c, values=list(MODOS), width=14, state="readonly"); s.modo.set("Normal")
        s.modo.pack(anchor="w"); s.modo.bind("<<ComboboxSelected>>", s.cambiar_modo)
        s.exp = desliza("Exposición (manual e infrarrojo)", 1, 3000)
        s.gan = desliza("Ganancia (manual e infrarrojo)", 0, 64)
        s.exp.set(MODOS["Normal"][0]); s.gan.set(MODOS["Normal"][1])
        for w in (s.exp, s.gan): w.bind("<ButtonRelease-1>", s.enviar_exposicion); w.bind("<KeyRelease>", s.enviar_exposicion)
        texto("Tamaño")
        s.tam = ttk.Combobox(c, values=["160x120", "320x240", "640x480"], width=14, state="readonly"); s.tam.set("640x480")
        s.tam.pack(anchor="w"); s.tam.bind("<<ComboboxSelected>>", s.cambiar_tam)
        s.calib = (0.0, 0.0); s.ultimo = None                 # correccion de mira y ultima lectura sin corregir
        s.det = tk.BooleanVar(value=True); s.rojo = tk.BooleanVar(value=False); s.auto = tk.BooleanVar(value=True)
        casilla("Detectar luces", s.det); casilla("Solo rojo", s.rojo)
        s.umbral = desliza("Umbral de detección", 5, 255); s.umbral.set(230)
        s.brillo = desliza("Brillo (modo Normal, sin detección)", 1, 4, resolution=0.1); s.brillo.set(2.0)
        casilla("Contraste automático", s.auto)
        s.prom = None                                          # promedio de imagenes (modo infrarrojo)
        s.lista = tk.Label(c, text="", bg="#111", fg="#7CFC9A", justify="left", anchor="w", font=("Consolas", 9)); s.lista.pack(anchor="w", pady=(6, 0))
        texto("Mira (configúrala en el simulador)")
        s.pant = tk.Canvas(c, width=256, height=144, bg="#000", highlightthickness=1, highlightbackground="#555"); s.pant.pack(anchor="w")
        s.mira = tk.Label(c, text="—", bg="#111", fg="#FFD866", font=("Consolas", 10)); s.mira.pack(anchor="w")
        b = tk.Frame(c, bg="#111"); b.pack(anchor="w", pady=(4, 0))
        tk.Button(b, text="Calibrar centro", command=s.calibrar).pack(side="left")
        tk.Button(b, text="Borrar", command=lambda: setattr(s, "calib", (0.0, 0.0))).pack(side="left", padx=4)
        tk.Label(c, text="Calibrar: apunta al centro de la pantalla y presiona.", bg="#111", fg="#888").pack(anchor="w")
        root.protocol("WM_DELETE_WINDOW", s.cerrar)
        s.conectar(); s.bucle()

    def conectar(s):
        p = buscar_puerto()
        if not p: s.estado.config(text="no encuentro la placa"); return
        try: s.ser = serial.Serial(p, 2000000, timeout=0.2)
        except Exception as e:
            messagebox.showerror("Ver cámara", f"No pude abrir {p}.\nCierra el Panel ESP32-S3 u otro programa que use el puerto.\n\n{e}")
            s.root.destroy(); return
        threading.Thread(target=lector, args=(s.ser, s.cola, s.parar), daemon=True).start()
        enviar(s.ser, 0x81, b"\x01"); s.cambiar_tam(); s.enviar_exposicion(); s.puerto = p

    def calibrar(s):
        if s.ultimo: s.calib = (s.ultimo[0] - 0.5, s.ultimo[1] - 0.5)

    def cambiar_modo(s, _=None):
        _, exp, gan, umbral, rojo = MODOS[s.modo.get()]
        s.exp.set(exp); s.gan.set(gan); s.umbral.set(umbral); s.prom = None
        ir = s.modo.get() == "Infrarrojo"
        s.rojo.set(rojo and not ir)                            # en blanco y negro no hay rojo
        s.tam.set("320x240" if ir else "640x480"); s.cambiar_tam()   # menos pixeles = menos ruido
        s.enviar_exposicion()

    def enviar_exposicion(s, _=None):
        if not s.ser: return
        enviar(s.ser, 0x87, struct.pack("<BHB", MODOS[s.modo.get()][0], s.exp.get(), s.gan.get()))
        if s.modo.get() == "LEDs rojos": enviar(s.ser, 0x88, struct.pack("<HB", 0x3035, 0x21))   # reloj x2: ~16 FPS
        else: enviar(s.ser, 0x8A)                                                               # reloj normal

    def detectar(s, a):
        """Una luz = una mancha: junta las cercanas (halo/saturacion) y da el centroide ponderado por brillo."""
        a = a.astype(np.int16); u = s.umbral.get()
        ir = s.modo.get() == "Infrarrojo"
        if ir:
            # busca puntos que brillan mas que su alrededor, aunque sean tenues
            gris = cv2.GaussianBlur(a.max(axis=2).astype(np.uint8), (5, 5), 0)
            n_k = max(9, a.shape[1] // 16) | 1
            peso = cv2.morphologyEx(gris, cv2.MORPH_TOPHAT, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (n_k, n_k)))
            m = peso >= u
        elif s.rojo.get():
            peso = np.clip(a[..., 0] - np.maximum(a[..., 1], a[..., 2]), 0, 255)   # que tan rojo
            m = (a[..., 0] >= u) & (peso > 25)             # LED lejano: casi blanco con un poco de rojo
            sat = a.min(axis=2) >= 230                           # centro del LED quemado a blanco: cuenta si toca rojo
            m |= sat & cv2.dilate(m.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
        else:
            peso = a.max(axis=2); m = peso >= u
        k = max(5, a.shape[1] // 40) | 1                      # ~16 px a 640 de ancho
        if s.modo.get() == "LEDs rojos": k = max(5, a.shape[1] // 20) | 1   # ~33 px: LEDs pegados cuentan como una senal (promedio)
        junto = cv2.dilate(m.astype(np.uint8), cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
        n, lab, st, _ = cv2.connectedComponentsWithStats(junto, connectivity=8)
        r = []
        for i in range(1, n):
            x0, y0, an, al = st[i][:4]
            caja = (slice(y0, y0 + al), slice(x0, x0 + an))
            mm = (lab[caja] == i) & m[caja]
            ar = int(mm.sum())
            if ar < (2 if s.modo.get() == "LEDs rojos" else 6): continue   # ruido
            if ir and (ar > (a.shape[1] // 12) ** 2 or max(an, al) > 3 * min(an, al)): continue   # un LED es un punto, no una raya
            w = peso[caja][mm].astype(np.float64) + 1
            ys, xs = np.nonzero(mm)
            r.append((float(x0 + (xs * w).sum() / w.sum()), float(y0 + (ys * w).sum() / w.sum()), ar))
        return sorted(r, key=lambda p: -p[2])

    def cambiar_tam(s, _=None):
        if s.ser: enviar(s.ser, 0x82, bytes([["160x120", "320x240", "640x480"].index(s.tam.get())]))

    def bucle(s):
        try:
            d = None
            while True: d = s.cola.get_nowait()
        except queue.Empty: pass
        if d is None and s.ser and not s.cola.qsize() and s.parar.is_set(): return
        if d:
            try:
                raw = Image.open(io.BytesIO(d)).convert("RGB")
                if s.modo.get() == "Infrarrojo":                       # promediar baja el ruido
                    f = np.asarray(raw, dtype=np.float32)
                    s.prom = f if s.prom is None or s.prom.shape != f.shape else s.prom * 0.75 + f * 0.25
                    raw = Image.fromarray(s.prom.astype(np.uint8))
                puntos = s.detectar(np.asarray(raw)) if s.det.get() else []
                im = raw
                if s.auto.get() and not s.det.get() and s.modo.get() == "Normal": im = ImageOps.autocontrast(im, cutoff=1)
                g = s.brillo.get()
                if g > 1.01 and not s.det.get() and s.modo.get() == "Normal": im = im.point([int(255 * (i / 255) ** (1 / g)) for i in range(256)] * 3)
                z = 640 // im.width if im.width < 480 else 1
                if z > 1: im = im.resize((im.width * z, im.height * z))
                if s.det.get():
                    a = np.array(im)
                    for i, (x, y, ar) in enumerate(puntos, 1):
                        cv2.circle(a, (int(x * z), int(y * z)), 14, (0, 255, 0), 2)
                        cv2.putText(a, str(i), (int(x * z) + 16, int(y * z) - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 0), 2)
                    im = Image.fromarray(a)
                    ap = calcular_mira(puntos, raw.width, raw.height, leer_config())
                    cx, cy = raw.width * z // 2, raw.height * z // 2
                    cv2.line(a, (cx - 12, cy), (cx + 12, cy), (255, 216, 102), 1); cv2.line(a, (cx, cy - 12), (cx, cy + 12), (255, 216, 102), 1)
                    s.pant.delete("all")
                    if ap:
                        s.ultimo = ap[:2]
                        u, v = ap[0] - s.calib[0], ap[1] - s.calib[1]
                        cv2.polylines(a, [(ap[2] * z).astype(np.int32).reshape(-1, 1, 2)], True, (255, 216, 102), 1)
                        im = Image.fromarray(a)
                        if 0 <= u <= 1 and 0 <= v <= 1:
                            px, py = u * 256, v * 144
                            s.pant.create_oval(px - 5, py - 5, px + 5, py + 5, outline="#FF4040", width=2)
                            s.pant.create_line(px - 9, py, px + 9, py, fill="#FF4040"); s.pant.create_line(px, py - 9, px, py + 9, fill="#FF4040")
                            s.mira.config(text=f"x={u * 100:5.1f}%  y={v * 100:5.1f}%  ({u * 1920:.0f}, {v * 1080:.0f} px)")
                        else: s.mira.config(text=f"fuera de la pantalla (x={u * 100:.0f}%, y={v * 100:.0f}%)")
                    else:
                        s.ultimo = None; im = Image.fromarray(a)
                        s.mira.config(text=f"faltan señales: veo {len(puntos)}")
                    s.lista.config(text=f"Detectadas: {len(puntos)}" + "".join(f"\n  {i}: x={x:.1f}  y={y:.1f}  área={ar}" for i, (x, y, ar) in enumerate(puntos[:4], 1)))
                else: s.lista.config(text="")
                t = ImageTk.PhotoImage(im); s.img.config(image=t, width=im.width, height=im.height); s.img.image = t
                s.n += 1
                if time.time() - s.t0 >= 1:
                    s.estado.config(text=f"{s.puerto} · {s.n / (time.time() - s.t0):.0f} FPS"); s.n = 0; s.t0 = time.time()
            except Exception: pass
        elif s.ser and not s.ser.is_open: s.estado.config(text="desconectada")
        s.root.after(10, s.bucle)

    def cerrar(s):
        s.parar.set()
        try:
            if s.ser:
                enviar(s.ser, 0x8A); enviar(s.ser, 0x87, bytes(4)); enviar(s.ser, 0x81, b"\x00"); s.ser.close()   # dejar la camara en automatico
        except Exception: pass
        s.root.destroy()

if __name__ == "__main__":
    import sys
    r = tk.Tk(); app = App(r)
    if len(sys.argv) > 1 and sys.argv[1] in MODOS: app.modo.set(sys.argv[1]); app.cambiar_modo()   # ej: python ver_camara.py "LEDs rojos"
    r.mainloop()
