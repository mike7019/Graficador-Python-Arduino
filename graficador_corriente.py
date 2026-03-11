"""
============================================================
  GRAFICADOR DE CORRIENTE EN TIEMPO REAL - Arduino Serial
  Puerto: COM5 | Baud: 9600 | Formato datos: val1,val2,...
============================================================
  INSTRUCCIONES:
    1. Conecta el Arduino / modulo Bluetooth al PC
    2. Ejecuta este script
    3. Presiona [Conectar]
    4. Presiona [Iniciar (F)] --> envia 'F' al Arduino por serial
    5. Los datos se grafican en tiempo real
    6. Presiona [Guardar CSV] para exportar los datos

  FORMATO ESPERADO DEL ARDUINO:
    Serial.println("1.23");           // un solo valor
    Serial.println("1.23,0.45");      // multiples valores
============================================================
"""

import serial
import threading
import time
import csv
from collections import deque
from datetime import datetime

import matplotlib
matplotlib.use("TkAgg")          # backend compatible con animacion
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from matplotlib.widgets import Button

# ============================================================
#  CONFIGURACION  — modifica aqui si cambia el hardware
# ============================================================
PORT       = "COM6"    # Puerto COM del modulo Bluetooth / Arduino
BAUD_RATE  = 9600      # Velocidad serial
MAX_POINTS = 300       # Maximo de puntos visibles en la grafica
INTERVAL_MS = 50       # Intervalo de refresco de la grafica (ms)
UNIDAD_Y   = "A"       # Unidad del eje Y (A = Amperios, mA, etc.)
DETALLE_PUNTOS_Y = 120 # Puntos recientes para autoescalado fino del eje Y
UMBRAL_SYMLOG = 50.0   # Si el rango dinamico supera este factor, usa escala symlog
VOLTAJE_MOTOR = 9.0    # Voltaje de alimentacion usado para estimar potencia: Pe = V * I
K_TORQUE = 0.03        # Constante de torque estimada [N*m/A]: T = Kt * I
TORQUE_ARRANQUE_NM = None  # Si se define junto con CORRIENTE_ARRANQUE_A, se calibra Kt = Tstall / Istall
CORRIENTE_ARRANQUE_A = None
R_DEVANADO_OHM = 2.0   # Resistencia del devanado (ohm)
L_DEVANADO_H = 0.005   # Inductancia del devanado (H)
KE_FCEM = 0.03         # Constante de FCEM [V/(rad/s)] para estimar omega
CANAL_ANALISIS = 1     # Canal (1-indexado) para calcular variables teoricas
SUAVIZADO_MUESTRAS = 8 # Ventana de promedio movil para mejorar detalle visual
# ============================================================


COLORES = ["#2196F3", "#F44336", "#4CAF50", "#FF9800", "#9C27B0", "#00BCD4"]


def obtener_k_torque() -> tuple[float, str]:
    """Devuelve Kt efectivo y su fuente de calibracion."""
    t_arr = TORQUE_ARRANQUE_NM
    i_arr = CORRIENTE_ARRANQUE_A
    if t_arr is not None and i_arr is not None and i_arr > 0:
        return t_arr / i_arr, "calibrado (T_arranque/I_arranque)"
    return K_TORQUE, "manual"


K_TORQUE_EFECTIVO, FUENTE_KT = obtener_k_torque()


class LectorSerial:
    """Maneja la conexion serial y lectura de datos en un hilo separado."""

    def __init__(self, port: str, baud_rate: int):
        self.port = port
        self.baud_rate = baud_rate
        self.conn = None
        self.leyendo = False
        self.lock = threading.Lock()

        # Buffers de datos (se inicializan al detectar el primer mensaje)
        self.n_canales: int | None = None
        self.tiempos: deque = deque(maxlen=MAX_POINTS)
        self.canales: list[deque] = []
        self.etiquetas: list[str] = []

        # Historial completo para exportar
        self.historial: list[list] = []
        self.tiempo_inicio: float = 0.0

    # ----------------------------------------------------------
    #  Conexion
    # ----------------------------------------------------------
    def conectar(self) -> bool:
        try:
            self.conn = serial.Serial(self.port, self.baud_rate, timeout=1)
            time.sleep(2)          # Esperar reinicio del Arduino
            self.conn.reset_input_buffer()
            print(f"[OK] Conectado a {self.port} @ {self.baud_rate} baud")
            return True
        except serial.SerialException as e:
            print(f"[ERROR] No se pudo conectar: {e}")
            return False

    def desconectar(self):
        self.detener()
        if self.conn and self.conn.is_open:
            self.conn.close()
            print("[INFO] Puerto serial cerrado")

    # ----------------------------------------------------------
    #  Control de lectura
    # ----------------------------------------------------------
    def iniciar_lectura(self):
        if not self.conn or not self.conn.is_open:
            print("[WARN] No hay conexion activa")
            return
        self.conn.write(b"F")          # Envia 'F' al Arduino
        print("[INFO] Comando 'F' enviado → Arduino iniciando envio de datos")
        self.leyendo = True
        self.tiempo_inicio = time.time()
        hilo = threading.Thread(target=self._bucle_lectura, daemon=True)
        hilo.start()

    def detener(self):
        self.leyendo = False
        if self.conn and self.conn.is_open:
            try:
                self.conn.write(b"S")  # Opcional: avisa al Arduino que pare
            except Exception:
                pass
        print("[INFO] Lectura detenida")

    # ----------------------------------------------------------
    #  Hilo de lectura
    # ----------------------------------------------------------
    def _bucle_lectura(self):
        while self.leyendo:
            try:
                if self.conn.in_waiting > 0:
                    raw = self.conn.readline()
                    linea = raw.decode("utf-8", errors="ignore").strip()
                    if linea:
                        self._procesar(linea)
            except serial.SerialException as e:
                print(f"[ERROR] Conexion perdida: {e}")
                self.leyendo = False
                break
            except Exception as e:
                print(f"[WARN] Error al procesar linea: {e}")

    def _procesar(self, linea: str):
        """Parsea una linea CSV con valores numericos y los almacena."""
        try:
            valores = [float(p.strip()) for p in linea.split(",")]
        except ValueError:
            # Puede ser un mensaje de debug del Arduino; lo mostramos pero ignoramos
            print(f"  Arduino dice: {linea}")
            return

        t = time.time() - self.tiempo_inicio

        with self.lock:
            # Primera lectura: inicializar canales segun cuantos valores lleguen
            if self.n_canales is None:
                self.n_canales = len(valores)
                self.canales = [deque(maxlen=MAX_POINTS) for _ in range(self.n_canales)]
                if self.n_canales == 1:
                    self.etiquetas = ["Corriente"]
                else:
                    self.etiquetas = [f"Canal {i + 1}" for i in range(self.n_canales)]
                print(f"[INFO] {self.n_canales} canal(es) detectado(s)")

            # Solo guardar si la cantidad de valores coincide con lo esperado
            if len(valores) == self.n_canales:
                self.tiempos.append(t)
                for i, v in enumerate(valores):
                    self.canales[i].append(v)
                self.historial.append([t] + valores)

    # ----------------------------------------------------------
    #  Exportar CSV
    # ----------------------------------------------------------
    def guardar_csv(self) -> str:
        with self.lock:
            if not self.historial:
                print("[WARN] No hay datos para guardar")
                return ""
            ts = datetime.now().strftime("%Y%m%d_%H%M%S")
            nombre = f"datos_corriente_{ts}.csv"
            with open(nombre, "w", newline="", encoding="utf-8") as f:
                writer = csv.writer(f)
                encabezados = ["Tiempo(s)"] + [
                    f"Canal_{i + 1}({UNIDAD_Y})" for i in range(self.n_canales)
                ]
                writer.writerow(encabezados)
                writer.writerows(self.historial)
            print(f"[OK] Datos guardados en: {nombre}")
            return nombre


# ============================================================
#  INTERFAZ GRAFICA
# ============================================================

lector = LectorSerial(PORT, BAUD_RATE)

fig, (ax, ax2) = plt.subplots(
    2,
    1,
    figsize=(13, 7),
    sharex=True,
    gridspec_kw={"height_ratios": [2.2, 1.0]},
)
fig.patch.set_facecolor("#1E1E1E")
ax.set_facecolor("#252526")
ax2.set_facecolor("#252526")
plt.subplots_adjust(bottom=0.24, top=0.90, left=0.08, right=0.72, hspace=0.10)

ax.set_title(
    "Monitor de Corriente en Tiempo Real  —  Arduino vía Bluetooth",
    fontsize=13,
    fontweight="bold",
    color="white",
    pad=12,
)
ax.set_xlabel("Tiempo (s)", color="#CCCCCC")
ax.set_ylabel(f"Corriente ({UNIDAD_Y})", color="#CCCCCC")
ax.tick_params(colors="#AAAAAA")
for spine in ax.spines.values():
    spine.set_edgecolor("#444444")
ax.grid(True, color="#333333", linestyle="--", linewidth=0.6)

ax2.set_ylabel("Análisis", color="#CCCCCC")
ax2.set_xlabel("Tiempo (s)", color="#CCCCCC")
ax2.tick_params(colors="#AAAAAA")
for spine in ax2.spines.values():
    spine.set_edgecolor("#444444")
ax2.grid(True, color="#333333", linestyle="--", linewidth=0.6)

# Panel lateral: convenciones de formulas y variables del modelo (con colores por variable)
ax_conv = fig.add_axes([0.735, 0.24, 0.25, 0.66])
ax_conv.set_facecolor("#2D2D2D")
for spine in ax_conv.spines.values():
    spine.set_edgecolor("#555555")
ax_conv.set_xticks([])
ax_conv.set_yticks([])
ax_conv.set_xlim(0, 1)
ax_conv.set_ylim(0, 1)

lineas_conv = [
    ("CONVENCIONES DEL MODELO", "#FFFFFF", 8.8, "bold"),
    ("", "#DDDDDD", 8.2, "normal"),
    ("1) Torque del motor", "#FFFFFF", 8.2, "bold"),
    ("T = Kt·I", "#FFD54F", 8.2, "normal"),
    ("T  : torque [N·m]", "#FFD54F", 8.2, "normal"),
    ("Kt : constante de torque [N·m/A]", "#F0E68C", 8.2, "normal"),
    ("I  : corriente [A]", "#80CBC4", 8.2, "normal"),
    ("", "#DDDDDD", 8.2, "normal"),
    ("2) Potencia electrica", "#FFFFFF", 8.2, "bold"),
    ("Pe = V·I", "#EF9A9A", 8.2, "normal"),
    ("Pe : potencia electrica [W]", "#EF9A9A", 8.2, "normal"),
    ("V  : voltaje aplicado [V]", "#B0BEC5", 8.2, "normal"),
    ("I  : corriente [A]", "#80CBC4", 8.2, "normal"),
    ("", "#DDDDDD", 8.2, "normal"),
    ("3) Ecuacion electrica motor DC", "#FFFFFF", 8.2, "bold"),
    ("V = R·I + L·dI/dt + Ke·ω", "#E0E0E0", 8.2, "normal"),
    ("R  : resistencia [ohm]", "#B0BEC5", 8.2, "normal"),
    ("L  : inductancia [H]", "#B0BEC5", 8.2, "normal"),
    ("dI/dt : variacion corriente [A/s]", "#B0BEC5", 8.2, "normal"),
    ("Ke : constante FCEM [V/(rad/s)]", "#FFCC80", 8.2, "normal"),
    ("ω  : velocidad angular [rad/s]", "#FFCC80", 8.2, "normal"),
    ("", "#DDDDDD", 8.2, "normal"),
    ("4) FCEM", "#FFFFFF", 8.2, "bold"),
    ("FCEM = V - R·I - L·dI/dt", "#E0E0E0", 8.2, "normal"),
    ("ω ≈ FCEM/Ke", "#FFCC80", 8.2, "normal"),
]

y = 0.97
for texto, color, fsize, fweight in lineas_conv:
    ax_conv.text(
        0.03,
        y,
        texto,
        color=color,
        fontsize=fsize,
        fontweight=fweight,
        va="top",
        ha="left",
        family="monospace",
    )
    y -= 0.038

# Texto de estado
estado_txt = ax.text(
    0.01, 0.97, f"Estado: desconectado | Kt={K_TORQUE_EFECTIVO:.5f} ({FUENTE_KT})",
    transform=ax.transAxes,
    fontsize=9, color="#FF5555",
    verticalalignment="top",
    bbox=dict(boxstyle="round,pad=0.3", facecolor="#2D2D2D", edgecolor="#555555"),
)

# Texto de valor actual
valor_txt = ax.text(
    0.75, 0.97, "",
    transform=ax.transAxes,
    fontsize=9, color="#CCCCCC",
    verticalalignment="top",
    bbox=dict(boxstyle="round,pad=0.3", facecolor="#2D2D2D", edgecolor="#555555"),
)

# Panel de formulas fisicas con sustitucion numerica en tiempo real
formula_txt = ax2.text(
    0.01,
    0.05,
    "Formulas en espera de datos...",
    transform=ax2.transAxes,
    fontsize=8.5,
    color="#E0E0E0",
    verticalalignment="bottom",
    family="monospace",
    bbox=dict(boxstyle="round,pad=0.35", facecolor="#2D2D2D", edgecolor="#555555"),
)

lineas_plot: list = []   # Se llena dinamicamente al recibir datos
modo_y_actual = "linear"

linea_i_suave, = ax2.plot([], [], color="#80CBC4", linewidth=1.6, label=f"I prom. (Canal {CANAL_ANALISIS})")
linea_torque, = ax2.plot([], [], color="#FFD54F", linewidth=1.6, label=f"T = Kt·I (Kt={K_TORQUE_EFECTIVO:.4f})")
linea_potencia, = ax2.plot([], [], color="#EF9A9A", linewidth=1.6, label="Pe = V·I")
ax2.legend(
    loc="upper right",
    facecolor="#2D2D2D",
    edgecolor="#555555",
    labelcolor="white",
    fontsize=8,
)


def actualizar(frame):
    """Funcion de animacion: se llama cada INTERVAL_MS ms."""
    global modo_y_actual
    with lector.lock:
        if lector.n_canales is None:
            return lineas_plot

        tiempos = list(lector.tiempos)
        if not tiempos:
            return lineas_plot

        # Crear objetos Line2D la primera vez
        while len(lineas_plot) < lector.n_canales:
            idx = len(lineas_plot)
            color = COLORES[idx % len(COLORES)]
            (ln,) = ax.plot(
                [], [],
                color=color,
                linewidth=1.8,
                label=lector.etiquetas[idx],
            )
            lineas_plot.append(ln)
            ax.legend(
                loc="upper right",
                facecolor="#2D2D2D",
                edgecolor="#555555",
                labelcolor="white",
                fontsize=8,
            )

        # Actualizar datos de cada linea
        resumen_partes = []
        for i, ln in enumerate(lineas_plot):
            datos = list(lector.canales[i])
            n = min(len(tiempos), len(datos))
            ln.set_data(tiempos[-n:], datos[-n:])
            if datos:
                resumen_partes.append(
                    f"{lector.etiquetas[i]}: {datos[-1]:.3f} {UNIDAD_Y}"
                )

        # Actualizar texto de valor actual
        if resumen_partes:
            valor_txt.set_text("  |  ".join(resumen_partes))

        # Auto-escalar eje X (ventana deslizante de 20 s)
        t_max = tiempos[-1]
        t_min = max(0.0, t_max - 20.0)
        ax.set_xlim(t_min, t_max + 0.5)

        # Auto-escalar eje Y (prioriza detalle reciente y cambia a symlog si hay gran diferencia de magnitudes)
        todos_vals = [v for canal in lector.canales for v in canal]
        recientes_vals = [v for canal in lector.canales for v in list(canal)[-DETALLE_PUNTOS_Y:]]
        if todos_vals:
            vals_ref = recientes_vals if recientes_vals else todos_vals
            abs_no_cero = [abs(v) for v in vals_ref if abs(v) > 1e-12]
            abs_max = max(abs(v) for v in vals_ref) if vals_ref else 0.0
            abs_min_nz = min(abs_no_cero) if abs_no_cero else 0.0

            ratio = (abs_max / abs_min_nz) if abs_min_nz > 0 else float("inf")
            usar_symlog = ratio >= UMBRAL_SYMLOG and abs_max > 0

            if usar_symlog and modo_y_actual != "symlog":
                linthresh = max(abs_min_nz * 2.0, 0.05)
                ax.set_yscale("symlog", linthresh=linthresh)
                modo_y_actual = "symlog"
            elif not usar_symlog and modo_y_actual != "linear":
                ax.set_yscale("linear")
                modo_y_actual = "linear"

            v_min, v_max = min(vals_ref), max(vals_ref)
            if modo_y_actual == "linear":
                margen = max((v_max - v_min) * 0.15, 0.05)
                ax.set_ylim(v_min - margen, v_max + margen)
            else:
                margen = max(abs_max * 0.10, 0.1)
                lim_inf = min(v_min - margen, -0.1 if v_min < 0 else 0.0)
                lim_sup = max(v_max + margen, 0.1 if v_max > 0 else 0.0)
                if lim_inf == lim_sup:
                    lim_sup = lim_inf + 1.0
                ax.set_ylim(lim_inf, lim_sup)

        # Variables teoricas para reflejar el trabajo experimental: I, T=Kt*I, Pe=V*I
        canal_idx = CANAL_ANALISIS - 1
        if 0 <= canal_idx < len(lector.canales):
            datos_canal = list(lector.canales[canal_idx])
            n = min(len(tiempos), len(datos_canal))
            tiempos_n = tiempos[-n:]
            datos_n = datos_canal[-n:]

            # Promedio movil para observar tendencias minuciosas
            i_suave = []
            for j in range(n):
                inicio = max(0, j - SUAVIZADO_MUESTRAS + 1)
                ventana = datos_n[inicio:j + 1]
                i_suave.append(sum(ventana) / len(ventana))

            torque = [K_TORQUE_EFECTIVO * i for i in datos_n]
            potencia = [VOLTAJE_MOTOR * i for i in datos_n]

            linea_i_suave.set_data(tiempos_n, i_suave)
            linea_torque.set_data(tiempos_n, torque)
            linea_potencia.set_data(tiempos_n, potencia)

            vals_a2 = i_suave + torque + potencia
            if vals_a2:
                v2_min, v2_max = min(vals_a2), max(vals_a2)
                margen2 = max((v2_max - v2_min) * 0.20, 0.05)
                ax2.set_ylim(v2_min - margen2, v2_max + margen2)
            ax2.set_xlim(t_min, t_max + 0.5)

            if datos_n:
                i_act = datos_n[-1]
                if len(datos_n) >= 2 and len(tiempos_n) >= 2:
                    dt = max(tiempos_n[-1] - tiempos_n[-2], 1e-9)
                    di_dt = (datos_n[-1] - datos_n[-2]) / dt
                else:
                    di_dt = 0.0

                termino_ri = R_DEVANADO_OHM * i_act
                termino_l_di = L_DEVANADO_H * di_dt
                fcem = VOLTAJE_MOTOR - termino_ri - termino_l_di
                if KE_FCEM > 0:
                    omega_est = fcem / KE_FCEM
                else:
                    omega_est = None

                valor_txt.set_text(
                    f"Canal {CANAL_ANALISIS}: {i_act:.3f} {UNIDAD_Y}"
                    f"  |  T≈{(K_TORQUE_EFECTIVO * i_act):.4f} N·m"
                    f"  |  Pe≈{(VOLTAJE_MOTOR * i_act):.3f} W"
                )

                if len(datos_n) >= 2:
                    formula_live = (
                        "MODELO FISICO (tiempo real)\n"
                        f"T = Kt·I = {K_TORQUE_EFECTIVO:.5f}·{i_act:.4f} = {(K_TORQUE_EFECTIVO * i_act):.5f} N·m\n"
                        f"Pe = V·I  = {VOLTAJE_MOTOR:.3f}·{i_act:.4f} = {(VOLTAJE_MOTOR * i_act):.5f} W\n"
                        f"dI/dt ≈ ({datos_n[-1]:.4f} - {datos_n[-2]:.4f})/Δt = {di_dt:.5f} A/s\n"
                        f"V = R·I + L·dI/dt + Ke·ω\n"
                        f"{VOLTAJE_MOTOR:.3f} = ({R_DEVANADO_OHM:.3f}·{i_act:.4f}) + ({L_DEVANADO_H:.6f}·{di_dt:.5f}) + ({KE_FCEM:.5f}·ω)\n"
                        f"{VOLTAJE_MOTOR:.3f} = {termino_ri:.5f} + {termino_l_di:.5f} + FCEM  -> FCEM={fcem:.5f} V\n"
                        + (f"ω ≈ FCEM/Ke = {fcem:.5f}/{KE_FCEM:.5f} = {omega_est:.5f} rad/s" if omega_est is not None else "ω ≈ FCEM/Ke (define KE_FCEM > 0)")
                    )
                else:
                    formula_live = (
                        "MODELO FISICO (tiempo real)\n"
                        f"T = Kt·I = {K_TORQUE_EFECTIVO:.5f}·{i_act:.4f} = {(K_TORQUE_EFECTIVO * i_act):.5f} N·m\n"
                        f"Pe = V·I  = {VOLTAJE_MOTOR:.3f}·{i_act:.4f} = {(VOLTAJE_MOTOR * i_act):.5f} W\n"
                        "dI/dt ≈ (esperando mas muestras...)\n"
                        "V = R·I + L·dI/dt + Ke·ω (esperando mas muestras...)"
                    )
                formula_txt.set_text(formula_live)
        else:
            linea_i_suave.set_data([], [])
            linea_torque.set_data([], [])
            linea_potencia.set_data([], [])
            ax2.set_ylim(-1, 1)
            ax2.set_xlim(t_min, t_max + 0.5)
            formula_txt.set_text("Formulas en espera de datos del canal de analisis...")

    return lineas_plot + [linea_i_suave, linea_torque, linea_potencia]


# ============================================================
#  BOTONES
# ============================================================

BTN_STYLE = dict(color="#3A3A3A", hovercolor="#555555")

ax_btn_con  = plt.axes([0.04,  0.04, 0.17, 0.08])
ax_btn_ini  = plt.axes([0.245, 0.04, 0.17, 0.08])
ax_btn_det  = plt.axes([0.45,  0.04, 0.17, 0.08])
ax_btn_csv  = plt.axes([0.655, 0.04, 0.17, 0.08])
ax_btn_lmp  = plt.axes([0.86,  0.04, 0.10, 0.08])

btn_con = Button(ax_btn_con, "Conectar",     **BTN_STYLE)
btn_ini = Button(ax_btn_ini, "Iniciar  [F]", **BTN_STYLE)
btn_det = Button(ax_btn_det, "Detener",      **BTN_STYLE)
btn_csv = Button(ax_btn_csv, "Guardar CSV",  **BTN_STYLE)
btn_lmp = Button(ax_btn_lmp, "Limpiar",      **BTN_STYLE)

for btn in (btn_con, btn_ini, btn_det, btn_csv, btn_lmp):
    btn.label.set_color("white")
    btn.label.set_fontsize(9)


def on_conectar(event):
    if lector.conectar():
        estado_txt.set_text(
            f"Estado: conectado a {PORT} | Kt={K_TORQUE_EFECTIVO:.5f} ({FUENTE_KT})"
        )
        estado_txt.set_color("#55FF55")
    else:
        estado_txt.set_text(f"Estado: ERROR — no se pudo abrir {PORT}")
        estado_txt.set_color("#FF5555")
    fig.canvas.draw_idle()


def on_iniciar(event):
    lector.iniciar_lectura()
    estado_txt.set_text("Estado: leyendo datos en tiempo real...")
    estado_txt.set_color("#55AAFF")
    fig.canvas.draw_idle()


def on_detener(event):
    lector.detener()
    estado_txt.set_text("Estado: lectura detenida")
    estado_txt.set_color("#FFAA00")
    fig.canvas.draw_idle()


def on_guardar(event):
    nombre = lector.guardar_csv()
    if nombre:
        estado_txt.set_text(f"Guardado: {nombre}")
        estado_txt.set_color("#AAFFAA")
        fig.canvas.draw_idle()


def on_limpiar(event):
    with lector.lock:
        lector.n_canales = None
        lector.tiempos.clear()
        lector.canales = []
        lector.historial = []
        lineas_plot.clear()
    for coleccion in list(ax.lines):
        coleccion.remove()
    for coleccion in list(ax2.lines):
        coleccion.remove()
    global linea_i_suave, linea_torque, linea_potencia
    linea_i_suave, = ax2.plot([], [], color="#80CBC4", linewidth=1.6, label=f"I prom. (Canal {CANAL_ANALISIS})")
    linea_torque, = ax2.plot([], [], color="#FFD54F", linewidth=1.6, label=f"T = Kt·I (Kt={K_TORQUE_EFECTIVO:.4f})")
    linea_potencia, = ax2.plot([], [], color="#EF9A9A", linewidth=1.6, label="Pe = V·I")
    ax.legend_ and ax.legend_.remove()
    ax2.legend_ and ax2.legend_.remove()
    ax2.legend(
        loc="upper right",
        facecolor="#2D2D2D",
        edgecolor="#555555",
        labelcolor="white",
        fontsize=8,
    )
    valor_txt.set_text("")
    formula_txt.set_text("Formulas en espera de datos...")
    fig.canvas.draw_idle()


btn_con.on_clicked(on_conectar)
btn_ini.on_clicked(on_iniciar)
btn_det.on_clicked(on_detener)
btn_csv.on_clicked(on_guardar)
btn_lmp.on_clicked(on_limpiar)

# ============================================================
#  ANIMACION
# ============================================================

ani = animation.FuncAnimation(
    fig, actualizar,
    interval=INTERVAL_MS,
    blit=False,
    cache_frame_data=False,
)

plt.show()

# Limpieza al cerrar la ventana
lector.desconectar()
print("[OK] Programa cerrado correctamente")
