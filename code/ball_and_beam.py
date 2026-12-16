"""ball_and_beam.py - firmware MicroPython (ESP32) del ball and beam.

Basado en la idea del repo leo-berte/ball_and_beam (lazo a periodo fijo, referencia, PID con
derivada filtrada, anti-windup, servo en grados), pero con: modelo propio, ganancias calculadas,
sensor VL53L0X en mm, un segundo controlador (estados + observador extendido) y calibracion.

Archivos que van en el ESP32 (en la misma carpeta que vl53l0x_nb.py):
    ball_and_beam.py   controladores.py

Pasos (desde Thonny, con el archivo abierto, F5, y luego en la consola):
    centrar()            servo al centro; el brazo debe quedar horizontal y la barra vertical
    medir_ruido()        lee el sensor quieto (ruido y tiempo por lectura)
    probar_sentido()     el extremo del SERVO debe BAJAR un poco; si sube, SIGNO_SERVO = -1
    calibrar()           mide kb y el centro del servo con la bola (te pide ponerla)
    res = correr("eso", 40)   control con estados + observador, 40 s (mueve el slider)
    res = correr("pid", 40)   control PID
    volcar(res)               imprime CSV para graficar y comparar en el informe
Parar: Ctrl+C (el servo vuelve al centro).
"""
import time
import math
from array import array
from machine import Pin, I2C, PWM, ADC

try:
    from proyectocontrol import controladores as C
except ImportError:
    import controladores as C
try:
    from proyectocontrol import vl53l0x_nb
except ImportError:
    import vl53l0x_nb

# ============================ CONFIGURACION ============================
# --- pines ---
PIN_SDA, PIN_SCL = 21, 22
PIN_SERVO = 18
PIN_SLIDER = 34                # ADC1 (32-39); el ADC2 no sirve con WiFi

# --- geometria medida (m) ---
D_BRAZO = 0.013                # eje del servo -> tornillo de la barra (segundo hueco)
L_VIGA = 0.425                 # perno de giro -> tornillo de la barra (CONFIRMAR con regla)
ALFA_MAX_DEG = 70              # limite por software del giro del brazo (mas es perder linealidad)

# --- servo ---
CENTRO_US = 1530               # pulso con la viga horizontal (calibrar() lo ajusta)
US_POR_GRADO = 11.0            # us por grado del brazo (MG90S ~ 10.5-11.1)
SIGNO_SERVO = -1                # -1 si al subir el pulso el extremo del servo SUBE

# --- bola / modelo: y'' = KB * theta ---
# Bola maciza de 40 mm: rodando sobre el fondo plano kb = 7.0; si NO cabe en el canal y rueda
# apoyada en los dos bordes (35 mm) kb baja a ~3.6 (C.kb_bola(0.020, 0.035)).
KB = 5.0                       # valor intermedio de partida; calibrar() lo mide de verdad

# --- control ---
TS = 0.05                      # s, periodo del lazo (20 Hz; la lectura del VL53L0X toma ~33 ms)
P_PID, TF_PID = 1.0, 0.2       # polos del PID (triple en -p) y filtro de la derivada [s]
P_ESO, WO_ESO = 1.25, 3.5      # polos de estados (dobles en -p) y ancho de banda del observador
TAU_U = 0.1                    # s, filtro de la orden al servo (menos vibracion del brazo)
V_REF, A_REF = 0.06, 0.04      # m/s y m/s^2 maximos de la referencia

# --- recorrido de la bola (lectura del sensor = distancia a la SUPERFICIE de la bola) ---
Y_MIN_MM, Y_MAX_MM = 90, 310   # extremos del slider (revisa con la bola en los topes)
SLIDER_INVERTIDO = False
# ======================================================================

TH_MAX = math.asin(D_BRAZO * math.sin(math.radians(ALFA_MAX_DEG)) / L_VIGA)   # rad (~1.65 grados)


def _iniciar_hw():
    pwm = PWM(Pin(PIN_SERVO), freq=50)
    adc = ADC(Pin(PIN_SLIDER))
    adc.atten(ADC.ATTN_11DB)
    try:
        i2c = I2C(0, scl=Pin(PIN_SCL), sda=Pin(PIN_SDA), freq=400000)
        if 0x29 not in i2c.scan():
            raise OSError("no aparece el VL53L0X en 0x29")
        sensor = vl53l0x_nb.VL53L0X(i2c)
    except Exception as e:
        print("I2C por hardware fallo (%s); pruebo SoftI2C" % e)
        from machine import SoftI2C
        i2c = SoftI2C(scl=Pin(PIN_SCL), sda=Pin(PIN_SDA))
        sensor = vl53l0x_nb.VL53L0X(i2c)
    return pwm, adc, sensor


pwm, adc, sensor = _iniciar_hw()


# ----------------------------- servo -----------------------------
def servo_us(us):
    us = C.limitar(us, 600, 2400)
    pwm.duty_u16(int(us / 20000.0 * 65535))


servo_us(CENTRO_US)            # al cargar el archivo el servo va al centro


def theta_a_us(theta):
    """Angulo de viga deseado [rad] -> pulso del servo [us] (cinematica del brazo)."""
    lim = math.sin(math.radians(ALFA_MAX_DEG))
    s = C.limitar(theta * L_VIGA / D_BRAZO, -lim, lim)
    return CENTRO_US + SIGNO_SERVO * math.degrees(math.asin(s)) * US_POR_GRADO


def poner_theta(theta):
    servo_us(theta_a_us(theta))


def centrar():
    servo_us(CENTRO_US)
    print("Servo al centro (%d us). Brazo horizontal, barra vertical, viga horizontal." % CENTRO_US)


def probar_sentido(grados=1.0, seg=4):
    """Inclina la viga +grados: el extremo del SERVO debe BAJAR (~7 mm con 1 grado)."""
    print("Inclinando %.1f grados durante %d s: el extremo del servo debe BAJAR." % (grados, seg))
    poner_theta(math.radians(grados))
    time.sleep(seg)
    centrar()
    print("Si subio en vez de bajar: SIGNO_SERVO = -1")


# ----------------------------- sensores -----------------------------
def leer_medida():
    """Devuelve (y [m], valida). La lectura del VL53L0X bloquea ~33 ms."""
    try:
        r = sensor.range
    except Exception:
        return 0.0, False
    if r is None or r < 20 or r > 1500:      # 8190/8191 = fuera de rango
        return 0.0, False
    return r / 1000.0, True


_slider_f = None


def leer_slider():
    """Referencia [m] desde el slider (promedio + filtro pasa-bajos)."""
    global _slider_f
    s = 0
    for _ in range(8):
        s += adc.read_u16()
    x = s / 8.0 / 65535.0
    if SLIDER_INVERTIDO:
        x = 1.0 - x
    _slider_f = x if _slider_f is None else _slider_f + 0.3 * (x - _slider_f)
    return (Y_MIN_MM + _slider_f * (Y_MAX_MM - Y_MIN_MM)) / 1000.0


def medir_ruido(n=100):
    """Con la bola quieta: promedio, desviacion y tiempo por lectura."""
    ys = []
    t0 = time.ticks_ms()
    for _ in range(n):
        y, ok = leer_medida()
        if ok:
            ys.append(y * 1000.0)
    dt = time.ticks_diff(time.ticks_ms(), t0) / float(n)
    if len(ys) < 2:
        print("Sin lecturas validas")
        return
    m = sum(ys) / len(ys)
    sd = (sum((v - m) ** 2 for v in ys) / len(ys)) ** 0.5
    print("promedio %.1f mm | ruido (desv.) %.2f mm | %.0f ms por lectura | validas %d/%d" % (m, sd, dt, len(ys), n))
    if dt > TS * 1000 - 8:
        print("OJO: la lectura tarda casi lo que dura el lazo; sube TS a %.2f" % ((dt + 15) / 1000.0))


# ----------------------------- calibracion -----------------------------
def ajuste_cuadratico(ts, ys):
    """Minimos cuadrados de y = c0 + c1 t + c2 t^2. Devuelve c2."""
    n = len(ts)
    tm = sum(ts) / n
    x = [t - tm for t in ts]
    s0 = float(n)
    s1 = sum(x)
    s2 = sum(v * v for v in x)
    s3 = sum(v ** 3 for v in x)
    s4 = sum(v ** 4 for v in x)
    t0 = sum(ys)
    t1 = sum(v * y for v, y in zip(x, ys))
    t2 = sum(v * v * y for v, y in zip(x, ys))

    def det(a, b, c, d, e, f, g, h, i):
        return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)

    D = det(s0, s1, s2, s1, s2, s3, s2, s3, s4)
    return det(s0, s1, t0, s1, s2, t1, s2, s3, t2) / D


def _esperar_bola(mensaje, seg):
    print(mensaje)
    for k in range(seg, 0, -1):
        print("  empieza en %d s ..." % k)
        time.sleep(1)


def _ensayo(theta, dur):
    """Viga fija en theta durante dur s; devuelve la aceleracion de la bola [m/s^2] o None."""
    poner_theta(theta)
    ts, ys = [], []
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < dur * 1000:
        y, ok = leer_medida()
        if ok:
            ts.append(time.ticks_diff(time.ticks_ms(), t0) / 1000.0)
            ys.append(y)
            if y * 1000 < Y_MIN_MM - 40 or y * 1000 > Y_MAX_MM + 40:
                break
    centrar()
    pts = [(t, y) for t, y in zip(ts, ys) if t >= 0.5]       # sin el arranque del servo
    if len(pts) < 8:
        return None
    return 2.0 * ajuste_cuadratico([p[0] for p in pts], [p[1] for p in pts])


def calibrar(grados=1.0, dur=1.8):
    """Mide kb (aceleracion por radian) y el centro real del servo con dos ensayos opuestos."""
    global KB, CENTRO_US
    th = math.radians(grados)
    centrar()
    time.sleep(1)
    _esperar_bola("ENSAYO 1/2: pon la bola quieta cerca del SENSOR (~%d mm)." % (Y_MIN_MM + 20), 8)
    a1 = _ensayo(+th, dur)
    _esperar_bola("ENSAYO 2/2: pon la bola quieta cerca del SERVO (~%d mm)." % (Y_MAX_MM - 20), 8)
    a2 = _ensayo(-th, dur)
    if a1 is None or a2 is None:
        print("Faltaron lecturas validas: revisa el sensor (medir_ruido()) y que la bola se mueva.")
        return None
    kb = (a1 - a2) / (2.0 * th)
    print("aceleraciones: %+.3f y %+.3f m/s^2" % (a1, a2))
    if kb < 0:
        print("kb < 0: el servo esta al reves. Pon SIGNO_SERVO = -1 y repite.")
        return None
    th_off = (a1 + a2) / (2.0 * kb)                    # viga no nivelada con el servo en el centro
    nuevo_centro = theta_a_us(-th_off)
    print("kb medido = %.2f m/s^2/rad  (diseno: %.2f)" % (kb, KB))
    print("viga desnivelada %.2f grados -> CENTRO_US %.0f -> %.0f" % (math.degrees(th_off), CENTRO_US, nuevo_centro))
    if kb < 1.5 or kb > 10:
        print("OJO: kb fuera de lo razonable (1.5 a 10). Repite el ensayo con la bola bien quieta.")
        return None
    KB, CENTRO_US = kb, int(round(nuevo_centro))
    print("Aplicado en esta sesion. Para dejarlo fijo edita:  KB = %.2f   CENTRO_US = %d" % (KB, CENTRO_US))
    centrar()
    return KB, CENTRO_US


# ----------------------------- control -----------------------------
def correr(modo="eso", segundos=40, objetivo_mm=None, cada=4):
    """modo: 'eso' (estados + observador) o 'pid'. Referencia: slider, o objetivo_mm fijo.
    cada: imprime una linea cada 'cada' muestras (0 = no imprime)."""
    y0, ok = leer_medida()
    if not ok:
        print("No leo la bola: ponla en el canal y revisa el sensor.")
        return None
    if modo == "pid":
        ctrl = C.PID(P_PID, KB, TS, TH_MAX, TF_PID, TAU_U)
    else:
        ctrl = C.SFESO(P_ESO, WO_ESO, KB, TS, TH_MAX, TAU_U)
    ctrl.reset(y0)
    ref = C.Referencia(y0, V_REF, A_REF, TS)
    filtro = C.FiltroMedida()
    filtro.procesar(y0, True)
    n = int(segundos / TS) + 2
    L_t, L_r, L_y, L_th = (array('f', [0.0] * n) for _ in range(4))
    k, retrasos, perdida = 0, 0, False
    paso_ms = int(TS * 1000)
    t_ini = time.ticks_ms()
    t_prox = time.ticks_add(t_ini, paso_ms)
    print("Corriendo '%s' %d s (Ctrl+C para parar). KB=%.2f TS=%.2f" % (modo, segundos, KB, TS))
    if cada:
        print("   t[s]  slider[mm]  ref[mm]  y[mm]  err[mm]  theta[deg]  servo[us]")
    try:
        while k < n - 1 and time.ticks_diff(time.ticks_ms(), t_ini) < segundos * 1000:
            y_raw, valida = leer_medida()
            y, perdida = filtro.procesar(y_raw, valida)
            if perdida:
                print("Bola perdida (lecturas invalidas); me detengo.")
                break
            objetivo = (objetivo_mm / 1000.0) if objetivo_mm else leer_slider()
            r, rd, ra = ref.step(objetivo)
            th = ctrl.step(r, rd, y, ra)
            poner_theta(th)
            t = time.ticks_diff(time.ticks_ms(), t_ini) / 1000.0
            L_t[k], L_r[k], L_y[k], L_th[k] = t, r, y, th
            if cada and k % cada == 0:
                print("%7.2f %9.1f %8.1f %7.1f %7.1f %9.2f %9.0f%s" % (
                    t, objetivo * 1000, r * 1000, y * 1000, (r - y) * 1000,
                    math.degrees(th), theta_a_us(th), "" if valida else "   <- lectura invalida"))
            k += 1
            resto = time.ticks_diff(t_prox, time.ticks_ms())
            if resto > 0:
                time.sleep_ms(resto)
            else:
                retrasos += 1
            t_prox = time.ticks_add(t_prox, paso_ms)
    except KeyboardInterrupt:
        print("Detenido por el usuario.")
    finally:
        centrar()
    print("%d muestras, %d con retraso (el lazo tardo mas que TS)." % (k, retrasos))
    if k and retrasos > 0.1 * k:
        print("OJO: muchos retrasos; sube TS (p.ej. %.2f) y repite." % (TS + 0.02))
    return L_t, L_r, L_y, L_th, k

def volcar(res, cada=1):
    """Imprime CSV (t[s], ref[mm], y[mm], theta[grados]) para graficar en el computador."""
    L_t, L_r, L_y, L_th, k = res
    print("t_s,ref_mm,y_mm,theta_deg")
    for i in range(0, k, cada):
        print("%.2f,%.1f,%.1f,%.3f" % (L_t[i], L_r[i] * 1000, L_y[i] * 1000, math.degrees(L_th[i])))


# print(__doc__.split("Pasos")[0].strip().split("\n")[0])
# print("Listo. Funciones: centrar(), medir_ruido(), probar_sentido(), calibrar(), correr('eso'|'pid', seg), volcar(res)")

def diagnostico(grados=3.0, seg=4):
    """Inclina la viga y muestra y(t). Pon la bola quieta cerca del SENSOR."""
    centrar()
    time.sleep(6)
    print("Inclinando %.1f grados. MIRA la viga y la bola." % grados)
    poner_theta(math.radians(grados))
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < seg * 1000:
        y, ok = leer_medida()
        print("%.2f s   y = %.1f mm   valida=%s" % (time.ticks_diff(time.ticks_ms(), t0) / 1000.0, y * 1000, ok))
    centrar()
    
def barrido_angulo(offsets=(0, 200, 400, 600, 0, -200, -400, -600, 0), seg=5):
    """Sin bola. Cada pulso dura seg s: anota el angulo de la viga que marca el celular."""
    for off in offsets:
        servo_us(CENTRO_US + off)
        print("pulso %d us (offset %+d): lee el angulo" % (CENTRO_US + off, off))
        time.sleep(seg)
    centrar()
    
def nivelar(paso=10):
    """Pon la bola en la viga. m = medir deriva | + / - = mover el centro | numero = mover esos us | Enter = terminar."""
    global CENTRO_US
    centrar()
    while True:
        s = input("CENTRO_US=%d  [m / + / - / numero / Enter] > " % CENTRO_US).strip()
        if s == "":
            break
        if s == "m":
            time.sleep(0.5)
            y1, ok1 = leer_medida()
            time.sleep(2)
            y2, ok2 = leer_medida()
            if ok1 and ok2:
                print("deriva: %+.1f mm/s  (+ = la bola se aleja del sensor)" % ((y2 - y1) * 1000 / 2.0))
            else:
                print("lectura invalida")
            continue
        try:
            d = paso if s == "+" else (-paso if s == "-" else int(s))
        except ValueError:
            print("no entendi")
            continue
        CENTRO_US += d
        servo_us(CENTRO_US)
    print("Deja fijo en el archivo:  CENTRO_US = %d" % CENTRO_US)
    
def resumen(res):
    """Metricas de un ensayo: error medio, error en regimen y actividad del servo."""
    L_t, L_r, L_y, L_th, k = res
    if k < 20:
        print("Muy pocas muestras.")
        return
    e = [(L_r[i] - L_y[i]) * 1000 for i in range(k)]
    ult = [abs(e[i]) for i in range(k) if L_t[i] > L_t[k - 1] - 5]
    th = [math.degrees(L_th[i]) for i in range(k)]
    print("IAE %.0f mm*s | error rms %.1f mm | error ult. 5 s %.1f mm | theta rms %.2f grados"
          % (sum(abs(v) for v in e) * TS, (sum(v * v for v in e) / k) ** 0.5,
             sum(ult) / len(ult), (sum(v * v for v in th) / k) ** 0.5))