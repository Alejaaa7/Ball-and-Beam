"""app_web.py - interfaz web por WiFi para el ball and beam (MicroPython, ESP32).

El ESP32 sirve una pagina; la abres en el navegador del celular o del computador, en la misma red.
Usa tu ball_and_beam.py tal como lo tienes (KB, CENTRO_US, SIGNO_SERVO, ganancias...), no lo modifica.

Archivos en el ESP32:  ball_and_beam.py  controladores.py  web.py  pagina.html  app_web.py
Uso: abre este archivo en Thonny, escribe tu WiFi abajo y ejecuta con F5. Imprime la direccion a abrir.
     Si no logra entrar a tu WiFi, crea su propia red (WIFI_AP) y el celular se conecta a ella.
Parar todo: Ctrl+C (el servo vuelve al centro).
"""
import time
import math

try:
    from proyectocontrol import ball_and_beam as bb
    from proyectocontrol import web
except ImportError:
    import ball_and_beam as bb
    import web

# ======================== CONFIGURACION ========================
WIFI_SSID = "TU_WIFI"
WIFI_CLAVE = "TU_CLAVE"
AP_NOMBRE = "BallAndBeam"      # red propia si no entra a tu WiFi
AP_CLAVE = "ballbeam123"       # minimo 8 caracteres
PUERTO = 80
USAR_HILO = False              # False: el lazo atiende la web entre ciclos (mas simple y seguro)
# ================================================================

E = web.ESTADO


def lazo(modo, srv=None):
    """Lazo de control mientras la app pida este modo. Mismo control que ball_and_beam.correr()."""
    C = bb.C
    y0, ok = bb.leer_medida()
    if not ok:
        E["alerta"] = "No leo la bola. Ponla en el canal y elige un controlador."
        E["modo"] = "stop"
        return
    if modo == "pid":
        ctrl = C.PID(bb.P_PID, bb.KB, bb.TS, bb.TH_MAX, bb.TF_PID, bb.TAU_U)
    else:
        ctrl = C.SFESO(bb.P_ESO, bb.WO_ESO, bb.KB, bb.TS, bb.TH_MAX, bb.TAU_U)
    ctrl.reset(y0)
    ref = C.Referencia(y0, bb.V_REF, bb.A_REF, bb.TS)
    filtro = C.FiltroMedida()
    filtro.procesar(y0, True)
    E["alerta"] = ""
    E["retrasos"] = 0
    paso_ms = int(bb.TS * 1000)
    t_ini = time.ticks_ms()
    t_prox = time.ticks_add(t_ini, paso_ms)
    try:
        while E["modo"] == modo:
            y_raw, valida = bb.leer_medida()
            y, perdida = filtro.procesar(y_raw, valida)
            if perdida:
                E["alerta"] = "Bola perdida: el sensor no la lee. Ponla en el canal y elige un controlador."
                E["modo"] = "stop"
                break
            if E["fuente"] == "slider":
                objetivo = bb.leer_slider()
            else:
                objetivo = C.limitar(E["ref_mm"], bb.Y_MIN_MM, bb.Y_MAX_MM) / 1000.0
            r, rd, ra = ref.step(objetivo)
            th = ctrl.step(r, rd, y, ra)
            bb.poner_theta(th)
            E["y_mm"] = round(y * 1000.0, 1)
            E["r_mm"] = round(r * 1000.0, 1)
            E["theta_deg"] = round(math.degrees(th), 3)
            E["t"] = round(time.ticks_diff(time.ticks_ms(), t_ini) / 1000.0, 2)
            if srv:
                web.atender_pendientes(srv)
            resto = time.ticks_diff(t_prox, time.ticks_ms())
            if resto > 0:
                time.sleep_ms(resto)
            else:
                E["retrasos"] += 1
            t_prox = time.ticks_add(t_prox, paso_ms)
    finally:
        bb.servo_us(bb.CENTRO_US)


def iniciar():
    ip = web.conectar_wifi(WIFI_SSID, WIFI_CLAVE)
    if ip is None:
        print("No pude entrar a la red '%s'. Creo mi propia red." % WIFI_SSID)
        ip = web.crear_ap(AP_NOMBRE, AP_CLAVE)
        print("Conecta el celular a la red '%s' (clave: %s)." % (AP_NOMBRE, AP_CLAVE))
    E["ip"] = ip
    E["y_min_mm"], E["y_max_mm"] = bb.Y_MIN_MM, bb.Y_MAX_MM
    E["ts_ms"] = int(bb.TS * 1000)
    E["modo"] = "stop"
    E["ref_mm"] = float((bb.Y_MIN_MM + bb.Y_MAX_MM) // 2)
    print("Abre en el navegador:  http://%s%s" % (ip, "" if PUERTO == 80 else ":%d" % PUERTO))
    srv = None
    if USAR_HILO:
        import _thread
        _thread.stack_size(12288)
        _thread.start_new_thread(web.servir, (PUERTO,))
    else:
        srv = web.abrir(PUERTO)
    try:
        while True:
            m = E["modo"]
            if m in ("pid", "eso"):
                lazo(m, srv)
            else:
                if srv:
                    web.atender_pendientes(srv)
                time.sleep_ms(20)
    except KeyboardInterrupt:
        E["modo"] = "stop"
        bb.servo_us(bb.CENTRO_US)
        print("Detenido.")


if __name__ == "__main__":
    iniciar()