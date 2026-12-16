"""web.py - servidor HTTP minimo para el ESP32 (MicroPython). Sirve pagina.html y una API JSON.

Corre en un hilo aparte (tarea de FreeRTOS) del lazo de control; ambos comparten el diccionario ESTADO.

Rutas:
    /                 la pagina (pagina.html, guardada en el ESP32)
    /estado           estado actual en JSON
    /set?ref=NNN      referencia en mm (la que se usa si fuente = app)
    /modo?m=...       pid | eso | stop
    /fuente?f=...     app | slider   (de donde sale la referencia)
Todas las rutas que cambian algo devuelven tambien el estado.
"""
import socket
import time

try:
    import json
except ImportError:
    import ujson as json

ESTADO = {
    "modo": "stop",          # stop | pid | eso
    "fuente": "app",         # app | slider
    "ref_mm": 200.0,         # referencia pedida desde la app
    "y_mm": 0.0,             # posicion medida de la bola (distancia del sensor a su superficie)
    "r_mm": 0.0,             # referencia suavizada que sigue el controlador
    "theta_deg": 0.0,        # angulo ordenado a la viga
    "t": 0.0,                # s desde que arranco el controlador actual
    "retrasos": 0,           # ciclos en que el lazo tardo mas que TS
    "alerta": "",
    "y_min_mm": 90,
    "y_max_mm": 310,
    "ts_ms": 50,
    "ip": "",
}


# ----------------------------- red -----------------------------
def conectar_wifi(ssid, clave, espera=15):
    """Se conecta a una red WiFi existente. Devuelve la IP o None."""
    import network
    wlan = network.WLAN(network.STA_IF)
    wlan.active(True)
    if not wlan.isconnected():
        wlan.connect(ssid, clave)
        t0 = time.ticks_ms()
        while not wlan.isconnected() and time.ticks_diff(time.ticks_ms(), t0) < espera * 1000:
            time.sleep_ms(200)
    if wlan.isconnected():
        return wlan.ifconfig()[0]
    wlan.active(False)
    return None


def crear_ap(nombre, clave):
    """Crea la red propia del ESP32 (el celular se conecta a ella). Devuelve la IP."""
    import network
    ap = network.WLAN(network.AP_IF)
    ap.active(True)
    ap.config(essid=nombre, password=clave, authmode=3)    # 3 = WPA2-PSK (clave de 8+ caracteres)
    return ap.ifconfig()[0]


# ----------------------------- http -----------------------------
def _enviar(cl, datos):
    if isinstance(datos, str):
        datos = datos.encode()
    if hasattr(cl, "write"):
        cl.write(datos)          # MicroPython: escribe todo
    else:
        cl.sendall(datos)        # CPython (pruebas en el computador)


def _cabecera(cl, tipo, codigo="200 OK"):
    _enviar(cl, "HTTP/1.0 %s\r\nContent-Type: %s\r\nCache-Control: no-store\r\nConnection: close\r\n\r\n" % (codigo, tipo))


def _json(cl):
    _cabecera(cl, "application/json")
    _enviar(cl, json.dumps(ESTADO))


def _archivo(cl, nombre, tipo):
    try:
        f = open(nombre, "rb")
    except OSError:
        _cabecera(cl, "text/plain; charset=utf-8", "404 Not Found")
        _enviar(cl, "Falta el archivo %s en el ESP32." % nombre)
        return
    _cabecera(cl, tipo)
    try:
        while True:
            trozo = f.read(1024)
            if not trozo:
                break
            _enviar(cl, trozo)
    finally:
        f.close()


def _param(consulta, clave):
    for par in consulta.split("&"):
        k, _, v = par.partition("=")
        if k == clave:
            return v
    return None


def _atender(cl, espera=3):
    cl.settimeout(espera)                              # un cliente mudo no debe bloquear el servidor
    datos = cl.recv(1024)
    if not datos:
        return
    partes = datos.split(b"\r\n", 1)[0].decode().split(" ")
    if len(partes) < 2:
        return
    ruta, _, q = partes[1].partition("?")
    if ruta == "/":
        print("web: pagina pedida")
        _archivo(cl, "pagina.html", "text/html; charset=utf-8")
    elif ruta == "/estado":
        _json(cl)
    elif ruta == "/set":
        try:
            v = float(_param(q, "ref"))
            ESTADO["ref_mm"] = round(min(max(v, ESTADO["y_min_mm"]), ESTADO["y_max_mm"]), 1)
        except (TypeError, ValueError):
            pass
        _json(cl)
    elif ruta == "/modo":
        m = _param(q, "m")
        if m in ("pid", "eso", "stop"):
            ESTADO["modo"] = m
        _json(cl)
    elif ruta == "/fuente":
        f = _param(q, "f")
        if f in ("app", "slider"):
            ESTADO["fuente"] = f
        _json(cl)
    else:
        _cabecera(cl, "text/plain; charset=utf-8", "404 Not Found")
        _enviar(cl, "No existe")


def servir(puerto=80):
    s = socket.socket()
    try:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    except Exception:
        pass
    try:
        s.bind(("0.0.0.0", puerto))
    except OSError:
        print("web: el puerto %d esta ocupado (ya hay un servidor corriendo). Reinicia con Ctrl+D." % puerto)
        return
    s.listen(4)
    print("web: servidor en el puerto %d" % puerto)
    while True:
        try:
            cl, _ = s.accept()
        except OSError:
            continue
        try:
            _atender(cl)
        except Exception as e:
            print("web:", e)
        finally:
            try:
                cl.close()
            except Exception:
                pass


# ------------- modo sin hilos: el lazo de control atiende las peticiones entre ciclos -------------
def abrir(puerto=80):
    """Socket de escucha NO bloqueante, para llamar a atender_pendientes() desde el lazo."""
    s = socket.socket()
    try:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    except Exception:
        pass
    s.bind(("0.0.0.0", puerto))
    s.listen(4)
    s.setblocking(False)
    print("web: servidor listo en el puerto %d (sin hilos)" % puerto)
    return s


def atender_pendientes(s, maximo=2):
    """Atiende las conexiones que estan esperando. Si no hay ninguna, vuelve de inmediato."""
    for _ in range(maximo):
        try:
            cl, _ = s.accept()
        except OSError:
            return
        try:
            _atender(cl, 0.15)           # corto: un cliente mudo no debe frenar el control
        except Exception as e:
            print("web:", e)
        finally:
            try:
                cl.close()
            except Exception:
                pass