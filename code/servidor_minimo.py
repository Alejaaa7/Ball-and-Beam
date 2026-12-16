"""servidor_minimo.py - prueba de red del ESP32, sin control ni hilos.
Crea la red BallAndBeam (clave ballbeam123) y responde una pagina de prueba en http://192.168.4.1
Cada conexion que llega se imprime aqui. Detener: Ctrl+C."""
import network
import socket

ap = network.WLAN(network.AP_IF)
ap.active(True)
ap.config(essid="BallAndBeam", password="ballbeam123", authmode=3)
ip = ap.ifconfig()[0]
print("Red BallAndBeam activa:", ap.active(), ap.ifconfig())

s = socket.socket()
try:
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
except Exception:
    pass
s.bind(("0.0.0.0", 80))
s.listen(2)
print("Conecta el celular a BallAndBeam y abre  http://%s" % ip)
print("Esperando conexiones...")
while True:
    cl, addr = s.accept()
    print("Llego una conexion desde", addr)
    try:
        cl.settimeout(3)
        pedido = cl.recv(512)
        print("  pidio:", pedido.split(b"\r\n")[0])
        cl.write(b"HTTP/1.0 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nConnection: close\r\n\r\n"
                 b"<h1>Hola desde el ESP32</h1><p>La red y el servidor funcionan.</p>")
    except Exception as e:
        print("  error:", e)
    finally:
        cl.close()