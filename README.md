# Ball and Beam con ESP32 y MicroPython

Control de posición de una bola sobre una viga inclinada por un servomotor. La referencia se fija con un slider físico o desde el celular, por una página web servida por el propio ESP32. Se implementan y se comparan dos estrategias de control: **PID por asignación de polos** y **realimentación de estados con observador de estado extendido (SF + ESO)**.

Proyecto final de la materia Control, Ingeniería Mecatrónica, Universidad Nacional de Colombia, Sede Bogotá (2026-2).

<p align="center">
  <img src="montaje.jpeg" alt="Montaje del ball and beam" width="720">
  <br>
  <em>Montaje final.</em>
</p>

## Contenido

- [Hardware](#hardware)
- [Conexiones](#conexiones)
- [Estructura del repositorio](#estructura-del-repositorio)
- [Modelo](#modelo)
- [Controladores](#controladores)
- [Puesta en marcha](#puesta-en-marcha)
- [Interfaz web](#interfaz-web)
- [Resultados](#resultados)
- [Limitaciones](#limitaciones)
- [Créditos y licencia](#créditos-y-licencia)

## Hardware

| Componente | Detalle |
|---|---|
| Microcontrolador | ESP32 (MicroPython) |
| Sensor | VL53L0X, láser de tiempo de vuelo, por I2C |
| Actuador | Servo de 5 V con piñones metálicos (clase MG90S) |
| Referencia | Slider analógico |
| Bola | Maciza, 40 mm de diámetro |
| Viga | Canal de aluminio de 400 mm, sobre soportes de madera de 200 mm |
| Transmisión | Brazo de servo de 13 mm y barra de 140 mm |

Geometría: con un brazo de 13 mm y la viga de ~425 mm entre el pivote y el tornillo de la barra, la viga solo se inclina **±1,65°** (el brazo está limitado por software a ±70°). Es la principal limitación de velocidad del sistema.

## Conexiones

| Señal | Pin del ESP32 |
|---|---|
| SDA (VL53L0X) | GPIO 21 |
| SCL (VL53L0X) | GPIO 22 |
| Servo (PWM) | GPIO 18 |
| Slider (ADC) | GPIO 34 (ADC1; el ADC2 no funciona con WiFi) |

Alimentación: sensor y slider a 3,3 V; servo a 5 V desde una fuente externa; **todas las tierras unidas**. Se usan capacitores de desacople cerca del servo para evitar reinicios del ESP32.

## Estructura del repositorio

| Archivo | Función |
|---|---|
| `ball_and_beam.py` | Hardware, configuración, calibración y lazo de control por consola |
| `controladores.py` | Lógica pura de los controladores (PID, SF + ESO), referencia trapezoidal y filtro de medida. Es la misma que se usa en la simulación |
| `vl53l0x_nb.py` | Driver del sensor, de [antirez/vl53l0x-nb](https://github.com/antirez/vl53l0x-nb) (MIT) |
| `app_web.py` | Aplicación completa: lazo de control + servidor web |
| `web.py` | Servidor HTTP mínimo y conexión WiFi o punto de acceso |
| `pagina.html` | Interfaz web (sin dependencias externas) |
| `servidor_minimo.py` | Prueba de red del ESP32, sin control |
| `prueba_hardware.py` | Pruebas de sensor, servo y slider |
| `modelo_simulacion.py` | Simulación en Python (computador) de los dos controladores |
| `datos/` | Datos reales de las corridas (CSV) |

## Modelo

Para ángulos pequeños de la viga, la bola que rueda sin deslizar cumple

```
ÿ = kb · θ        kb = (5/7)·g ≈ 7 m/s² por rad   (bola maciza sobre fondo plano)
```

con `y` la distancia del sensor a la superficie de la bola y `θ` el ángulo de la viga (positivo cuando baja el extremo del servo). Es un doble integrador. La relación entre el giro del brazo del servo α y la viga es

```
θ = asin( d · sin(α) / L )       d = 13 mm,  L ≈ 425 mm
```

`kb` se puede medir con la función `calibrar()` (dos ensayos con la viga inclinada en sentidos opuestos). El valor de diseño usado por defecto es `KB = 5.0`.

## Controladores

Ambos entregan el ángulo de viga deseado `θ`, que luego se convierte al pulso del servo. Periodo de diseño del lazo: Ts = 50 ms (20 Hz).

**PID por asignación de polos.** Se igualan los coeficientes del polinomio característico con un polo triple en −p:

```
s³ + kb·Kd·s² + kb·Kp·s + kb·Ki = (s + p)³
Kp = 3p²/kb     Ki = p³/kb     Kd = 3p/kb          (p = 1,0)
```

**Realimentación de estados + observador extendido (SF + ESO).**

```
θ = ( r̈ − ŵ − k1·(ŷ − r) − k2·(v̂ − ṙ) ) / kb       k1 = p²,  k2 = 2p   (p = 1,25)
```

El observador (ancho de banda ω = 3,5) estima posición, velocidad y una perturbación `w` que absorbe el desnivel del riel, la fricción y el error de `kb`.

**Para que funcione en la realidad** se agregaron: derivada filtrada, anti-windup (la integral solo actúa cerca de la referencia y sin saturación), referencia trapezoidal (0,06 m/s y 0,04 m/s²), filtro de medida que descarta saltos y detecta bola perdida, y filtro de primer orden sobre la orden al servo (τ = 0,1 s).

## Puesta en marcha

1. Instala MicroPython en el ESP32 y copia al dispositivo: `ball_and_beam.py`, `controladores.py`, `vl53l0x_nb.py`, `web.py`, `app_web.py` y `pagina.html`.
2. Ajusta si hace falta el bloque de configuración de `ball_and_beam.py` (pines, geometría, `SIGNO_SERVO`, `CENTRO_US`, `KB`).
3. Desde la consola (por ejemplo, Thonny):

```python
centrar()              # el brazo debe quedar horizontal y la barra vertical
medir_ruido()          # ruido del sensor y tiempo por lectura
probar_sentido()       # el extremo del servo debe bajar; si sube, SIGNO_SERVO = -1
calibrar()             # mide kb y el centro del servo con la bola
res = correr("eso", 40)    # SF + ESO durante 40 s (referencia con el slider)
res = correr("pid", 40)    # PID
resumen(res)               # métricas del ensayo
volcar(res)                # CSV: t_s, ref_mm, y_mm, theta_deg
```

Parar: `Ctrl+C` (el servo vuelve al centro).

## Interfaz web

Escribe tu red en `WIFI_SSID` y `WIFI_CLAVE` de `app_web.py` y ejecútalo. El ESP32 imprime la dirección a abrir en el navegador del celular. Si no logra entrar a la red (el ESP32 solo usa 2,4 GHz), crea la suya:

- Red `BallAndBeam`, clave `ballbeam123`
- Dirección `http://192.168.4.1`

La página permite elegir PID o SF + ESO, parar, fijar la referencia (tocando la viga, con un deslizador o con el slider físico), ver la bola en vivo, una gráfica de los últimos 30 s y descargar los datos en CSV. Cualquiera en la misma red puede controlar la viga: no tiene autenticación.

<p align="center">
  <img src="interfaz.png" alt="Interfaz web" width="480">
</p>

## Resultados

Escalón real de 90 a 150 mm, una corrida de cada controlador, banda de ±10 mm:

| Métrica | PID | SF + ESO |
|---|---|---|
| Entra a la banda (s) | 1,2 | 3,4 |
| Sobrepico (%) | 17 | 22 |
| Error en régimen (mm) | 1,7 | 0,8 |
| θ rms (°) | 0,48 | 0,37 |

El PID responde más rápido. El ESO sostiene mejor la posición (con la bola en 90 mm el error rms fue 1,5 mm contra 8,8 mm del PID) y mueve menos la viga. En estas corridas la referencia se movió a mano con el slider y se pasó de 150 mm, lo que infla el sobrepico de las dos. Son corridas únicas: la comparación es indicativa, no concluyente.

<p align="center">
  <img src="docs/comparacion_real.png" alt="Respuesta real de PID y SF + ESO" width="640">
</p>

## Limitaciones

- La viga solo se inclina ±1,65°, lo que limita la rapidez de respuesta.
- El riel no está perfectamente nivelado a lo largo de su longitud: para sostener la bola la viga necesita unos −0,6° a −0,8° en 90 mm y −0,1° a −0,3° en 150 mm. El ESO lo absorbe mejor que el PID.
- El PID es sensible a un `kb` mal calibrado; conviene correr `calibrar()` antes.
- El lazo corre sobre MicroPython, no en una tarea FreeRTOS propia. El periodo real puede ser mayor que los 50 ms de diseño; `correr()` avisa si hay muchos retrasos.

## Créditos y licencia

- Las ganancias, el modelo, el segundo controlador, la calibración y la interfaz web son propios de este proyecto.
- Driver del sensor: [antirez/vl53l0x-nb](https://github.com/antirez/vl53l0x-nb) (licencia MIT).
- Autores: Andrea Alejandra Suárez Cuervo y Jonathan Alexander Ducuara Enciso.
