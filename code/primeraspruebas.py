# Pruebas de hardware para el ball and beam (MicroPython en ESP32)
# Ejecutar cada prueba por separado desde la consola (REPL) o descomentando la ultima linea.
# Ajusta los pines a como hayas cableado.
#
# ANTES de probar el servo: desconectalo de la varilla de la viga.

from machine import Pin, I2C, PWM, ADC
import time

# ---------- Pines (cambialos si usas otros) ----------
PIN_SDA = 21      # VL53L0X
PIN_SCL = 22      # VL53L0X
PIN_SERVO = 18    # senal del servo
PIN_SLIDER = 34   # slider/potenciometro: usar un pin ADC1 (32-39)


# ---------- Prueba 1: el sensor aparece en el bus I2C ----------
def prueba_i2c():
    i2c = I2C(0, sda=Pin(PIN_SDA), scl=Pin(PIN_SCL), freq=400000)
    dirs = i2c.scan()
    print("Dispositivos I2C:", [hex(d) for d in dirs])
    if 0x29 in dirs:
        print("OK: VL53L0X encontrado en 0x29")
    else:
        print("No aparece 0x29: revisa 3.3V, GND, SDA y SCL")
    return i2c


# ---------- Prueba 2: servo (barrido suave y corto) ----------
def pulso_servo(pwm, us):
    # Periodo de 20 ms (50 Hz): duty = us / 20000
    pwm.duty_u16(int(us / 20000 * 65535))


def prueba_servo():
    pwm = PWM(Pin(PIN_SERVO), freq=50)
    # Rango conservador (1000-2000 us) para no forzar los topes del servo
    for us in (1500, 1400, 1300, 1400, 1500, 1600, 1700, 1600, 1500):
        pulso_servo(pwm, us)
        print("pulso", us, "us")
        time.sleep(0.6)
    pwm.deinit()


# ---------- Prueba 3: lectura del slider ----------
def prueba_slider(segundos=10):
    adc = ADC(Pin(PIN_SLIDER))
    adc.atten(ADC.ATTN_11DB)   # rango ~0-3.3 V
    t0 = time.ticks_ms()
    while time.ticks_diff(time.ticks_ms(), t0) < segundos * 1000:
        v = adc.read_u16()
        print("slider: {:5d}  ({:.0f} %)".format(v, v / 65535 * 100))
        time.sleep(0.2)


# prueba_i2c()
# prueba_servo()
prueba_slider()