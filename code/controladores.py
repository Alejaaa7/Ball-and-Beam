"""controladores.py - logica de control del ball and beam, SIN hardware.

Es Python puro (solo math): corre igual en MicroPython (ESP32) y en el computador.
Lo que se prueba en la simulacion es EXACTAMENTE este codigo, el mismo que corre en la placa.

Convenciones (SI):
  y     [m]   distancia del sensor a la bola
  r     [m]   referencia
  theta [rad] angulo de la viga; positivo = el extremo del servo baja, la bola se aleja
              del sensor y 'y' aumenta
Modelo: y'' = kb * theta   (kb en m/s^2 por rad; ver kb_bola)
"""


def limitar(x, lo, hi):
    if x < lo:
        return lo
    if x > hi:
        return hi
    return x


def kb_bola(radio, ancho_apoyo=0.0, hueca=False, g=9.81):
    """Ganancia kb de y'' = kb*theta.

    ancho_apoyo: separacion entre los dos bordes sobre los que rueda la bola cuando NO cabe
    en el canal (0 o >= 2*radio: rueda sobre el fondo plano). Con bola maciza sobre fondo
    plano kb = (5/7) g = 7.0; apoyada en dos bordes el radio de rodadura efectivo baja y kb tambien.
    """
    k = (2.0 / 3.0) if hueca else (2.0 / 5.0)
    r2 = radio * radio
    if ancho_apoyo <= 0 or ancho_apoyo >= 2 * radio:
        h2 = r2
    else:
        h2 = r2 - (ancho_apoyo / 2.0) ** 2
    return g / (1.0 + k * r2 / h2)


class Referencia:
    """Generador de referencia con velocidad Y aceleracion limitadas (perfil trapezoidal).
    El servo solo inclina la viga +-1.7 grados: una referencia en escalon lo satura y la bola
    se pasa. Con este perfil la referencia pide solo lo que la viga puede dar.
    Devuelve (r, rd, ra): posicion, velocidad y aceleracion de la referencia."""

    def __init__(self, r0, vmax, amax, Ts):
        self.r = r0
        self.rd = 0.0
        self.vmax = vmax
        self.amax = amax
        self.Ts = Ts

    def step(self, objetivo):
        e = objetivo - self.r
        v_frenado = (2.0 * self.amax * abs(e)) ** 0.5       # velocidad desde la que aun puede frenar
        v_des = limitar(v_frenado, 0.0, self.vmax)
        if e < 0:
            v_des = -v_des
        dv = limitar(v_des - self.rd, -self.amax * self.Ts, self.amax * self.Ts)
        self.rd += dv
        self.r += self.rd * self.Ts
        if abs(e) < 1e-4 and abs(self.rd) < 2 * self.amax * self.Ts:   # llego: se detiene
            self.r = objetivo
            self.rd = 0.0
            dv = 0.0
        return self.r, self.rd, dv / self.Ts


class FiltroMedida:
    """Rechaza lecturas invalidas y saltos imposibles; avisa si se pierde la bola."""

    def __init__(self, max_salto=0.06, max_malas=3, max_perdida=10):
        self.max_salto = max_salto      # m entre muestras consecutivas
        self.max_malas = max_malas      # saltos grandes seguidos antes de aceptarlos
        self.max_perdida = max_perdida  # lecturas malas seguidas = bola perdida
        self.ultima = None
        self.malas = 0

    def procesar(self, y, valida):
        """Devuelve (y_usable, perdida)."""
        if self.ultima is None:
            if valida:
                self.ultima = y
                return y, False
            return None, True
        if (not valida) or (abs(y - self.ultima) > self.max_salto and self.malas < self.max_malas):
            self.malas += 1
        else:
            self.ultima = y
            self.malas = 0
        return self.ultima, self.malas >= self.max_perdida


class PID:
    """PID por asignacion algebraica de polos para la planta kb/s^2:
         s^3 + kb*Kd s^2 + kb*Kp s + kb*Ki = (s + p)^3
    Derivada sobre la MEDICION con la velocidad de la referencia (sin pico al cambiar r), filtrada,
    integrador con anti-windup condicional y solo dentro de una banda cerca de la referencia. Salida: theta [rad] limitada a +-th_max."""

    def __init__(self, p, kb, Ts, th_max, Tf=0.1, tau_u=0.0, i_banda=0.04):
        self.Kp = 3.0 * p * p / kb
        self.Ki = p * p * p / kb
        self.Kd = 3.0 * p / kb
        self.kb = kb
        self.i_banda = i_banda          # m: el integrador solo actua cerca de la referencia
        self.Ts = Ts
        self.th_max = th_max
        self.a = Ts / (Tf + Ts)
        self.bu = Ts / (tau_u + Ts)     # filtro pasa-bajos de la orden (suaviza el servo)
        self.reset(None)

    def reset(self, y):
        self.I = 0.0
        self.y_prev = y
        self.vf = 0.0
        self.uf = 0.0

    def step(self, r, rd, y, ra=0.0):
        if self.y_prev is None:
            self.y_prev = y
        self.vf += self.a * ((y - self.y_prev) / self.Ts - self.vf)
        self.y_prev = y
        e = r - y
        u0 = self.Kp * e + self.I + self.Kd * (rd - self.vf) + ra / self.kb
        u = limitar(u0, -self.th_max, self.th_max)
        if abs(e) < self.i_banda and (u == u0 or ((e > 0) != (u0 > 0))):   # integra solo cerca de la referencia y sin saturar
            self.I += self.Ki * e * self.Ts
        self.uf += self.bu * (u - self.uf)
        return self.uf


class SFESO:
    """Realimentacion de estados + observador de estado extendido (ESO).
    Estados estimados: y, v = y', w = perturbacion total (viga no nivelada, friccion, error de kb).
        y' = v ;  v' = kb*theta + w ;  w' = 0
    Ley: theta = ( ra - w - k1 (y - r) - k2 (v - rd) ) / kb,   k1 = p^2, k2 = 2p (polos dobles en -p)
    Observador (estimador "actual"): corrige con la medicion y luego predice con el u aplicado."""

    def __init__(self, p, wo, kb, Ts, th_max, tau_u=0.0):
        self.k1 = p * p
        self.k2 = 2.0 * p
        self.kb = kb
        self.Ts = Ts
        self.th_max = th_max
        self.c1 = 3.0 * wo * Ts            # ganancias del observador (polos en -wo)
        self.c2 = 3.0 * wo * wo * Ts
        self.c3 = wo * wo * wo * Ts
        self.bu = Ts / (tau_u + Ts)     # filtro pasa-bajos de la orden (suaviza el servo)
        self.reset(None)

    def reset(self, y):
        self.yp = y        # prediccion para el instante actual
        self.vp = 0.0
        self.wp = 0.0
        self.u = 0.0

    def step(self, r, rd, y, ra=0.0):
        if self.yp is None:
            self.yp = y
        e = y - self.yp
        yh = self.yp + self.c1 * e
        vh = self.vp + self.c2 * e
        wh = self.wp + self.c3 * e
        u = (ra - wh - self.k1 * (yh - r) - self.k2 * (vh - rd)) / self.kb
        u = limitar(u, -self.th_max, self.th_max)
        u = self.u + self.bu * (u - self.u)      # lo que realmente se aplica
        self.yp = yh + self.Ts * vh
        self.vp = vh + self.Ts * (self.kb * u + wh)
        self.wp = wh
        self.u = u
        return u