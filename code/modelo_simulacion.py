"""
Ball and beam - simulacion con la geometria REAL medida y los controladores de controladores.py
(el mismo codigo que corre en el ESP32).

Geometria: brazo del servo d = 13 mm (segundo hueco), barra (varilla) 125 mm, viga ~425 mm entre
el perno de giro y el tornillo de la barra, bola de 40 mm.
  theta = asin( d*sin(alfa) / L )    (alfa: giro del brazo; con la barra vertical en reposo)
Dos casos para kb (hay que confirmar si la bola cabe en el canal): sobre el fondo (7.0) o apoyada en
los bordes (3.6). Los controladores se disenan con un kb intermedio y se prueba que aguanten ambos.
"""
import math
import random
import sys
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

import controladores as C

G = 9.81


class Par:
    d = 0.013
    L = 0.425
    alfa_max = math.radians(70)     # limite por software del brazo
    tau_servo = 0.06                # s (SUPUESTO)
    rate_max = math.radians(300)    # rad/s del brazo (SUPUESTO)
    zona_muerta = math.radians(0.35)  # banda muerta del servo
    theta_off = math.radians(0.3)   # viga no nivelada con el servo centrado (SUPUESTO)
    c_v = 0.05                      # 1/s friccion viscosa (SUPUESTO)
    a_coul = 0.01                   # m/s^2 resistencia a la rodadura (SUPUESTO)
    sigma = 0.003                   # m ruido del sensor (SUPUESTO)
    quant = 0.001                   # m
    p_outlier = 0.01                # lecturas espurias
    t_lat = 0.035                   # s entre medir y actuar (lectura bloqueante ~33 ms)
    Ts = 0.05
    dt = 0.001
    y_min, y_max = 0.05, 0.37       # topes fisicos de la bola
    kb_dis = 5.0                    # kb de diseno (intermedio entre 3.6 y 7.0)


def theta_de_alfa(a, P=Par):
    return math.asin(max(-1.0, min(1.0, P.d * math.sin(a) / P.L)))


def alfa_de_theta(th, P=Par):
    return math.asin(C.limitar(th * P.L / P.d, -math.sin(P.alfa_max), math.sin(P.alfa_max)))


TH_MAX = theta_de_alfa(Par.alfa_max)
V_REF = 0.06   # m/s, velocidad maxima de la referencia
A_REF = 0.04   # m/s^2, aceleracion maxima de la referencia


T_STEP1, T_TAP, T_STEP2, T_FIN = 6.0, 14.0, 20.0, 30.0
V_TAP = 0.05    # m/s de velocidad que le da un golpecito a la bola


def referencia_obj(t):
    return 0.14 if t < T_STEP1 else (0.26 if t < T_STEP2 else 0.18)


def simular(modo, kb_real, seed=1, T_end=30.0, P=Par, p_pid=1.0, p_sf=1.25, wo=3.5, Tf=0.2, tau_u=0.1):
    rnd = random.Random(seed)
    if modo == "pid":
        ctrl = C.PID(p_pid, P.kb_dis, P.Ts, TH_MAX, Tf, tau_u)
    else:
        ctrl = C.SFESO(p_sf, wo, P.kb_dis, P.Ts, TH_MAX, tau_u)
    ref = C.Referencia(0.14, V_REF, A_REF, P.Ts)
    filtro = C.FiltroMedida()
    n_ctrl = int(round(P.Ts / P.dt))
    n_lat = int(round(P.t_lat / P.dt))
    N = int(T_end / P.dt)
    y, v, alfa, alfa_cmd = 0.12, 0.0, 0.0, 0.0
    cola = []  # (indice en que se aplica, alfa_cmd)
    log = {k: [] for k in ("t", "y", "r", "th", "ym")}
    tap = False
    ym = y
    for i in range(N):
        t = i * P.dt
        if i % n_ctrl == 0:
            z = y + rnd.gauss(0, P.sigma)
            valida = True
            if rnd.random() < P.p_outlier:
                z += rnd.choice((-1, 1)) * rnd.uniform(0.08, 0.3)
            ym_, _ = filtro.procesar(round(z / P.quant) * P.quant, valida)
            ym = ym_
            r, rd, ra = ref.step(referencia_obj(t))
            th_cmd = ctrl.step(r, rd, ym, ra)
            cola.append((i + n_lat, alfa_de_theta(th_cmd)))
            log["t"].append(t); log["y"].append(y); log["r"].append(r)
            log["th"].append(th_cmd); log["ym"].append(ym)
        while cola and cola[0][0] <= i:
            alfa_cmd = cola.pop(0)[1]
        err = alfa_cmd - alfa
        if abs(err) > P.zona_muerta:
            alfa += C.limitar(err / P.tau_servo, -P.rate_max, P.rate_max) * P.dt
        alfa = C.limitar(alfa, -P.alfa_max, P.alfa_max)
        theta = theta_de_alfa(alfa) + P.theta_off
        if (not tap) and t >= T_TAP:
            v += V_TAP
            tap = True
        a = kb_real * math.sin(theta) - P.c_v * v - P.a_coul * math.tanh(v / 0.004)
        v += a * P.dt
        y += v * P.dt
        if y < P.y_min or y > P.y_max:
            y, v = C.limitar(y, P.y_min, P.y_max), 0.0
    return log


def _tramo(log, t0, t1):
    idx = [i for i, t in enumerate(log["t"]) if t0 <= t < t1]
    return [log["t"][i] - t0 for i in idx], [log["y"][i] for i in idx]


def metricas(log):
    """Paso 1 (6->14 s), golpecito (14->20 s) y paso 2 (20->30 s)."""
    res = {}
    for nombre, (t0, t1, obj, y0) in (("p1", (T_STEP1, T_TAP, 0.26, 0.14)), ("p2", (T_STEP2, T_FIN, 0.18, 0.26))):
        ts, ys = _tramo(log, t0, t1)
        sgn = 1 if obj > y0 else -1
        ov = max(0.0, max(sgn * (y - obj) for y in ys)) / abs(obj - y0) * 100
        mal = [k for k, y in enumerate(ys) if abs(y - obj) > 0.01]       # banda +-10 mm
        res[nombre + "_ts"] = ts[mal[-1]] if mal else 0.0
        res[nombre + "_ov"] = ov
        fin = [abs(y - obj) for y, t in zip(ys, ts) if t > (t1 - t0) - 2.0]
        res[nombre + "_ess"] = sum(fin) / len(fin) * 1000
    ts, ys = _tramo(log, T_TAP, T_STEP2)
    res["tap_dev"] = max(abs(y - 0.26) for y in ys) * 1000
    mal = [k for k, y in enumerate(ys) if abs(y - 0.26) > 0.01]
    res["tap_rec"] = ts[mal[-1]] if mal else 0.0
    seg = [y for t, y in zip(*_tramo(log, 2.0, T_STEP1))]
    mu = sum(seg) / len(seg)
    res["vib"] = (sum((s_ - mu) ** 2 for s_ in seg) / len(seg)) ** 0.5 * 1000
    al = [math.degrees(alfa_de_theta(th)) for t, th in zip(log["t"], log["th"]) if 2.0 <= t < T_STEP1]
    ma = sum(al) / len(al)
    res["jit"] = (sum((a_ - ma) ** 2 for a_ in al) / len(al)) ** 0.5     # grados de brazo
    return res


def tabla(p_pid=1.0, p_sf=1.25, wo=3.5, Tf=0.2, tau_u=0.1, semillas=(1, 2, 3), verbose=True):
    if verbose:
        print(f"theta_max = {math.degrees(TH_MAX):.2f} deg | kb diseno = {Par.kb_dis} | Ts = {Par.Ts*1000:.0f} ms | ref v<={V_REF} m/s a<={A_REF} m/s2")
        print(f"PID: Kp={3*p_pid**2/Par.kb_dis:.3f} Ki={p_pid**3/Par.kb_dis:.3f} Kd={3*p_pid/Par.kb_dis:.3f}"
              f" (Tf={Tf}) | SF+ESO: k1={p_sf**2:.2f} k2={2*p_sf:.2f} wo={wo} | filtro de orden tau={tau_u}s")
    out, resumen = {}, {}
    for modo in ("pid", "eso"):
        for nombre, kbr in (("fondo 7.0", 7.0), ("bordes 3.6", 3.6)):
            ms = []
            for sd in semillas:
                lg = simular(modo, kbr, seed=sd, p_pid=p_pid, p_sf=p_sf, wo=wo, Tf=Tf, tau_u=tau_u)
                out[(modo, nombre, sd)] = lg
                ms.append(metricas(lg))
            peor = {k: max(m_[k] for m_ in ms) for k in ms[0]}
            resumen[(modo, nombre)] = peor
            if verbose:
                print(f"{modo.upper():4s} kb real {nombre:10s}: asent. paso1={peor['p1_ts']:.1f}s paso2={peor['p2_ts']:.1f}s | "
                      f"sobrepico {max(peor['p1_ov'], peor['p2_ov']):.0f}% | error final {max(peor['p1_ess'], peor['p2_ess']):.1f} mm | "
                      f"golpecito: desvio {peor['tap_dev']:.0f} mm, recupera {peor['tap_rec']:.1f}s | vibracion {peor['vib']:.1f} mm | vaiven del brazo {peor['jit']:.0f} deg")
    return out, resumen


def graficar(out, archivo="resultado_simulacion.png"):
    c_pid, c_sf, c_ref = "#1f5fa8", "#c8641a", "#6b6b6b"
    fig, ax = plt.subplots(2, 2, figsize=(11, 6.6), sharex=True, constrained_layout=True)
    for j, nombre in enumerate(("fondo 7.0", "bordes 3.6")):
        l1, l2 = out[("pid", nombre, 1)], out[("eso", nombre, 1)]
        a = ax[0][j]
        a.plot(l1["t"], [x * 100 for x in l1["r"]], "--", color=c_ref, lw=1.1)
        a.plot(l1["t"], [x * 100 for x in l1["y"]], color=c_pid, lw=1.4)
        a.plot(l2["t"], [x * 100 for x in l2["y"]], color=c_sf, lw=1.4)
        a.set_title(f"kb real = {nombre.split()[1]} (bola {nombre.split()[0]})", loc="left", fontsize=10)
        if j == 0:
            a.set_ylabel("posicion de la bola [cm]")
            a.text(0.3, 15.2, "referencia", color=c_ref, fontsize=9)
            a.text(29.6, 14.0, "PID", color=c_pid, fontsize=10, ha="right")
            a.text(29.6, 11.8, "SF + ESO", color=c_sf, fontsize=10, ha="right")
        b = ax[1][j]
        b.plot(l1["t"], [math.degrees(x) for x in l1["th"]], color=c_pid, lw=1.0)
        b.plot(l2["t"], [math.degrees(x) for x in l2["th"]], color=c_sf, lw=1.0)
        lim = math.degrees(TH_MAX)
        for s in (1, -1):
            b.axhline(s * lim, color=c_ref, lw=0.8, ls=":")
        b.set_ylim(-lim * 1.3, lim * 1.3)
        b.set_xlabel("tiempo [s]")
        if j == 0:
            b.set_ylabel("angulo de la viga ordenado [grados]")
            b.text(0.3, lim * 1.07, "limite del servo", color=c_ref, fontsize=9)
    for a in ax.flat:
        a.grid(True, color="#e3e3e3", lw=0.7)
        for sp in ("top", "right"):
            a.spines[sp].set_visible(False)
    fig.savefig(archivo, dpi=140)
    plt.close(fig)


if __name__ == "__main__":
    o, _ = tabla()
    graficar(o)
