import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# Константы
R = 700000             # радиус Евы, м
GM = 8.1717302e12      # гравитационный параметр Евы, м³/с²
g0 = 9.80665           # для перевода перегрузки в g
dt = 0.02              # шаг по времени, с
t_end = 254.04         # конец участка торможения (раскрытие парашюта), с

# Данные KSP
ksp = pd.read_csv("Eva13-KSP-entry.csv")
ksp = ksp[ksp["t_since_entry_s"] <= t_end]
t_ksp = ksp["t_since_entry_s"].values
h_ksp = ksp["altitude_asl_m"].values
V_ksp = ksp["speed_surface_m_s"].values

# Начальные условия (первая строка телеметрии)
h0 = h_ksp[0]                                              # 89965.67 м
V0 = V_ksp[0]                                              # 3878.39 м/с
theta0 = np.arcsin(ksp["vertical_speed_m_s"].values[0] / V0)   # -8.24°
phi0 = 0.0

# Табличные зависимости из KSP
# rho(h): плотность по высоте (интерполяция логарифма, т.к. плотность падает экспоненциально)
order = np.argsort(h_ksp)
h_tab = h_ksp[order]
lnrho_tab = np.log(ksp["density_kg_m3"].values[order])
def rho(h):
    return np.exp(np.interp(h, h_tab, lnrho_tab))

# m(t): масса падает из-за выгорания аблятора
m_tab = ksp["mass_kg"].values
def mass(t):
    return np.interp(t, t_ksp, m_tab)

# CdS(V): из телеметрии CdS = m * n * g0 / q, усредняем по интервалам скорости
cds_obs = m_tab * ksp["drag_load_est_g0"].values * g0 / ksp["dynamic_pressure_pa"].values
V_nodes, cds_nodes = [], []
for v in [150, 170, 190, 210, 230, 260, 300, 400, 600, 900, 1300, 1800, 2300, 2800, 3300, 3700, 3950]:
    sel = (t_ksp > 8) & (np.abs(V_ksp - v) < max(15, 0.06 * v))
    if sel.any():
        V_nodes.append(v)
        cds_nodes.append(np.median(cds_obs[sel]))
def CdS(V):
    return np.interp(V, V_nodes, cds_nodes)


# Правая часть системы
def f(t, h, V, theta, phi):
    r = R + h
    dh = V * np.sin(theta)
    dV = -GM / r**2 * np.sin(theta) - rho(h) * CdS(V) * V**2 / (2 * mass(t))
    dtheta = (V / r - GM / (V * r**2)) * np.cos(theta)
    dphi = V * np.cos(theta) / r
    return np.array([dh, dV, dtheta, dphi])


# Метод Рунге - Кутты 4-го порядка
t = 0.0
y = np.array([h0, V0, theta0, phi0])
T, H, V = [t], [y[0]], [y[1]]

while t < t_end:
    k1 = f(t, *y)
    k2 = f(t + dt/2, *(y + dt/2 * k1))
    k3 = f(t + dt/2, *(y + dt/2 * k2))
    k4 = f(t + dt, *(y + dt * k3))
    y = y + dt/6 * (k1 + 2*k2 + 2*k3 + k4)
    t += dt
    T.append(t); H.append(y[0]); V.append(y[1])

print(f"Конец участка t = {t:.2f} с: h = {H[-1]:.0f} м (KSP {h_ksp[-1]:.0f} м), "
      f"V = {V[-1]:.1f} м/с (KSP {V_ksp[-1]:.1f} м/с)")

# График 1: высота
plt.figure(figsize=(8, 5))
plt.scatter(t_ksp, h_ksp / 1000, s=8, color="tab:orange", label="данные KSP")
plt.plot(T, np.array(H) / 1000, color="tab:blue", lw=2, label="наша модель (RK4)")
plt.title("Высота h(t)")
plt.xlabel("время t, с")
plt.ylabel("h, км")
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()
plt.savefig("модель1_высота.png", dpi=200)

# График 2: скорость
plt.figure(figsize=(8, 5))
plt.scatter(t_ksp, V_ksp, s=8, color="tab:orange", label="данные KSP")
plt.plot(T, V, color="tab:blue", lw=2, label="наша модель (RK4)")
plt.title("Скорость V(t)")
plt.xlabel("время t, с")
plt.ylabel("V, м/с")
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()
plt.savefig("модель1_скорость.png", dpi=200)

plt.show()
