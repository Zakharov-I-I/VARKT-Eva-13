import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

# Константы
z0 = 853.459        # начальная высота над грунтом, м
v0 = -3.377         # начальная скорость, м/с (вниз)
m = 448.899         # масса капсулы с парашютом, кг
g = 16.7            # ускорение свободного падения на Еве, м/с²
CdS = 585.21        # Cd·S парашюта, м²
rho0 = 6.507        # плотность воздуха у грунта, кг/м³ (по данным KSP)
H = 15704           # высота однородной атмосферы, м (по данным KSP)
dt = 0.02           # шаг по времени, с


# Правая часть системы
def f(z, v):
    rho = rho0 * np.exp(-z / H)                  # барометрическая формула
    dz = v
    dv = rho * CdS * v**2 / (2 * m) - g
    return dz, dv


# Метод Рунге — Кутты 4-го порядка
t, z, v = 0.0, z0, v0
T, Z, V = [t], [z], [v]

while z > 0:                                     # считаем до касания грунта
    k1z, k1v = f(z, v)
    k2z, k2v = f(z + dt/2 * k1z, v + dt/2 * k1v)
    k3z, k3v = f(z + dt/2 * k2z, v + dt/2 * k2v)
    k4z, k4v = f(z + dt * k3z,   v + dt * k3v)

    z = z + dt/6 * (k1z + 2*k2z + 2*k3z + k4z)
    v = v + dt/6 * (k1v + 2*k2v + 2*k3v + k4v)
    t = t + dt

    T.append(t)
    Z.append(z)
    V.append(v)

print(f"Первый шаг: z1 = {Z[1]:.3f} м, v1 = {V[1]:.3f} м/с")
print(f"Время спуска: {T[-1]:.2f} с, скорость касания: {V[-1]:.3f} м/с")

# Данные KSP 
ksp = pd.read_excel("Ева-13_сравнение_модели_и_KSP.xlsx")
t_ksp = ksp.iloc[:, 0]          # время, с
z_ksp = ksp.iloc[:, 1]          # высота, м
v_ksp = ksp.iloc[:, 2]          # вертикальная скорость, м/с

# График 1: высота
plt.figure(figsize=(8, 5))
plt.scatter(t_ksp, z_ksp, s=8, color="tab:orange", label="данные KSP")
plt.plot(T, Z, color="tab:blue", lw=2, label="наша модель (RK4)")
plt.title("Высота над грунтом z(t)")
plt.xlabel("время t, с")
plt.ylabel("z, м")
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()
plt.savefig("график_высота.png", dpi=200)

# График 2: скорость
plt.figure(figsize=(8, 5))
plt.scatter(t_ksp, v_ksp, s=8, color="tab:orange", label="данные KSP")
plt.plot(T, V, color="tab:blue", lw=2, label="наша модель (RK4)")
plt.title("Вертикальная скорость v(t)")
plt.xlabel("время t, с")
plt.ylabel("v, м/с")
plt.grid(alpha=0.3)
plt.legend()
plt.tight_layout()
plt.savefig("график_скорость.png", dpi=200)

plt.show()