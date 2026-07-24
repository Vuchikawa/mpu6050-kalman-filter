import matplotlib.pyplot as plt
import numpy as np
import numpy.typing as npt
from scipy.stats import norm

from mpu6050_kalman_filter.kalman import KalmanFilter

# ========================================
# Inicialização
# ========================================

# Parâmetros constantes
dt = 1
Tmax = 5

# Processo / Predição
A = np.array([[1, dt], [0, 1]])
B = np.array([[dt**2/2], [dt]])

sigma_d = 0.25                                   # Desvio padrão de d [m]
sigma_v = 0.10                                   # Desvio padrão de v [m/s]
R = np.array([[sigma_d**2, 0], [0, sigma_v**2]]) # Covariância do Processo


# Observação / Correção
C = np.array([[1, 0]])

sigma_l = 0.2                    # Desvio padrão de l [m]
Q = np.array([[sigma_l**2]])     # Covariância da Observação


# Inicialização
v = 2
mu = np.array([[0], [v]])        # Estado: Posição, Velocidade
S = np.array([[0, 0], [0, 0]])   # Covariância do Estado

u = np.array([[0]])              # Vamos considerar velocidade constante (a = 0)

hist_mu: list[npt.NDArray[np.float64]] = []
hist_z: list[np.float64] = []

mpu6050_filter = KalmanFilter(A, B, C, R, Q)

fig = plt.figure(figsize=(8,6), dpi=100)
ax = fig.add_subplot(111, aspect='equal')

# ========================================
# Processo iterativo
# ========================================

for t in range(1, Tmax + 1):
    # Predição
    mu_pred, S_pred = mpu6050_filter.predict(mu, S, u)

    # Correção
    z = np.float64(np.random.normal(v * t, sigma_l))
    mu, S = mpu6050_filter.update(mu_pred, S_pred, z)

    hist_mu.append(mu)
    hist_z.append(z)

    # Plots das Gaussianas
    x = np.linspace(mu_pred[0] - 2, mu_pred[0] + 2, 50)
    y = norm.pdf(x, mu_pred[0], np.sqrt(S_pred[0, 0]))
    ax.plot(x, y, color="tab:orange", linestyle="-")

    x = np.linspace(z - 1, z + 1, 50)
    y = norm.pdf(x, z, np.sqrt(Q[0]))
    ax.plot(x, y, color="tab:blue", linestyle="-")

    x = np.linspace(mu[0] - 1, mu[0] + 1, 50)
    y = norm.pdf(x, mu[0], np.sqrt(S[0, 0]))
    ax.plot(x, y, color="tab:green", linestyle="-")


ax.axis([0, (Tmax * mu[1]) + mu[1], 0, 3])  # plot boundaries
ax.grid()
ax.legend(
    ["Predição", "Observação", "Correção"],
    bbox_to_anchor=(0, 1.02, 1, 0.2),
    mode="expand",
    borderaxespad=0,
    ncol=3,
)


fig = plt.figure(figsize=(8, 4), dpi=100)
ax = fig.add_subplot(111)

hist_z = np.array(hist_z)
hist_mu = np.array(hist_mu)
ax.plot(hist_mu[:, 0], "o-")
ax.plot(hist_z, "r*-")
ax.set_title(f"Estimativa posição: {hist_mu[-1, 0]}")
ax.axis([0, Tmax - 1, 0, mu[0] + 1])


fig = plt.figure(figsize=(8, 4), dpi=100)
ax = fig.add_subplot(111)

hist_mu = np.array(hist_mu)
ax.plot(hist_mu[:, 1], "o-")
ax.set_title(f"Estimativa velocidade: {hist_mu[-1, 1]}")
ax.axis([0, Tmax - 1, 0, mu[1] + 1])

plt.show()