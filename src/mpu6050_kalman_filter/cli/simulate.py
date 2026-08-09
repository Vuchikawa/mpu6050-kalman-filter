import matplotlib.pyplot as plt
import numpy as np
import numpy.typing as npt
import seaborn as sns
from matplotlib.widgets import Slider
from scipy.stats import norm

from mpu6050_kalman_filter.kalman import KalmanFilter


def main() -> None:
    """Simula os sensores e exibe o desempenho do filtro de Kalman."""

    rng = np.random.default_rng(seed=42)
    sns.set_theme(style="whitegrid")

    # ========================================
    # Computation
    # ========================================

    # Simulation parameters
    dt = 0.01
    frequency = 0.20
    duration = (1 / frequency) * 4
    time = np.arange(0.0, duration, dt)
    amplitude = np.deg2rad(30.0)

    # Real motion
    real_angle = amplitude * np.sin(2.0 * np.pi * frequency * time)
    angular_velocity_real = (
        amplitude * 2.0 * np.pi * frequency * np.cos(2.0 * np.pi * frequency * time)
    )

    # Sensor noise
    gyro_std = np.deg2rad(0.8)
    accelerometer_std = np.deg2rad(6.0)

    # Sensor measurements
    gyro_measurement = angular_velocity_real + rng.normal(
        loc=0.0,
        scale=gyro_std,
        size=time.size,
    )
    accelerometer_measurement = real_angle + rng.normal(
        loc=0.0,
        scale=accelerometer_std,
        size=time.size,
    )

    # Process / prediction
    A = np.array([[1, -dt], [0, 1]])
    B = np.array([[dt], [0]])
    Q = np.array([[gyro_std**2, 0], [0, 0]])

    # Observation / correction
    C = np.array([[1, 0]])
    R = np.array([[accelerometer_std**2]])

    # Initialization
    mu = np.array([[real_angle[0]], [0.0]])
    S = np.array([[0.0, 0.0], [0.0, 0.0]])
    kalman_filter = KalmanFilter(A, B, C, Q, R, mu, S)

    # History
    hist_mu: list[npt.NDArray[np.float64]] = []
    hist_mu_pred: list[npt.NDArray[np.float64]] = []
    hist_z: list[np.float64] = []
    hist_nrm_plt: list[dict[str, npt.NDArray[np.float64]]] = []
    visible_tail = 0.18

    for idx, _ in enumerate(time):
        # Prediction
        u = np.array([[gyro_measurement[idx]]])
        mu_pred, S_pred = kalman_filter.predict(u)

        # Correction
        z = accelerometer_measurement[idx]
        mu, S = kalman_filter.update(z)

        # History
        hist_mu.append(mu.copy())
        hist_mu_pred.append(mu_pred.copy())
        hist_z.append(np.float64(z))

        # Gaussian plots
        x_pred = np.linspace(mu_pred[0] - visible_tail, mu_pred[0] + visible_tail, 80)
        y_pred = norm.pdf(x_pred, mu_pred[0], np.sqrt(S_pred[0, 0]))

        x_obs = np.linspace(z - visible_tail, z + visible_tail, 80)
        y_obs = norm.pdf(x_obs, z, np.sqrt(R[0]))

        x_corr = np.linspace(mu[0] - visible_tail, mu[0] + visible_tail, 80)
        y_corr = norm.pdf(x_corr, mu[0], np.sqrt(S[0, 0]))

        hist_nrm_plt.append(
            {
                "x_pred": x_pred,
                "y_pred": y_pred,
                "x_obs": x_obs,
                "y_obs": y_obs,
                "x_corr": x_corr,
                "y_corr": y_corr,
            }
        )

    # ========================================
    # Analysis
    # ========================================

    # Kalman angle history
    hist_mu_angle = np.array([mu_i[0, 0] for mu_i in hist_mu])

    # Gyro integration
    gyro_angle = np.empty_like(time)
    gyro_angle[0] = accelerometer_measurement[0]
    gyro_angle[1:] = gyro_angle[0] + np.cumsum(gyro_measurement[1:] * dt)

    # Mean squared errors
    mse_accelerometer = float(np.mean((accelerometer_measurement - real_angle) ** 2))
    mse_gyro = float(np.mean((gyro_angle - real_angle) ** 2))
    mse_kalman = float(np.mean((hist_mu_angle - real_angle) ** 2))

    # Kalman improvement
    kalman_gain_vs_accelerometer = 100.0 * (1.0 - mse_kalman / mse_accelerometer)
    kalman_gain_vs_gyro = 100.0 * (1.0 - mse_kalman / mse_gyro)

    # Statistical validation
    print("Validacao estatistica (EQM)")
    print(f"  Acelerometro: {mse_accelerometer:.8f} rad^2")
    print(f"  Giroscopio integrado: {mse_gyro:.8f} rad^2")
    print(f"  Kalman: {mse_kalman:.8f} rad^2")
    print(f"  Ganho Kalman vs acelerometro: {kalman_gain_vs_accelerometer:.2f}%")
    print(f"  Ganho Kalman vs giroscopio integrado: {kalman_gain_vs_gyro:.2f}%")

    # ========================================
    # Figure
    # ========================================

    # Figure setup
    fig, (ax_dist, ax_time) = plt.subplots(2, 1)
    fig.subplots_adjust(bottom=0.2, hspace=0.6)
    colors = {
        "prediction": "tab:blue",
        "observation": "tab:orange",
        "correction": "tab:green",
        "real": "dimgray",
        "selected_time": "tab:red",
    }

    # Timeline plot
    sns.lineplot(
        x=time,
        y=real_angle,
        ax=ax_time,
        color=colors["real"],
        linestyle="-",
        label="Angulo real",
    )
    sns.lineplot(
        x=time,
        y=hist_mu_angle,
        ax=ax_time,
        color=colors["correction"],
        linestyle="-",
        label="Estimativa Kalman",
    )
    sns.lineplot(
        x=time,
        y=accelerometer_measurement,
        ax=ax_time,
        color=colors["observation"],
        linestyle="-",
        alpha=0.5,
        label="Acelerometro",
    )
    sns.lineplot(
        x=time,
        y=gyro_angle,
        ax=ax_time,
        color=colors["prediction"],
        linestyle="-",
        alpha=0.8,
        label="Giroscopio integrado",
    )
    line_t = ax_time.axvline(
        time[0],
        color=colors["selected_time"],
        linestyle="--",
        label="t selecionado",
    )
    ax_time.set_xlabel("Tempo [s]")
    ax_time.set_ylabel("Angulo [rad]")
    ax_time.legend(loc="upper right")

    # Slider setup
    slider_axis = fig.add_axes((0.20, 0.04, 0.60, 0.03))
    time_slider = Slider(
        ax=slider_axis,
        label="Sample",
        valmin=0,
        valmax=len(time) - 1,
        valinit=0,
        valstep=1,
    )

    def update_plot(slider_value: float) -> None:
        """Atualiza os gráficos para a amostra escolhida no controle."""

        # Read selected sample
        index = int(slider_value)
        data = hist_nrm_plt[index]

        current_time = time[index]
        current_angle_real = real_angle[index]

        # Prepare distribution data
        x_pred = np.ravel(data["x_pred"])
        y_pred = np.ravel(data["y_pred"])
        x_obs = np.ravel(data["x_obs"])
        y_obs = np.ravel(data["y_obs"])
        x_corr = np.ravel(data["x_corr"])
        y_corr = np.ravel(data["y_corr"])

        # Distribution plot
        ax_dist.clear()
        sns.lineplot(
            x=x_pred,
            y=y_pred,
            ax=ax_dist,
            color=colors["prediction"],
            linestyle="-",
            label="Predicao",
        )
        sns.lineplot(
            x=x_obs,
            y=y_obs,
            ax=ax_dist,
            color=colors["observation"],
            linestyle="-",
            label="Observacao",
        )
        sns.lineplot(
            x=x_corr,
            y=y_corr,
            ax=ax_dist,
            color=colors["correction"],
            linestyle="-",
            label="Correcao",
        )
        ax_dist.axvline(
            current_angle_real,
            color=colors["real"],
            linestyle="--",
            label="Angulo real",
        )

        # Axes setup
        ax_dist.set_xlabel("Angulo [rad]")
        ax_dist.set_ylabel("Densidade")
        ax_dist.set_title(f"Distribuicoes em t = {current_time:.2f} s")
        ax_dist.legend(loc="upper right")

        # Timeline marker
        line_t.set_xdata([current_time, current_time])

        fig.canvas.draw_idle()

    time_slider.on_changed(update_plot)
    update_plot(0)
    plt.show()


if __name__ == "__main__":
    main()
