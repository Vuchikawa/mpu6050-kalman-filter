import time

import matplotlib.pyplot as plt
import numpy as np
import numpy.typing as npt

from mpu6050_kalman_filter.kalman import KalmanFilter
from mpu6050_kalman_filter.sources import SerialSource

# Constants
PORT = "COM3"
BAUD_RATE = 115200
PLOT_WINDOW_SECONDS = 10.0
GRAVITY = 9.80665
GYRO_STD = np.float64(0.0007018408775055646)
GYRO_BIAS = np.float64(-0.05599570266666667)
AY_STD = np.float64(0.013812062450142645)
AZ_STD = np.float64(0.020087826153220245)


# Kalman matrices
def calculate_Q(
    dt: np.float64,
    gyro_std: np.float64,
):
    """Calcula a covariância do ruído do processo pelo giroscópio."""

    Q = np.array([[(dt**2) * (gyro_std**2), 0], [0, 0]])
    return Q


def calculate_R(
    az: np.float64,
    ay_std: np.float64,
    ay: np.float64,
    az_std: np.float64,
):
    """Calcula a variância angular propagada do acelerômetro."""

    num = az**2 * ay_std**2 + ay**2 * az_std**2
    den = (ay**2 + az**2) ** 2
    R = np.array([[num / den]])
    return R


def calculate_A(dt: np.float64):
    """Monta a matriz de transição para o intervalo informado."""

    return np.array([[1, -dt], [0, 1]])


def calculate_B(dt: np.float64):
    """Monta a matriz de controle para o intervalo informado."""

    return np.array([[dt], [0]])


# Main routine
def main() -> None:
    """Lê o sensor, estima o ângulo e atualiza o gráfico em tempo real."""

    # Plot
    plt.ion()
    fig, ax = plt.subplots()
    (line_acc,) = ax.plot([], [], label="Accelerometer", color="tab:orange", alpha=0.75)
    (line_theta,) = ax.plot([], [], label="Kalman", color="tab:blue", zorder=3)
    (line_gyro,) = ax.plot(
        [],
        [],
        label="Gx integrado",
        color="tab:green",
        linestyle="--",
        alpha=0.85,
        zorder=4,
    )
    ax.set_xlabel("Tempo [s]")
    ax.set_ylabel("Angulo [graus]")
    ax.grid(True)
    ax.legend()
    plt.show(block=False)

    # Sample
    serial_monitor = SerialSource(PORT, BAUD_RATE)
    sample = serial_monitor.read_sample()
    last_reading_time = time.perf_counter()
    start_time = last_reading_time
    z = np.arctan2(sample.Ay, sample.Az)
    dt = np.float64(0)

    # Matrices
    A = calculate_A(dt)
    B = calculate_B(dt)
    mu = np.array([[z], [GYRO_BIAS]])
    S = np.array([[0.0, 0.0], [0.0, 0.0]])
    C = np.array([[1, 0]])
    R = calculate_R(np.float64(sample.Az), AY_STD, np.float64(sample.Ay), AZ_STD)
    Q = calculate_Q(dt, GYRO_STD)
    kalman_filter = KalmanFilter(A, B, C, Q, R, mu, S)

    # History
    hist_mu: list[npt.NDArray[np.float64]] = [mu.copy()]
    hist_z: list[np.float64] = [np.float64(z)]
    hist_gyro: list[np.float64] = [np.float64(z)]
    instants = [0.0]

    try:
        while True:
            # Sample
            sample = serial_monitor.read_sample()
            current_reading_time = time.perf_counter()
            dt = np.float64(current_reading_time - last_reading_time)

            # Matrices
            kalman_filter.A = calculate_A(dt)
            kalman_filter.B = calculate_B(dt)
            kalman_filter.R = calculate_R(
                np.float64(sample.Az), AY_STD, np.float64(sample.Ay), AZ_STD
            )
            kalman_filter.Q = calculate_Q(dt, GYRO_STD)

            # Predict
            u = np.array([[sample.Gx]])
            _mu_pred, _S_pred = kalman_filter.predict(u)

            # Correction
            z = np.arctan2(sample.Ay, sample.Az)
            mu, S = kalman_filter.update(z)

            # History update
            hist_mu.append(mu.copy())
            hist_z.append(np.float64(z))
            hist_gyro.append(hist_gyro[-1] + np.float64(sample.Gx - GYRO_BIAS) * dt)
            instants.append(current_reading_time - start_time)

            # Angle conversion
            theta_kalman = [np.rad2deg(value[0, 0]) for value in hist_mu]
            theta_gyro = [np.rad2deg(value) for value in hist_gyro]
            theta_z = [np.rad2deg(value) for value in hist_z]

            # Plot window
            window_start = max(0.0, instants[-1] - PLOT_WINDOW_SECONDS)
            window_end = window_start + PLOT_WINDOW_SECONDS
            window_index = next(
                index
                for index, instant in enumerate(instants)
                if instant >= window_start
            )

            # Plot data
            line_theta.set_data(instants[window_index:], theta_kalman[window_index:])
            line_acc.set_data(instants[window_index:], theta_z[window_index:])
            line_gyro.set_data(instants[window_index:], theta_gyro[window_index:])

            # Plot scale
            ax.set_xlim(window_start, window_end)
            ax.relim()
            ax.autoscale_view(scalex=False, scaley=True)

            # Plot refresh
            fig.canvas.draw()
            fig.canvas.flush_events()
            plt.pause(0.001)

            # Timing update
            last_reading_time = current_reading_time
    except KeyboardInterrupt:
        pass
    finally:
        # Shutdown
        serial_monitor.close()


if __name__ == "__main__":
    main()
