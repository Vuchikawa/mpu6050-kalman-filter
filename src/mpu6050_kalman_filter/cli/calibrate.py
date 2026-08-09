from pathlib import Path

import numpy as np
import pandas as pd
from tqdm import tqdm

from mpu6050_kalman_filter.sources import SensorReading, SerialSource

PORT = "COM3"
BAUD_RATE = 115200
N_READINGS = 1500
OVERWRITE = False
CSV_PATH = Path("Data") / "raw" / "calibration.csv"


def main() -> None:
    """Coleta ou carrega amostras e calcula estatísticas de calibração."""

    readings: list[SensorReading] = []

    if OVERWRITE or not CSV_PATH.exists():
        serial_monitor = SerialSource(PORT, BAUD_RATE)
        try:
            for i in tqdm(range(N_READINGS)):
                reading = serial_monitor.read_sample()
                readings.append(reading)
        finally:
            serial_monitor.close()

        df = pd.DataFrame([r.model_dump() for r in readings])
        df.to_csv(CSV_PATH)
    else:
        df = pd.read_csv(CSV_PATH)

    # ========================================
    # R matrix calibration (accelerometer)
    # ========================================

    df["theta"] = np.arctan2(df["Ay"], df["Az"])
    theta_mean = df["theta"].mean()
    theta_var = df["theta"].var()
    theta_std = df["theta"].std()
    print("Theta")
    print(f"\t mean: {theta_mean}")
    print(f"\t var : {theta_var}")
    print(f"\t std : {theta_std}")

    Ay_var = df["Ay"].var()
    Ay_std = df["Ay"].std()
    print("Ay")
    print(f"\t var : {Ay_var}")
    print(f"\t std : {Ay_std}")

    Az_var = df["Az"].var()
    Az_std = df["Az"].std()
    print("Az")
    print(f"\t var : {Az_var}")
    print(f"\t std : {Az_std}")

    # ========================================
    # Q matrix calibration (gyroscope)
    # ========================================
    gx_mean = df["Gx"].mean()
    gx_var = df["Gx"].var()
    gx_std = df["Gx"].std()
    print("Gx")
    print(f"\t mean: {gx_mean}")
    print(f"\t var : {gx_var}")
    print(f"\t std : {gx_std}")


if __name__ == "__main__":
    main()
