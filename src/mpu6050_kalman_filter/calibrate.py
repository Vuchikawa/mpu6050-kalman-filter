from pathlib import Path

import numpy as np
import pandas as pd
import serial
from pydantic import BaseModel
from tqdm import tqdm

PORT = "COM3"
BAUD_RATE = 115200
N_READINGS = 1500
OVERWRITE = False
CSV_PATH = Path("Data") / "raw" / "calibration.csv"


class SensorReading(BaseModel):
    Ax: float
    Ay: float
    Az: float
    Gx: float
    Gy: float
    Gz: float
    T: float


def read_sample(monitor: serial.Serial) -> SensorReading:
    while True:
        # Block until at least one full line is available.
        latest_line = monitor.readline()
        if not latest_line:
            continue

        # Drain queued lines and keep only the newest one.
        while monitor.in_waiting > 0:
            line = monitor.readline()
            if line:
                latest_line = line

        decoded = latest_line.decode("utf-8", errors="replace").strip()
        if not decoded:
            continue

        return SensorReading.model_validate_json(decoded)


serial_monitor = serial.Serial(PORT, BAUD_RATE)
readings: list[SensorReading] = []

if OVERWRITE or not CSV_PATH.exists():
    for i in tqdm(range(N_READINGS)):
        reading = read_sample(serial_monitor)
        readings.append(reading)

    df = pd.DataFrame([r.model_dump() for r in readings])
    df.to_csv(CSV_PATH)
else:
    df = pd.read_csv(CSV_PATH)

# ========================================
# Q matrix calibration (accelerometer)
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
# R matrix calibration (gyroscope)
# ========================================
gx_mean = df["Gx"].mean()
gx_var = df["Gx"].var()
gx_std = df["Gx"].std()
print("Gx")
print(f"\t mean: {gx_mean}")
print(f"\t var : {gx_var}")
print(f"\t std : {gx_std}")
