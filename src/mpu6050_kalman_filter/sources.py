import serial
from pydantic import BaseModel


class SensorReading(BaseModel):
    """Representa uma leitura dos eixos e da temperatura do sensor."""

    Ax: float
    Ay: float
    Az: float
    Gx: float
    Gy: float
    Gz: float
    T: float


class SerialSource:
    """Fornece leituras do sensor recebidas por uma porta serial."""

    def __init__(self, port: str, baud_rate: int, timeout: float | None = None):
        """Abre a conexão serial com os parâmetros informados."""

        self.serial = serial.Serial(port, baud_rate, timeout=timeout)
        self.serial.reset_input_buffer()

    def read_sample(self) -> SensorReading:
        """Lê e valida a amostra completa mais recente disponível."""

        while True:
            # Block until at least one full line is available.
            latest_line = self.serial.readline()
            if not latest_line:
                continue

            # Drain queued lines and keep only the newest one.
            while self.serial.in_waiting > 0:
                line = self.serial.readline()
                if line:
                    latest_line = line

            decoded = latest_line.decode("utf-8", errors="replace").strip()
            if not decoded:
                continue

            return SensorReading.model_validate_json(decoded)

    def close(self) -> None:
        """Fecha a conexão serial, caso ela esteja aberta."""

        if self.serial.is_open:
            self.serial.close()
