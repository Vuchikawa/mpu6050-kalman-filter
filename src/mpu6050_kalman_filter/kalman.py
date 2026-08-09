import numpy as np
import numpy.typing as npt


class KalmanFilter:
    """Estima o estado de um sistema linear com um filtro de Kalman."""

    def __init__(
        self,
        A: npt.NDArray[np.float64],
        B: npt.NDArray[np.float64],
        C: npt.NDArray[np.float64],
        Q: npt.NDArray[np.float64],
        R: npt.NDArray[np.float64],
        mu0: npt.NDArray[np.float64],
        S0: npt.NDArray[np.float64],
    ) -> None:
        """Inicializa o filtro com suas matrizes e seu estado inicial."""

        self.A = A.copy()
        self.B = B.copy()
        self.C = C.copy()
        self.Q = Q.copy()
        self.R = R.copy()
        self.mu = mu0.copy()
        self.S = S0.copy()

    def predict(
        self,
        u: npt.NDArray[np.float64],
    ):
        """Prediz o próximo estado a partir da entrada de controle."""

        self.mu = self.A @ self.mu + self.B @ u
        self.S = self.A @ self.S @ self.A.T + self.Q
        return self.mu.copy(), self.S.copy()

    def update(
        self,
        z: np.float64,
    ):
        """Corrige a estimativa usando uma nova observação."""

        K = self.S @ self.C.T @ np.linalg.inv(self.C @ self.S @ self.C.T + self.R)
        self.mu = self.mu + K @ (z - self.C @ self.mu)
        self.S = self.S - K @ self.C @ self.S
        return self.mu.copy(), self.S.copy()
