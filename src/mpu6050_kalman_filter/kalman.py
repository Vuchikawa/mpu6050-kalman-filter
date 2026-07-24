import numpy as np
import numpy.typing as npt


class KalmanFilter:
    def __init__(
        self,
        A: npt.NDArray[np.float64],
        B: npt.NDArray[np.float64],
        C: npt.NDArray[np.float64],
        R: npt.NDArray[np.float64],
        Q: npt.NDArray[np.float64],
    ) -> None:
        self.A = A.copy()
        self.B = B.copy()
        self.C = C.copy()
        self.R = R.copy()
        self.Q = Q.copy()

    def predict(
        self,
        mu: npt.NDArray[np.float64],
        S: npt.NDArray[np.float64],
        u: npt.NDArray[np.float64],
    ):
        mu_pred = self.A @ mu + self.B @ u
        S_pred = self.A @ S @ self.A.T + self.R
        return mu_pred, S_pred

    def update(
        self,
        mu_pred: npt.NDArray[np.float64],
        S_pred: npt.NDArray[np.float64],
        z: np.float64,
    ):
        K = S_pred @ self.C.T @ np.linalg.inv(self.C @ S_pred @ self.C.T + self.Q)
        mu_new = mu_pred + K @ (z - self.C @ mu_pred)
        S_new = S_pred - K @ self.C @ S_pred
        return mu_new, S_new
