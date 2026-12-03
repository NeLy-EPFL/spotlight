"""Causal temporal filtering of per-frame keypoint predictions, for real-time
use (no look-ahead, so no added latency beyond the filter's own lag).
"""

import numpy as np

# Tuned on iter2b's sub-pixel-decoded predictions at 396 fps (the best trade-off
# against a zero-phase Savitzky-Golay reference): roughly halves frame-to-frame
# jitter with under one frame of lag. Heavier smoothing adds 1-2 frames of lag.
DEFAULT_MIN_CUTOFF_HZ = 100.0
DEFAULT_BETA = 0.1


class OneEuroFilter:
    """One Euro filter (Casiez et al., CHI 2012), vectorized over keypoints.

    A first-order low-pass filter whose cutoff rises with the signal's
    speed: heavy smoothing when a keypoint is still (removing jitter), light
    smoothing when it moves fast (limiting lag).
    """

    def __init__(
        self,
        fps: float,
        min_cutoff: float = DEFAULT_MIN_CUTOFF_HZ,
        beta: float = DEFAULT_BETA,
        derivative_cutoff: float = 1.0,
    ) -> None:
        """
        Args:
            fps: Sampling rate of the input stream, in Hz.
            min_cutoff: Cutoff frequency (Hz) at zero speed. Lower means
                less jitter but more lag at low speeds.
            beta: How fast the cutoff rises with speed (per px/s). Higher
                means less lag during fast movements.
            derivative_cutoff: Cutoff frequency (Hz) for the speed estimate.
        """
        self.fps = fps
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.derivative_cutoff = derivative_cutoff
        self.reset()

    def reset(self) -> None:
        """Forgets all state, e.g. at the start of a new stream."""
        self._x = None
        self._dx = None

    def __call__(self, x: np.ndarray) -> np.ndarray:
        """Filters one frame.

        Args:
            x: Any-shaped array of coordinates for this frame, e.g.
                `(n_keypoints, 2)`. NaN entries pass through as NaN and
                restart that entry's filter state at its next valid value.

        Returns:
            Filtered array, same shape as `x`.
        """
        x = np.asarray(x, dtype=np.float64)
        if self._x is None:
            self._x = x.copy()
            self._dx = np.zeros_like(x)
            return x.copy()

        restart = np.isnan(self._x) & ~np.isnan(x)
        dx = (x - self._x) * self.fps
        dx_hat = _smooth(dx, self._dx, self._alpha(self.derivative_cutoff))
        cutoff = self.min_cutoff + self.beta * np.abs(dx_hat)
        x_hat = _smooth(x, self._x, self._alpha(cutoff))

        x_hat[restart] = x[restart]
        dx_hat[restart] = 0.0
        self._x, self._dx = x_hat, dx_hat
        return x_hat.copy()

    def _alpha(self, cutoff: float | np.ndarray) -> float | np.ndarray:
        tau = 1.0 / (2 * np.pi * cutoff)
        return 1.0 / (1.0 + tau * self.fps)


def _smooth(x: np.ndarray, prev: np.ndarray, alpha: float | np.ndarray) -> np.ndarray:
    return alpha * x + (1 - alpha) * prev
