"""
Generic online scale estimator.

RunningScaleEstimator tracks an exponential moving average (EMA) of squared
values and exposes the corresponding RMS scale.

It supports either:
- A single scalar scale for an entire vector (per_component=False).
- An independent scale for each vector component (per_component=True).
"""

from __future__ import annotations

from typing import Any

import numpy as np


class RunningScaleEstimator:
    """Estimate a scale online using an EMA of squared values."""

    def __init__(
        self,
        beta: float = 0.01,
        min_scale: float = 0.1,
        initial_scale: float = 1.0,
        per_component: bool = False,
        expected_size: int | None = None,
    ) -> None:
        if not 0.0 < beta <= 1.0:
            raise ValueError("beta must be in the interval (0, 1].")
        if min_scale <= 0.0:
            raise ValueError("min_scale must be positive.")
        if initial_scale <= 0.0:
            raise ValueError("initial_scale must be positive.")
        if per_component and expected_size is None:
            raise ValueError("expected_size is required when per_component=True.")
        if expected_size is not None and expected_size <= 0:
            raise ValueError("expected_size must be positive.")

        self.beta = float(beta)
        self.min_scale = float(min_scale)
        self.initial_scale = float(initial_scale)
        self.per_component = bool(per_component)
        self.expected_size = expected_size

        if self.per_component:
            self.ema_sq = np.full(
                self.expected_size,
                self.initial_scale**2,
                dtype=np.float64,
            )
        else:
            self.ema_sq = float(self.initial_scale**2)

        self.n_updates = 0

    def _get_values(self, values: np.ndarray) -> float | np.ndarray:
        if self.per_component:
            if values.size != self.expected_size:
                raise ValueError(f"Expected {self.expected_size} values, "
                                 f"received {values.size}.")
            return values

        return float(np.linalg.norm(values))

    def update(self, values: np.ndarray) -> None:
        """Update the scale estimate using a scalar or vector of raw values."""
        values = np.asarray(values, dtype=np.float64).reshape(-1)

        if not np.all(np.isfinite(values)):
            raise ValueError("Input contains NaN or infinite values.")

        sample = self._get_values(values)

        self.ema_sq = ((1.0 - self.beta) * self.ema_sq + self.beta * np.square(sample))
        self.n_updates += 1

    def merge_batch(self, sum_sq: float | np.ndarray, count: int) -> None:
        """Merge a batch of samples given as (sum of squared samples, number of samples).

        Pooled (cumulative) mean of squares over every sample merged so far:
            ema_sq <- (n * ema_sq + sum_sq) / (n + count)
        The first merge replaces the initial value. Used to combine statistics
        collected by several workers (order independent, no tuning needed).
        """
        count = int(count)
        if count <= 0:
            return

        sum_sq = np.asarray(sum_sq, dtype=np.float64)
        if self.per_component:
            sum_sq = sum_sq.reshape(-1)
            if sum_sq.size != self.expected_size:
                raise ValueError(f"Expected {self.expected_size} values, received {sum_sq.size}.")
        else:
            sum_sq = float(sum_sq)

        if not np.all(np.isfinite(sum_sq)):
            raise ValueError("Batch statistics contain NaN or infinite values.")

        n = self.n_updates
        if n == 0:
            self.ema_sq = sum_sq / count
        else:
            self.ema_sq = (n * np.asarray(self.ema_sq) + sum_sq) / (n + count)
            if not self.per_component:
                self.ema_sq = float(self.ema_sq)

        self.n_updates = n + count

    @property
    def scale(self) -> float | np.ndarray:
        """Current RMS scale, bounded below by min_scale."""
        result = np.maximum(np.sqrt(self.ema_sq), self.min_scale)
        return float(result) if np.ndim(result) == 0 else result

    def state_dict(self) -> dict[str, Any]:
        """Return a JSON-serializable state dictionary."""
        ema_sq = (np.asarray(self.ema_sq).tolist() if self.per_component else float(self.ema_sq))

        return {
            "beta": self.beta,
            "min_scale": self.min_scale,
            "initial_scale": self.initial_scale,
            "per_component": self.per_component,
            "expected_size": self.expected_size,
            "ema_sq": ema_sq,
            "n_updates": self.n_updates,
        }

    def load_state_dict(self, state: dict[str, Any]) -> None:
        """Restore the estimator from a state dictionary."""
        if bool(state["per_component"]) != self.per_component:
            raise ValueError("Saved per_component setting does not match.")
        if state["expected_size"] != self.expected_size:
            raise ValueError("Saved expected_size does not match.")

        beta = float(state["beta"])
        min_scale = float(state["min_scale"])
        initial_scale = float(state["initial_scale"])
        n_updates = int(state["n_updates"])

        if not 0.0 < beta <= 1.0:
            raise ValueError("Saved beta must be in the interval (0, 1].")
        if min_scale <= 0.0 or initial_scale <= 0.0:
            raise ValueError("Saved scales must be positive.")
        if n_updates < 0:
            raise ValueError("Saved n_updates cannot be negative.")

        if self.per_component:
            ema_sq = np.asarray(state["ema_sq"], dtype=np.float64).reshape(-1)
            if ema_sq.size != self.expected_size:
                raise ValueError("Saved component statistics have invalid size.")
            if not np.all(np.isfinite(ema_sq)) or np.any(ema_sq < 0.0):
                raise ValueError("Saved squared statistics are invalid.")
            self.ema_sq = ema_sq
        else:
            ema_sq = float(state["ema_sq"])
            if not np.isfinite(ema_sq) or ema_sq < 0.0:
                raise ValueError("Saved squared statistic is invalid.")
            self.ema_sq = ema_sq

        self.beta = beta
        self.min_scale = min_scale
        self.initial_scale = initial_scale
        self.n_updates = n_updates
