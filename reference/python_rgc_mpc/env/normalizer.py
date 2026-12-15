from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any

import numpy as np
from .utils.running_stats import RunningScaleEstimator
from sim.utils.orientation import compute_alpha


class VelocityNormalizer:
    """Normalize velocity vectors or per-component velocity values."""

    def __init__(self, scale_estimator: RunningScaleEstimator, eps: float = 1e-8):
        self.scale_estimator = scale_estimator
        self.eps = float(eps)

    def normalize(self, velocity: np.ndarray) -> tuple[np.ndarray, float] | np.ndarray:
        """Normalize using the current scale, without updating it.

        For vector mode, returns (unit_direction, normalized_magnitude).
        For per-component mode, returns one normalized value per component.
        """
        velocity = np.asarray(velocity, dtype=np.float64).reshape(-1)

        if not np.all(np.isfinite(velocity)):
            raise ValueError("Velocity contains NaN or infinite values.")

        if self.scale_estimator.per_component:
            return np.tanh(velocity / (self.scale_estimator.scale + self.eps))

        magnitude = np.linalg.norm(velocity)
        direction = velocity / (magnitude + self.eps)
        normalized_magnitude = np.tanh(magnitude / (self.scale_estimator.scale + self.eps))

        return direction, float(normalized_magnitude)


class StateNormalizer:

    FORMAT_VERSION = 1
    GROUPS = ("linear", "angular", "joint")

    def __init__(
        self,
        joint_limits,
        torque_limits,
        stats_path: str | Path | None = None,
        load_stats: bool = False,
        update_enabled: bool = True,
        beta: float | dict[str, float] = 0.01,
        min_scale: float | dict[str, float] = 0.1,
        initial_scale: float | dict[str, float] = 1.0,
        eps: float = 1e-8,
    ):
        # ======================================================
        # ROBOT LIMITS
        # ======================================================
        self.joint_limits = joint_limits  # shape (12,2)
        self.torque_limits = torque_limits  # shape (12,)
        self.n_joints = 12
        self.stats_path = Path(stats_path) if stats_path is not None else None
        self.update_enabled = bool(update_enabled)

        self.eps = 1e-6

        if self.n_joints <= 0:
            raise ValueError("n_joints must be positive.")

        def get_parameter(value: float | dict[str, float], group: str) -> float:
            return float(value[group] if isinstance(value, dict) else value)

        self.scale_estimators = {
            "linear":
                RunningScaleEstimator(
                    beta=get_parameter(beta, "linear"),
                    min_scale=get_parameter(min_scale, "linear"),
                    initial_scale=get_parameter(initial_scale, "linear"),
                ),
            "angular":
                RunningScaleEstimator(
                    beta=get_parameter(beta, "angular"),
                    min_scale=get_parameter(min_scale, "angular"),
                    initial_scale=get_parameter(initial_scale, "angular"),
                ),
            "joint":
                RunningScaleEstimator(
                    beta=get_parameter(beta, "joint"),
                    min_scale=get_parameter(min_scale, "joint"),
                    initial_scale=get_parameter(initial_scale, "joint"),
                    per_component=True,
                    expected_size=self.n_joints,
                ),
        }

        self.velocity_normalizers = {
            name: VelocityNormalizer(estimator, eps=eps) for name, estimator in self.scale_estimators.items()
        }

        # Shared statistics (training with several workers):
        # workers only *collect* raw sums here; the trainer merges the batches of all
        # workers once per generation and broadcasts the new state (see NormalizerSync).
        self.collect_enabled = True
        self.sync_version = None
        self._reset_batch()

        if load_stats:
            if self.stats_path is None:
                raise ValueError("stats_path must be provided when load_stats=True.")
            self.load(self.stats_path)

    # ======================================================
    # SHARED STATISTICS (collect in workers / merge in trainer)
    # ======================================================
    def _reset_batch(self):
        self._batch = {
            "linear": [0.0, 0],
            "angular": [0.0, 0],
            "joint": [np.zeros(self.n_joints, dtype=np.float64), 0],
        }

    def accumulate_velocity(self, linear: np.ndarray, angular: np.ndarray, joint: np.ndarray):
        """Collect raw (unnormalized) velocities. Does not change the current scales."""
        if not self.collect_enabled:
            return

        linear = np.asarray(linear, dtype=np.float64).reshape(-1)
        angular = np.asarray(angular, dtype=np.float64).reshape(-1)
        joint = np.asarray(joint, dtype=np.float64).reshape(-1)

        # Skip samples from a diverged simulation instead of poisoning the statistics
        if not (np.all(np.isfinite(linear)) and np.all(np.isfinite(angular)) and np.all(np.isfinite(joint))):
            return

        self._batch["linear"][0] += float(linear @ linear)
        self._batch["linear"][1] += 1
        self._batch["angular"][0] += float(angular @ angular)
        self._batch["angular"][1] += 1
        self._batch["joint"][0] += joint * joint
        self._batch["joint"][1] += 1

    def pop_batch_stats(self) -> dict[str, Any] | None:
        """Return the collected sums (picklable) and clear them. None if nothing was collected."""
        if self._batch["linear"][1] == 0:
            self._reset_batch()
            return None

        out = {
            "linear": (self._batch["linear"][0], self._batch["linear"][1]),
            "angular": (self._batch["angular"][0], self._batch["angular"][1]),
            "joint": (self._batch["joint"][0].copy(), self._batch["joint"][1]),
        }
        self._reset_batch()
        return out

    def merge_batch_stats(self, batches) -> int:
        """Merge batches returned by pop_batch_stats (from any number of workers).

        Returns the number of samples merged.
        """
        totals = {"linear": [0.0, 0], "angular": [0.0, 0], "joint": [np.zeros(self.n_joints), 0]}
        for b in batches:
            if not b:
                continue
            for g in self.GROUPS:
                totals[g][0] = totals[g][0] + np.asarray(b[g][0], dtype=np.float64)
                totals[g][1] += int(b[g][1])

        for g in self.GROUPS:
            self.scale_estimators[g].merge_batch(totals[g][0], totals[g][1])

        return totals["linear"][1]

    def apply_sync_payload(self, payload: dict[str, Any] | None) -> None:
        """Load the state broadcast by the trainer, only if its version changed."""
        if not payload or payload.get("version") == self.sync_version:
            return
        self.load_state_dict(payload["state"])
        self.sync_version = payload["version"]

    def get_scales(self) -> dict[str, Any]:
        return {g: self.scale_estimators[g].scale for g in self.GROUPS}

    def update_velocity(self, linear: np.ndarray, angular: np.ndarray, joint: np.ndarray):
        """Update scale estimates using raw, unnormalized velocities."""
        if not self.update_enabled:
            return

        self.scale_estimators["linear"].update(linear)
        self.scale_estimators["angular"].update(angular)
        self.scale_estimators["joint"].update(joint)

    def set_robot_limits(self, joint_limits, torque_limits):
        self.joint_limits = joint_limits
        self.torque_limits = torque_limits
        self.n_joints = self.torque_limits.size

    # ======================================================
    # ---------------- FEATURE METHODS ----------------------
    # ======================================================

    def compute_alpha(self, epsilon):
        return compute_alpha(epsilon)

    def normalize_q(self, q):
        q = np.asarray(q).reshape(-1)
        return np.clip(
            2.0 * (q - self.joint_limits[:, 0]) / (self.joint_limits[:, 1] - self.joint_limits[:, 0] + self.eps) - 1.0,
            -1.0, 1.0)

    def normalize_tau(self, tau):
        tau = np.asarray(tau).reshape(-1)
        return tau / (self.torque_limits + self.eps)

    def normalize_linear_velocity(self, velocity: np.ndarray):
        return self.velocity_normalizers["linear"].normalize(velocity)

    def normalize_angular_velocity(self, velocity: np.ndarray):
        return self.velocity_normalizers["angular"].normalize(velocity)

    def normalize_joint_velocity(self, velocity: np.ndarray):
        return self.velocity_normalizers["joint"].normalize(velocity)

    def normalize_velocities(self, linear: np.ndarray, angular: np.ndarray, joint: np.ndarray):
        linear_direction, linear_magnitude = self.normalize_linear_velocity(linear)
        angular_direction, angular_magnitude = self.normalize_angular_velocity(angular)
        joint_normalized = self.normalize_joint_velocity(joint)

        linear_obs = np.concatenate((linear_direction, [linear_magnitude]))
        angular_obs = np.concatenate((angular_direction, [angular_magnitude]))

        return linear_obs, angular_obs, joint_normalized

    def state_dict(self) -> dict[str, Any]:
        """Return the complete normalizer state in JSON-compatible form."""
        return {
            "format_version": self.FORMAT_VERSION,
            "n_joints": self.n_joints,
            "scale_estimators": {
                name: estimator.state_dict() for name, estimator in self.scale_estimators.items()
            },
        }

    def save(self, path: str | Path | None = None) -> Path:
        """Save running statistics and configuration to a JSON file."""
        target = Path(path) if path is not None else self.stats_path
        if target is None:
            raise ValueError("Provide stats_path or pass a path to save().")

        if target.suffix.lower() != ".json":
            target = target.with_suffix(".json")

        target.parent.mkdir(parents=True, exist_ok=True)

        temporary = target.with_name(target.name + ".tmp")
        with temporary.open("w", encoding="utf-8") as file:
            json.dump(self.state_dict(), file, indent=4)
            file.write("\n")

        os.replace(temporary, target)
        self.stats_path = target
        return target

    def load(self, path: str | Path | None = None) -> None:
        """Load statistics from JSON.

        Loading does not automatically enable or disable updates. Set
        update_enabled=False when using fixed training statistics in validation.
        """
        target = Path(path) if path is not None else self.stats_path
        if target is None:
            raise ValueError("Provide stats_path or pass a path to load().")
        if not target.exists():
            raise FileNotFoundError(f"Normalizer statistics not found: {target}")

        with target.open("r", encoding="utf-8") as file:
            payload = json.load(file)

        self.load_state_dict(payload)
        self.stats_path = target

    def load_state_dict(self, payload: dict[str, Any]) -> None:
        """Load statistics from a dict produced by state_dict()."""
        if payload.get("format_version") != self.FORMAT_VERSION:
            raise ValueError("Unsupported normalizer format version: "
                             f"{payload.get('format_version')}")

        if int(payload["n_joints"]) != self.n_joints:
            raise ValueError(f"Saved normalizer has {payload['n_joints']} joints, "
                             f"but this instance expects {self.n_joints}.")

        saved_estimators = payload["scale_estimators"]
        if set(saved_estimators) != set(self.GROUPS):
            raise ValueError(f"Expected groups {self.GROUPS}, "
                             f"found {tuple(saved_estimators)}.")

        # Load into the existing estimators so the normalizers keep valid refs.
        for name in self.GROUPS:
            self.scale_estimators[name].load_state_dict(saved_estimators[name])
