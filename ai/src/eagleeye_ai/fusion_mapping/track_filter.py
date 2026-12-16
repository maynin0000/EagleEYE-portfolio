"""Ego-motion compensation and map-frame vehicle state estimation."""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, hypot, isfinite, sin

import numpy as np


@dataclass(frozen=True, slots=True)
class EgoPose:
    """Ego reference pose in the local MGeo map frame."""

    timestamp_ns: int
    position_x: float
    position_y: float
    heading_rad: float

    def __post_init__(self) -> None:
        if self.timestamp_ns < 0:
            raise ValueError("timestamp_ns must be non-negative")
        if not all(isfinite(value) for value in (self.position_x, self.position_y, self.heading_rad)):
            raise ValueError("ego pose values must be finite")


@dataclass(frozen=True, slots=True)
class VehicleState:
    timestamp_ns: int
    track_id: int
    position_x: float | None
    position_y: float | None
    velocity_x: float | None
    velocity_y: float | None
    acceleration_x: float | None
    acceleration_y: float | None
    velocity_valid: bool
    tracking_status: str
    measurement_age_ms: float
    measurement_accepted: bool
    innovation_mahalanobis_sq: float | None
    filter_reason: str | None
    covariance: tuple[float, ...] | None


def relative_to_map(relative_x: float, relative_y: float, ego: EgoPose) -> tuple[float, float]:
    """Transform an Ego FLU position into the local MGeo map frame."""

    if not isfinite(relative_x) or not isfinite(relative_y):
        raise ValueError("relative position must be finite")
    heading_cos = cos(ego.heading_rad)
    heading_sin = sin(ego.heading_rad)
    return (
        ego.position_x + heading_cos * relative_x - heading_sin * relative_y,
        ego.position_y + heading_sin * relative_x + heading_cos * relative_y,
    )


class _KinematicTrackFilter:
    def __init__(
        self,
        track_id: int,
        *,
        model: str,
        process_noise_std: float,
        measurement_position_std: float,
        max_prediction_gap_seconds: float,
        min_initialization_dt_seconds: float,
        max_initialization_dt_seconds: float,
        max_initial_speed_mps: float,
        innovation_gate_threshold: float,
    ) -> None:
        if track_id < 0:
            raise ValueError("track_id must be non-negative")
        if model not in {"CV", "CA"}:
            raise ValueError("kinematic model must be CV or CA")
        if process_noise_std <= 0 or measurement_position_std <= 0:
            raise ValueError("filter noise values must be positive")
        if max_prediction_gap_seconds < 0:
            raise ValueError("maximum prediction gap must be non-negative")
        if not 0 < min_initialization_dt_seconds < max_initialization_dt_seconds:
            raise ValueError("velocity initialization interval is invalid")
        if max_initial_speed_mps <= 0 or innovation_gate_threshold <= 0:
            raise ValueError("speed and innovation limits must be positive")
        self.track_id = track_id
        self.model = model
        self.process_noise_std = process_noise_std
        self.measurement_position_std = measurement_position_std
        self.max_prediction_gap_seconds = max_prediction_gap_seconds
        self.min_initialization_dt_seconds = min_initialization_dt_seconds
        self.max_initialization_dt_seconds = max_initialization_dt_seconds
        self.max_initial_speed_mps = max_initial_speed_mps
        self.innovation_gate_threshold = innovation_gate_threshold
        self._state: np.ndarray | None = None
        self._covariance: np.ndarray | None = None
        self._timestamp_ns: int | None = None
        self._last_measurement_ns: int | None = None
        self._initial_measurement_ns: int | None = None
        self._initial_measurement_xy: np.ndarray | None = None
        self._initial_measurement_covariance: np.ndarray | None = None
        self._velocity_initialized = False

    @property
    def state_dimension(self) -> int:
        return 4 if self.model == "CV" else 6

    def update(
        self,
        timestamp_ns: int,
        measurement_xy: tuple[float, float] | None,
        *,
        measurement_covariance: tuple[float, float, float, float] | None = None,
    ) -> VehicleState:
        if timestamp_ns < 0:
            raise ValueError("timestamp_ns must be non-negative")
        if self._timestamp_ns is not None and timestamp_ns <= self._timestamp_ns:
            raise ValueError("track timestamps must be strictly increasing")
        if measurement_xy is not None and not all(isfinite(value) for value in measurement_xy):
            raise ValueError("map measurement must be finite")
        measurement_noise = self._measurement_noise(measurement_covariance)

        if self._state is None:
            self._timestamp_ns = timestamp_ns
            if measurement_xy is None:
                return self._missing_state(timestamp_ns, "LOST", "MEASUREMENT_MISSING")
            return self._begin_initialization(timestamp_ns, measurement_xy, measurement_noise)

        if not self._velocity_initialized:
            self._timestamp_ns = timestamp_ns
            if measurement_xy is None:
                return self._initializing_without_measurement(timestamp_ns)
            return self._finish_initialization(timestamp_ns, measurement_xy, measurement_noise)

        dt = (timestamp_ns - self._timestamp_ns) / 1_000_000_000
        self._predict(dt)
        self._timestamp_ns = timestamp_ns

        if measurement_xy is not None:
            accepted, innovation = self._correct(measurement_xy, measurement_noise)
            if accepted:
                self._last_measurement_ns = timestamp_ns
                return self._output(
                    timestamp_ns,
                    "MEASURED",
                    0.0,
                    measurement_accepted=True,
                    innovation=innovation,
                )
            return self._predicted_or_lost(
                timestamp_ns,
                measurement_accepted=False,
                innovation=innovation,
                reason="INNOVATION_REJECTED",
            )
        return self._predicted_or_lost(
            timestamp_ns,
            measurement_accepted=False,
            innovation=None,
            reason="MEASUREMENT_MISSING",
        )

    def _measurement_noise(
        self,
        covariance: tuple[float, float, float, float] | None,
    ) -> np.ndarray:
        if covariance is None:
            return np.eye(2) * self.measurement_position_std**2
        matrix = np.asarray(covariance, dtype=np.float64).reshape(2, 2)
        if not np.all(np.isfinite(matrix)) or not np.allclose(matrix, matrix.T, atol=1e-9):
            raise ValueError("measurement covariance must be finite and symmetric")
        if np.min(np.linalg.eigvalsh(matrix)) <= 0:
            raise ValueError("measurement covariance must be positive definite")
        return matrix

    def _begin_initialization(
        self,
        timestamp_ns: int,
        measurement_xy: tuple[float, float],
        measurement_noise: np.ndarray,
        *,
        reason: str | None = None,
    ) -> VehicleState:
        state = np.zeros(self.state_dimension, dtype=np.float64)
        state[:2] = measurement_xy
        self._state = state
        covariance = np.eye(self.state_dimension) * 25.0
        covariance[:2, :2] = measurement_noise
        self._covariance = covariance
        self._last_measurement_ns = timestamp_ns
        self._initial_measurement_ns = timestamp_ns
        self._initial_measurement_xy = np.asarray(measurement_xy, dtype=np.float64)
        self._initial_measurement_covariance = measurement_noise
        return self._output(
            timestamp_ns,
            "INITIALIZING",
            0.0,
            measurement_accepted=True,
            innovation=None,
            reason=reason or "VELOCITY_NOT_INITIALIZED",
        )

    def _finish_initialization(
        self,
        timestamp_ns: int,
        measurement_xy: tuple[float, float],
        measurement_noise: np.ndarray,
    ) -> VehicleState:
        dt = (timestamp_ns - self._initial_measurement_ns) / 1_000_000_000
        if dt < self.min_initialization_dt_seconds:
            return self._output(
                timestamp_ns,
                "INITIALIZING",
                0.0,
                measurement_accepted=False,
                innovation=None,
                reason="INITIALIZATION_INTERVAL_TOO_SHORT",
            )
        if dt > self.max_initialization_dt_seconds:
            return self._begin_initialization(
                timestamp_ns,
                measurement_xy,
                measurement_noise,
                reason="INITIALIZATION_GAP_RESET",
            )
        measurement = np.asarray(measurement_xy, dtype=np.float64)
        velocity = (measurement - self._initial_measurement_xy) / dt
        if hypot(float(velocity[0]), float(velocity[1])) > self.max_initial_speed_mps:
            return self._begin_initialization(
                timestamp_ns,
                measurement_xy,
                measurement_noise,
                reason="INITIAL_SPEED_OUT_OF_RANGE_RESET",
            )

        self._state[:2] = measurement
        self._state[2:4] = velocity
        if self.model == "CA":
            self._state[4:6] = 0.0
        velocity_covariance = (self._initial_measurement_covariance + measurement_noise) / dt**2
        covariance = np.eye(self.state_dimension) * self.process_noise_std**2
        covariance[:2, :2] = measurement_noise
        covariance[2:4, 2:4] = velocity_covariance
        self._covariance = covariance
        self._timestamp_ns = timestamp_ns
        self._last_measurement_ns = timestamp_ns
        self._velocity_initialized = True
        return self._output(
            timestamp_ns,
            "MEASURED",
            0.0,
            measurement_accepted=True,
            innovation=None,
            reason="VELOCITY_INITIALIZED",
        )

    def _initializing_without_measurement(self, timestamp_ns: int) -> VehicleState:
        age_seconds = (timestamp_ns - self._last_measurement_ns) / 1_000_000_000
        if age_seconds <= self.max_prediction_gap_seconds:
            return self._output(
                timestamp_ns,
                "INITIALIZING",
                age_seconds * 1000,
                measurement_accepted=False,
                innovation=None,
                reason="MEASUREMENT_MISSING",
            )
        return self._missing_state(
            timestamp_ns,
            "LOST",
            "INITIALIZATION_TIMED_OUT",
            age_seconds * 1000,
        )

    def _predict(self, dt: float) -> None:
        if self.model == "CV":
            transition = np.array(
                [
                    [1.0, 0.0, dt, 0.0],
                    [0.0, 1.0, 0.0, dt],
                    [0.0, 0.0, 1.0, 0.0],
                    [0.0, 0.0, 0.0, 1.0],
                ]
            )
            dt2, dt3, dt4 = dt**2, dt**3, dt**4
            process_noise = self.process_noise_std**2 * np.array(
                [
                    [dt4 / 4, 0, dt3 / 2, 0],
                    [0, dt4 / 4, 0, dt3 / 2],
                    [dt3 / 2, 0, dt2, 0],
                    [0, dt3 / 2, 0, dt2],
                ]
            )
        else:
            dt2 = dt**2
            transition = np.array(
                [
                    [1.0, 0.0, dt, 0.0, dt2 / 2, 0.0],
                    [0.0, 1.0, 0.0, dt, 0.0, dt2 / 2],
                    [0.0, 0.0, 1.0, 0.0, dt, 0.0],
                    [0.0, 0.0, 0.0, 1.0, 0.0, dt],
                    [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                    [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
                ]
            )
            one_axis = np.array(
                [
                    [dt**6 / 36, dt**5 / 12, dt**4 / 6],
                    [dt**5 / 12, dt**4 / 4, dt**3 / 2],
                    [dt**4 / 6, dt**3 / 2, dt**2],
                ]
            ) * self.process_noise_std**2
            process_noise = np.zeros((6, 6), dtype=np.float64)
            process_noise[np.ix_([0, 2, 4], [0, 2, 4])] = one_axis
            process_noise[np.ix_([1, 3, 5], [1, 3, 5])] = one_axis
        self._state = transition @ self._state
        self._covariance = transition @ self._covariance @ transition.T + process_noise

    def _correct(
        self,
        measurement_xy: tuple[float, float],
        measurement_noise: np.ndarray,
    ) -> tuple[bool, float]:
        observation = np.zeros((2, self.state_dimension), dtype=np.float64)
        observation[0, 0] = 1.0
        observation[1, 1] = 1.0
        innovation = np.asarray(measurement_xy) - observation @ self._state
        innovation_covariance = observation @ self._covariance @ observation.T + measurement_noise
        innovation_inverse = np.linalg.inv(innovation_covariance)
        mahalanobis_sq = float(innovation.T @ innovation_inverse @ innovation)
        if mahalanobis_sq > self.innovation_gate_threshold:
            return False, mahalanobis_sq
        gain = self._covariance @ observation.T @ innovation_inverse
        self._state = self._state + gain @ innovation
        identity = np.eye(self.state_dimension)
        residual = identity - gain @ observation
        self._covariance = residual @ self._covariance @ residual.T + gain @ measurement_noise @ gain.T
        return True, mahalanobis_sq

    def _predicted_or_lost(
        self,
        timestamp_ns: int,
        *,
        measurement_accepted: bool,
        innovation: float | None,
        reason: str,
    ) -> VehicleState:
        age_seconds = (timestamp_ns - self._last_measurement_ns) / 1_000_000_000
        if age_seconds <= self.max_prediction_gap_seconds:
            return self._output(
                timestamp_ns,
                "PREDICTED",
                age_seconds * 1000,
                measurement_accepted=measurement_accepted,
                innovation=innovation,
                reason=reason,
            )
        return self._missing_state(
            timestamp_ns,
            "LOST",
            reason,
            age_seconds * 1000,
            measurement_accepted=measurement_accepted,
            innovation=innovation,
        )

    def _output(
        self,
        timestamp_ns: int,
        status: str,
        age_ms: float,
        *,
        measurement_accepted: bool,
        innovation: float | None,
        reason: str | None = None,
    ) -> VehicleState:
        diagonal = tuple(float(value) for value in np.diag(self._covariance))
        velocity_x = float(self._state[2]) if self._velocity_initialized else None
        velocity_y = float(self._state[3]) if self._velocity_initialized else None
        acceleration_x = float(self._state[4]) if self.model == "CA" and self._velocity_initialized else None
        acceleration_y = float(self._state[5]) if self.model == "CA" and self._velocity_initialized else None
        return VehicleState(
            timestamp_ns=timestamp_ns,
            track_id=self.track_id,
            position_x=float(self._state[0]),
            position_y=float(self._state[1]),
            velocity_x=velocity_x,
            velocity_y=velocity_y,
            acceleration_x=acceleration_x,
            acceleration_y=acceleration_y,
            velocity_valid=self._velocity_initialized,
            tracking_status=status,
            measurement_age_ms=age_ms,
            measurement_accepted=measurement_accepted,
            innovation_mahalanobis_sq=innovation,
            filter_reason=reason,
            covariance=diagonal,
        )

    def _missing_state(
        self,
        timestamp_ns: int,
        status: str,
        reason: str,
        age_ms: float = 0.0,
        *,
        measurement_accepted: bool = False,
        innovation: float | None = None,
    ) -> VehicleState:
        return VehicleState(
            timestamp_ns=timestamp_ns,
            track_id=self.track_id,
            position_x=None,
            position_y=None,
            velocity_x=None,
            velocity_y=None,
            acceleration_x=None,
            acceleration_y=None,
            velocity_valid=False,
            tracking_status=status,
            measurement_age_ms=age_ms,
            measurement_accepted=measurement_accepted,
            innovation_mahalanobis_sq=innovation,
            filter_reason=reason,
            covariance=None,
        )


class ConstantVelocityTrackFilter(_KinematicTrackFilter):
    """Per-track [x, y, vx, vy] Kalman filter in map coordinates."""

    def __init__(
        self,
        track_id: int,
        *,
        process_acceleration_std: float = 3.0,
        measurement_position_std: float = 0.8,
        max_prediction_gap_seconds: float = 0.2,
        min_initialization_dt_seconds: float = 0.05,
        max_initialization_dt_seconds: float = 1.0,
        max_initial_speed_mps: float = 60.0,
        innovation_gate_threshold: float = 9.21,
    ) -> None:
        self.process_acceleration_std = process_acceleration_std
        super().__init__(
            track_id,
            model="CV",
            process_noise_std=process_acceleration_std,
            measurement_position_std=measurement_position_std,
            max_prediction_gap_seconds=max_prediction_gap_seconds,
            min_initialization_dt_seconds=min_initialization_dt_seconds,
            max_initialization_dt_seconds=max_initialization_dt_seconds,
            max_initial_speed_mps=max_initial_speed_mps,
            innovation_gate_threshold=innovation_gate_threshold,
        )


class ConstantAccelerationTrackFilter(_KinematicTrackFilter):
    """Per-track [x, y, vx, vy, ax, ay] Kalman filter in map coordinates."""

    def __init__(
        self,
        track_id: int,
        *,
        process_jerk_std: float = 6.0,
        measurement_position_std: float = 0.8,
        max_prediction_gap_seconds: float = 0.2,
        min_initialization_dt_seconds: float = 0.05,
        max_initialization_dt_seconds: float = 1.0,
        max_initial_speed_mps: float = 60.0,
        innovation_gate_threshold: float = 9.21,
    ) -> None:
        self.process_jerk_std = process_jerk_std
        super().__init__(
            track_id,
            model="CA",
            process_noise_std=process_jerk_std,
            measurement_position_std=measurement_position_std,
            max_prediction_gap_seconds=max_prediction_gap_seconds,
            min_initialization_dt_seconds=min_initialization_dt_seconds,
            max_initialization_dt_seconds=max_initialization_dt_seconds,
            max_initial_speed_mps=max_initial_speed_mps,
            innovation_gate_threshold=innovation_gate_threshold,
        )
