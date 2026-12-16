"""Stable vehicle movement heading derived from filtered map velocity."""

from __future__ import annotations

from dataclasses import dataclass
import json
from math import atan2, hypot, isfinite, pi
from pathlib import Path


def _wrap_angle(value: float) -> float:
    return (value + pi) % (2 * pi) - pi


@dataclass(frozen=True, slots=True)
class MotionHeadingPolicy:
    activation_speed_mps: float = 0.8
    deactivation_speed_mps: float = 0.5
    maximum_turn_rate_radps: float = 1.2
    turn_rate_margin_rad: float = 0.15
    maximum_gap_seconds: float = 0.6
    activation_confirmations: int = 3
    maximum_heading_hold_seconds: float = 0.6
    recovery_confirmations: int = 3

    def __post_init__(self) -> None:
        values = (
            self.activation_speed_mps,
            self.deactivation_speed_mps,
            self.maximum_turn_rate_radps,
            self.turn_rate_margin_rad,
            self.maximum_gap_seconds,
            self.maximum_heading_hold_seconds,
        )
        if not all(isfinite(value) and value >= 0 for value in values):
            raise ValueError("motion-heading settings must be finite and non-negative")
        if self.deactivation_speed_mps > self.activation_speed_mps:
            raise ValueError("deactivation speed must not exceed activation speed")
        if (
            self.maximum_turn_rate_radps == 0
            or self.maximum_gap_seconds == 0
            or self.maximum_heading_hold_seconds == 0
        ):
            raise ValueError("turn rate, maximum gap and heading hold must be positive")
        if self.activation_confirmations <= 0 or self.recovery_confirmations <= 0:
            raise ValueError("activation and recovery confirmations must be positive")


@dataclass(frozen=True, slots=True)
class MotionHeadingConfig:
    version: str
    policy: MotionHeadingPolicy


def load_motion_heading_config(path: str | Path) -> MotionHeadingConfig:
    document = json.loads(Path(path).read_text(encoding="utf-8"))
    version = str(document["motion_heading_config_version"])
    if not version:
        raise ValueError("motion-heading config version must not be empty")
    return MotionHeadingConfig(version, MotionHeadingPolicy(**document["policy"]))


@dataclass(frozen=True, slots=True)
class MotionHeading:
    heading_rad: float | None
    valid: bool
    source: str
    reason: str | None


class MotionHeadingEstimator:
    """Apply low-speed hysteresis and reject implausible velocity reversals."""

    def __init__(self, policy: MotionHeadingPolicy | None = None) -> None:
        self.policy = policy or MotionHeadingPolicy()
        self._active = False
        self._last_timestamp_ns: int | None = None
        self._last_heading_rad: float | None = None
        self._last_accepted_timestamp_ns: int | None = None
        self._recovery_candidate_rad: float | None = None
        self._recovery_count = 0
        self._activation_count = 0

    def reset(self) -> None:
        self._active = False
        self._last_timestamp_ns = None
        self._last_heading_rad = None
        self._last_accepted_timestamp_ns = None
        self._recovery_candidate_rad = None
        self._recovery_count = 0
        self._activation_count = 0

    def _clear_heading(self) -> None:
        self._last_heading_rad = None
        self._last_accepted_timestamp_ns = None
        self._recovery_candidate_rad = None
        self._recovery_count = 0

    def update(
        self,
        timestamp_ns: int,
        velocity_x: float | None,
        velocity_y: float | None,
    ) -> MotionHeading:
        if timestamp_ns < 0:
            raise ValueError("timestamp must be non-negative")
        if self._last_timestamp_ns is not None and timestamp_ns <= self._last_timestamp_ns:
            raise ValueError("motion-heading timestamps must be strictly increasing")
        if (velocity_x is None) != (velocity_y is None):
            raise ValueError("velocity components must both be present or absent")
        if velocity_x is None:
            self._last_timestamp_ns = timestamp_ns
            self._active = False
            self._activation_count = 0
            self._clear_heading()
            return MotionHeading(None, False, "UNAVAILABLE", "VELOCITY_UNAVAILABLE")
        if not isfinite(velocity_x) or not isfinite(velocity_y):
            raise ValueError("velocity components must be finite")

        if self._last_timestamp_ns is not None:
            gap_seconds = (timestamp_ns - self._last_timestamp_ns) / 1_000_000_000
            if gap_seconds > self.policy.maximum_gap_seconds:
                self.reset()
        else:
            gap_seconds = None
        self._last_timestamp_ns = timestamp_ns

        speed_mps = hypot(velocity_x, velocity_y)
        if self._active:
            self._active = speed_mps >= self.policy.deactivation_speed_mps
            if not self._active:
                self._activation_count = 0
                self._clear_heading()
        else:
            self._activation_count = (
                self._activation_count + 1
                if speed_mps >= self.policy.activation_speed_mps
                else 0
            )
            self._active = self._activation_count >= self.policy.activation_confirmations
        if not self._active:
            reason = "HEADING_ACTIVATION_PENDING" if self._activation_count else "LOW_SPEED"
            return MotionHeading(None, False, "UNAVAILABLE", reason)

        candidate = atan2(velocity_y, velocity_x)
        if self._last_heading_rad is not None and gap_seconds is not None:
            difference = abs(_wrap_angle(candidate - self._last_heading_rad))
            allowed = (
                self.policy.maximum_turn_rate_radps * gap_seconds
                + self.policy.turn_rate_margin_rad
            )
            if difference > allowed:
                accepted_age_seconds = (
                    (timestamp_ns - self._last_accepted_timestamp_ns) / 1_000_000_000
                    if self._last_accepted_timestamp_ns is not None else float("inf")
                )
                if accepted_age_seconds > self.policy.maximum_heading_hold_seconds:
                    if (
                        self._recovery_candidate_rad is None
                        or abs(_wrap_angle(candidate - self._recovery_candidate_rad)) > allowed
                    ):
                        self._recovery_count = 1
                    else:
                        self._recovery_count += 1
                    self._recovery_candidate_rad = candidate
                    if self._recovery_count < self.policy.recovery_confirmations:
                        return MotionHeading(None, False, "UNAVAILABLE", "HEADING_RECOVERY_PENDING")
                    self._last_heading_rad = candidate
                    self._last_accepted_timestamp_ns = timestamp_ns
                    self._recovery_candidate_rad = None
                    self._recovery_count = 0
                    return MotionHeading(candidate, True, "VELOCITY_DIRECTION", None)
                return MotionHeading(
                    self._last_heading_rad,
                    True,
                    "HELD_VELOCITY_DIRECTION",
                    "TURN_RATE_OUTLIER_REJECTED",
                )

        self._last_heading_rad = candidate
        self._last_accepted_timestamp_ns = timestamp_ns
        self._recovery_candidate_rad = None
        self._recovery_count = 0
        return MotionHeading(candidate, True, "VELOCITY_DIRECTION", None)
