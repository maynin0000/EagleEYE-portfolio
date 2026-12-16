"""Map-state based reassociation between camera and fusion track identifiers."""

from __future__ import annotations

from dataclasses import dataclass
import json
from math import acos, hypot, isfinite, pi
from pathlib import Path
from typing import Sequence

import numpy as np


@dataclass(frozen=True, slots=True)
class TrackReassociationPolicy:
    """Gates and scoring weights used to reconnect a changed camera ID."""

    max_missing_seconds: float
    retirement_seconds: float
    kinematic_reinitialization_seconds: float
    max_prediction_distance_m: float
    prediction_distance_growth_mps: float
    max_velocity_difference_mps: float
    max_heading_difference_rad: float
    max_appearance_distance: float
    ambiguity_margin: float
    position_weight: float
    velocity_weight: float
    heading_weight: float
    appearance_weight: float
    same_camera_bonus: float

    def __post_init__(self) -> None:
        positive = (
            self.max_missing_seconds,
            self.retirement_seconds,
            self.kinematic_reinitialization_seconds,
            self.max_prediction_distance_m,
            self.max_velocity_difference_mps,
            self.max_heading_difference_rad,
            self.max_appearance_distance,
        )
        weights = (
            self.position_weight,
            self.velocity_weight,
            self.heading_weight,
            self.appearance_weight,
        )
        if any(value <= 0 or not isfinite(value) for value in positive):
            raise ValueError("reassociation gates must be finite and positive")
        if self.prediction_distance_growth_mps < 0 or not isfinite(
            self.prediction_distance_growth_mps
        ):
            raise ValueError("prediction distance growth must be finite and non-negative")
        if self.retirement_seconds < self.max_missing_seconds:
            raise ValueError("retirement must not precede the reassociation timeout")
        if self.kinematic_reinitialization_seconds > self.max_missing_seconds:
            raise ValueError("kinematic reinitialization must not exceed identity memory")
        if not 0 <= self.ambiguity_margin < 1:
            raise ValueError("ambiguity margin must be in [0, 1)")
        if any(value < 0 or not isfinite(value) for value in weights):
            raise ValueError("reassociation weights must be finite and non-negative")
        if sum(weights) <= 0:
            raise ValueError("at least one reassociation weight must be positive")
        if self.same_camera_bonus < 0 or not isfinite(self.same_camera_bonus):
            raise ValueError("same-camera bonus must be finite and non-negative")


@dataclass(frozen=True, slots=True)
class TrackReassociationConfig:
    version: str
    policy: TrackReassociationPolicy


@dataclass(frozen=True, slots=True)
class TrackObservation:
    """One camera observation expressed in the common map frame."""

    camera_track_id: int
    position_x: float
    position_y: float
    velocity_x: float | None = None
    velocity_y: float | None = None
    lane_id: str | None = None
    heading_rad: float | None = None
    appearance: tuple[float, ...] | None = None

    def __post_init__(self) -> None:
        if self.camera_track_id < 0:
            raise ValueError("camera track ID must be non-negative")
        values = [self.position_x, self.position_y]
        if (self.velocity_x is None) != (self.velocity_y is None):
            raise ValueError("velocity components must both be present or absent")
        if self.velocity_x is not None:
            values.extend((self.velocity_x, self.velocity_y))
        if self.heading_rad is not None:
            values.append(self.heading_rad)
        if not all(isfinite(value) for value in values):
            raise ValueError("track observation values must be finite")
        if self.appearance is not None:
            if not self.appearance or not all(isfinite(value) for value in self.appearance):
                raise ValueError("appearance embedding must be non-empty and finite")


@dataclass(frozen=True, slots=True)
class ReassociationDecision:
    timestamp_ns: int
    camera_track_id: int
    fusion_track_id: int
    previous_camera_track_id: int | None
    reassociated: bool
    is_new_track: bool
    score: float | None
    predicted_distance_m: float | None
    prediction_gate_m: float | None
    memory_age_ms: float | None
    appearance_distance: float | None
    reason: str
    measurement_rejected: bool = False


@dataclass(slots=True)
class _FusionTrack:
    fusion_track_id: int
    camera_track_id: int
    timestamp_ns: int
    position_x: float
    position_y: float
    velocity_x: float | None
    velocity_y: float | None
    lane_id: str | None
    heading_rad: float | None
    appearance: tuple[float, ...] | None


@dataclass(frozen=True, slots=True)
class _Candidate:
    fusion_track_id: int
    score: float
    predicted_distance_m: float
    prediction_gate_m: float
    memory_age_ms: float
    appearance_distance: float | None
    last_position_fallback: bool = False


def load_track_reassociation_config(path: str | Path) -> TrackReassociationConfig:
    document = json.loads(Path(path).read_text(encoding="utf-8"))
    return TrackReassociationConfig(
        version=str(document["reassociation_config_version"]),
        policy=TrackReassociationPolicy(**document["policy"]),
    )


def requires_kinematic_reinitialization(
    decision: ReassociationDecision,
    max_prediction_gap_seconds: float,
) -> bool:
    """Keep identity but reset motion state after its safe prediction horizon."""

    if max_prediction_gap_seconds < 0 or not isfinite(max_prediction_gap_seconds):
        raise ValueError("maximum prediction gap must be finite and non-negative")
    return (
        decision.memory_age_ms is not None
        and decision.memory_age_ms > max_prediction_gap_seconds * 1_000
    )


class MapStateTrackReassociator:
    """Assign stable fusion IDs to a timestamped batch of camera observations."""

    def __init__(self, policy: TrackReassociationPolicy, *, first_fusion_track_id: int = 1) -> None:
        if first_fusion_track_id < 0:
            raise ValueError("first fusion track ID must be non-negative")
        self.policy = policy
        self._next_fusion_track_id = first_fusion_track_id
        self._tracks: dict[int, _FusionTrack] = {}
        self._camera_bindings: dict[int, int] = {}
        self._pending_timestamps: dict[int, int] = {}
        self._last_timestamp_ns: int | None = None

    @property
    def active_track_ids(self) -> tuple[int, ...]:
        return tuple(sorted(self._tracks))

    def fusion_id_for_camera(self, camera_track_id: int) -> int | None:
        return self._camera_bindings.get(camera_track_id)

    def ensure_camera_track(self, timestamp_ns: int, camera_track_id: int) -> int:
        """Reserve a fusion ID when a camera track has no usable map position yet."""

        if timestamp_ns < 0 or camera_track_id < 0:
            raise ValueError("timestamp and camera track ID must be non-negative")
        existing = self._camera_bindings.get(camera_track_id)
        if existing is not None:
            if existing in self._pending_timestamps:
                self._pending_timestamps[existing] = timestamp_ns
            return existing
        fusion_track_id = self._allocate_track_id()
        self._camera_bindings[camera_track_id] = fusion_track_id
        self._pending_timestamps[fusion_track_id] = timestamp_ns
        return fusion_track_id

    def assign(
        self,
        timestamp_ns: int,
        observations: Sequence[TrackObservation],
    ) -> tuple[ReassociationDecision, ...]:
        if timestamp_ns < 0:
            raise ValueError("timestamp_ns must be non-negative")
        if self._last_timestamp_ns is not None and timestamp_ns <= self._last_timestamp_ns:
            raise ValueError("reassociation batch timestamps must be strictly increasing")
        camera_ids = [observation.camera_track_id for observation in observations]
        if len(camera_ids) != len(set(camera_ids)):
            raise ValueError("camera track IDs must be unique within a batch")

        self._retire_stale_tracks(timestamp_ns)
        candidates: list[list[_Candidate]] = []
        ambiguity: list[bool] = []
        direct_fallbacks: list[_Candidate | None] = []
        for observation in observations:
            direct_fusion_id = self._camera_bindings.get(observation.camera_track_id)
            if direct_fusion_id in self._pending_timestamps:
                raw_choices = [_Candidate(direct_fusion_id, 0.0, 0.0, 0.0, 0.0, None)]
            else:
                raw_choices = self._candidates(timestamp_ns, observation)
            direct_fallback = None
            if not raw_choices and direct_fusion_id is not None:
                direct_fallback = self._direct_camera_fallback(
                    timestamp_ns, observation, direct_fusion_id
                )
                if direct_fallback is not None and (
                    direct_fallback.predicted_distance_m <= direct_fallback.prediction_gate_m
                ):
                    raw_choices = [direct_fallback]
            choices = sorted(
                raw_choices,
                key=lambda candidate: (candidate.score, candidate.fusion_track_id),
            )
            is_ambiguous = (
                len(choices) > 1
                and self._camera_bindings.get(observation.camera_track_id) is None
                and choices[1].score - choices[0].score < self.policy.ambiguity_margin
            )
            candidates.append([] if is_ambiguous else choices)
            ambiguity.append(is_ambiguous)
            direct_fallbacks.append(direct_fallback)

        assignments = self._best_one_to_one_assignment(candidates)
        assigned_ids = {
            candidate.fusion_track_id for candidate in assignments if candidate is not None
        }
        decisions = []
        for index, observation in enumerate(observations):
            candidate = assignments[index]
            fallback = direct_fallbacks[index]
            if (
                candidate is None
                and fallback is not None
                and fallback.fusion_track_id not in assigned_ids
                and not ambiguity[index]
                and fallback.memory_age_ms <= self.policy.kinematic_reinitialization_seconds * 1_000
                and any(
                    other_index != index and other is not None
                    and not other.last_position_fallback
                    for other_index, other in enumerate(assignments)
                )
            ):
                # A single implausible LiDAR center must not replace a camera track
                # whose appearance is still consistent with its previous identity.
                # Keep its last good map state for the next observation.
                fusion_track_id = fallback.fusion_track_id
                decision = ReassociationDecision(
                    timestamp_ns=timestamp_ns,
                    camera_track_id=observation.camera_track_id,
                    fusion_track_id=fusion_track_id,
                    previous_camera_track_id=observation.camera_track_id,
                    reassociated=False,
                    is_new_track=False,
                    score=None,
                    predicted_distance_m=fallback.predicted_distance_m,
                    prediction_gate_m=fallback.prediction_gate_m,
                    memory_age_ms=fallback.memory_age_ms,
                    appearance_distance=fallback.appearance_distance,
                    reason="DIRECT_CAMERA_OUTLIER_IGNORED",
                    measurement_rejected=True,
                )
            elif candidate is None:
                fusion_track_id = self._allocate_track_id()
                previous_camera_track_id = None
                reason = "AMBIGUOUS_CANDIDATES_NEW_TRACK" if ambiguity[index] else "NO_CANDIDATE_NEW_TRACK"
                decision = ReassociationDecision(
                    timestamp_ns=timestamp_ns,
                    camera_track_id=observation.camera_track_id,
                    fusion_track_id=fusion_track_id,
                    previous_camera_track_id=previous_camera_track_id,
                    reassociated=False,
                    is_new_track=True,
                    score=None,
                    predicted_distance_m=None,
                    prediction_gate_m=None,
                    memory_age_ms=None,
                    appearance_distance=None,
                    reason=reason,
                )
            else:
                fusion_track_id = candidate.fusion_track_id
                previous_track = self._tracks.get(fusion_track_id)
                previous_camera_track_id = (
                    previous_track.camera_track_id
                    if previous_track is not None
                    else observation.camera_track_id
                )
                reassociated = previous_camera_track_id != observation.camera_track_id
                if previous_track is None:
                    reason = "CAMERA_ID_LOCALIZED"
                elif reassociated:
                    reason = "MAP_STATE_REASSOCIATED"
                elif candidate.last_position_fallback:
                    reason = "CAMERA_ID_RECOVERED_BY_LAST_POSITION"
                else:
                    reason = "CAMERA_ID_CONTINUED"
                decision = ReassociationDecision(
                    timestamp_ns=timestamp_ns,
                    camera_track_id=observation.camera_track_id,
                    fusion_track_id=fusion_track_id,
                    previous_camera_track_id=previous_camera_track_id,
                    reassociated=reassociated,
                    is_new_track=False,
                    score=candidate.score,
                    predicted_distance_m=candidate.predicted_distance_m,
                    prediction_gate_m=candidate.prediction_gate_m,
                    memory_age_ms=candidate.memory_age_ms,
                    appearance_distance=candidate.appearance_distance,
                    reason=reason,
                )
            if not decision.measurement_rejected:
                self._update_track(timestamp_ns, observation, decision.fusion_track_id)
            decisions.append(decision)

        self._last_timestamp_ns = timestamp_ns
        return tuple(decisions)

    def _allocate_track_id(self) -> int:
        fusion_track_id = self._next_fusion_track_id
        self._next_fusion_track_id += 1
        return fusion_track_id

    def _retire_stale_tracks(self, timestamp_ns: int) -> None:
        stale = {
            fusion_id
            for fusion_id, track in self._tracks.items()
            if (timestamp_ns - track.timestamp_ns) / 1_000_000_000 > self.policy.retirement_seconds
        }
        for fusion_id in stale:
            del self._tracks[fusion_id]
        stale_pending = {
            fusion_id
            for fusion_id, pending_timestamp_ns in self._pending_timestamps.items()
            if (timestamp_ns - pending_timestamp_ns) / 1_000_000_000 > self.policy.retirement_seconds
        }
        for fusion_id in stale_pending:
            del self._pending_timestamps[fusion_id]
        stale |= stale_pending
        self._camera_bindings = {
            camera_id: fusion_id
            for camera_id, fusion_id in self._camera_bindings.items()
            if fusion_id not in stale
        }

    def _candidates(self, timestamp_ns: int, observation: TrackObservation) -> list[_Candidate]:
        result = []
        direct_fusion_id = self._camera_bindings.get(observation.camera_track_id)
        for fusion_id, track in self._tracks.items():
            elapsed = (timestamp_ns - track.timestamp_ns) / 1_000_000_000
            if elapsed < 0 or elapsed > self.policy.max_missing_seconds:
                continue
            predicted_x = track.position_x
            predicted_y = track.position_y
            if track.velocity_x is not None:
                predicted_x += track.velocity_x * elapsed
                predicted_y += track.velocity_y * elapsed
            distance = hypot(observation.position_x - predicted_x, observation.position_y - predicted_y)
            prediction_gate = (
                self.policy.max_prediction_distance_m
                + self.policy.prediction_distance_growth_mps * elapsed
            )
            if distance > prediction_gate:
                continue
            if observation.lane_id is not None and track.lane_id is not None:
                if observation.lane_id != track.lane_id:
                    continue

            velocity_difference = 0.0
            velocity_available = observation.velocity_x is not None and track.velocity_x is not None
            if velocity_available:
                velocity_difference = hypot(
                    observation.velocity_x - track.velocity_x,
                    observation.velocity_y - track.velocity_y,
                )
                if velocity_difference > self.policy.max_velocity_difference_mps:
                    continue

            heading_difference = 0.0
            heading_available = observation.heading_rad is not None and track.heading_rad is not None
            if heading_available:
                heading_difference = _angle_difference(observation.heading_rad, track.heading_rad)
                if heading_difference > self.policy.max_heading_difference_rad:
                    continue

            appearance_distance = 0.0
            appearance_available = observation.appearance is not None and track.appearance is not None
            if appearance_available:
                appearance_distance = _cosine_distance(observation.appearance, track.appearance)
                if appearance_distance > self.policy.max_appearance_distance:
                    continue

            weighted_terms = [(self.policy.position_weight, distance / prediction_gate)]
            if velocity_available:
                weighted_terms.append(
                    (self.policy.velocity_weight, velocity_difference / self.policy.max_velocity_difference_mps)
                )
            if heading_available:
                weighted_terms.append(
                    (self.policy.heading_weight, heading_difference / self.policy.max_heading_difference_rad)
                )
            if appearance_available:
                weighted_terms.append(
                    (self.policy.appearance_weight, appearance_distance / self.policy.max_appearance_distance)
                )
            used_weight = sum(weight for weight, _ in weighted_terms)
            score = sum(weight * value for weight, value in weighted_terms) / used_weight
            if fusion_id == direct_fusion_id:
                score = max(0.0, score - self.policy.same_camera_bonus)
            result.append(
                _Candidate(
                    fusion_id,
                    score,
                    distance,
                    prediction_gate,
                    elapsed * 1_000.0,
                    appearance_distance if appearance_available else None,
                )
            )
        return result

    def _direct_camera_fallback(
        self, timestamp_ns: int, observation: TrackObservation, fusion_id: int
    ) -> _Candidate | None:
        track = self._tracks.get(fusion_id)
        if track is None or track.camera_track_id != observation.camera_track_id:
            return None
        elapsed = (timestamp_ns - track.timestamp_ns) / 1_000_000_000
        if not 0 <= elapsed <= self.policy.max_missing_seconds:
            return None
        # Require independent appearance evidence before relaxing the motion gate.
        if observation.appearance is None or track.appearance is None:
            return None
        appearance_distance = _cosine_distance(observation.appearance, track.appearance)
        if appearance_distance > self.policy.max_appearance_distance:
            return None
        if observation.lane_id is not None and track.lane_id is not None:
            if observation.lane_id != track.lane_id:
                return None
        if observation.heading_rad is not None and track.heading_rad is not None:
            if _angle_difference(observation.heading_rad, track.heading_rad) > self.policy.max_heading_difference_rad:
                return None
        distance = hypot(
            observation.position_x - track.position_x,
            observation.position_y - track.position_y,
        )
        gate = (
            self.policy.max_prediction_distance_m
            + self.policy.prediction_distance_growth_mps * elapsed
        )
        position_score = distance / gate
        appearance_score = appearance_distance / self.policy.max_appearance_distance
        weight = self.policy.position_weight + self.policy.appearance_weight
        combined_score = (
            (self.policy.position_weight * position_score
             + self.policy.appearance_weight * appearance_score) / weight
            if weight > 0 else (position_score + appearance_score) / 2
        )
        score = max(0.0, combined_score - self.policy.same_camera_bonus)
        return _Candidate(
            fusion_id, score, distance, gate, elapsed * 1_000.0,
            appearance_distance, last_position_fallback=True,
        )

    @staticmethod
    def _best_one_to_one_assignment(
        candidates: Sequence[Sequence[_Candidate]],
    ) -> tuple[_Candidate | None, ...]:
        best_key: tuple[int, float] | None = None
        best_assignment: tuple[_Candidate | None, ...] | None = None

        def search(index: int, used: set[int], assignment: list[_Candidate | None], score: float) -> None:
            nonlocal best_key, best_assignment
            if index == len(candidates):
                match_count = sum(candidate is not None for candidate in assignment)
                key = (-match_count, score)
                if best_key is None or key < best_key:
                    best_key = key
                    best_assignment = tuple(assignment)
                return
            assignment.append(None)
            search(index + 1, used, assignment, score)
            assignment.pop()
            for candidate in candidates[index]:
                if candidate.fusion_track_id in used:
                    continue
                used.add(candidate.fusion_track_id)
                assignment.append(candidate)
                search(index + 1, used, assignment, score + candidate.score)
                assignment.pop()
                used.remove(candidate.fusion_track_id)

        search(0, set(), [], 0.0)
        return best_assignment or tuple(None for _ in candidates)

    def _update_track(
        self,
        timestamp_ns: int,
        observation: TrackObservation,
        fusion_track_id: int,
    ) -> None:
        previous = self._tracks.get(fusion_track_id)
        velocity_x = observation.velocity_x
        velocity_y = observation.velocity_y
        if velocity_x is None and previous is not None:
            elapsed = (timestamp_ns - previous.timestamp_ns) / 1_000_000_000
            if elapsed > 0:
                velocity_x = (observation.position_x - previous.position_x) / elapsed
                velocity_y = (observation.position_y - previous.position_y) / elapsed
        self._tracks[fusion_track_id] = _FusionTrack(
            fusion_track_id=fusion_track_id,
            camera_track_id=observation.camera_track_id,
            timestamp_ns=timestamp_ns,
            position_x=observation.position_x,
            position_y=observation.position_y,
            velocity_x=velocity_x,
            velocity_y=velocity_y,
            lane_id=observation.lane_id,
            heading_rad=observation.heading_rad,
            appearance=observation.appearance,
        )
        self._pending_timestamps.pop(fusion_track_id, None)
        self._camera_bindings = {
            camera_id: bound_fusion_id
            for camera_id, bound_fusion_id in self._camera_bindings.items()
            if bound_fusion_id != fusion_track_id
        }
        self._camera_bindings[observation.camera_track_id] = fusion_track_id


def _angle_difference(left: float, right: float) -> float:
    return abs((left - right + pi) % (2 * pi) - pi)


def _cosine_distance(left: tuple[float, ...], right: tuple[float, ...]) -> float:
    if len(left) != len(right):
        raise ValueError("appearance embeddings must have the same dimension")
    left_vector = np.asarray(left, dtype=np.float64)
    right_vector = np.asarray(right, dtype=np.float64)
    denominator = float(np.linalg.norm(left_vector) * np.linalg.norm(right_vector))
    if denominator <= 0:
        raise ValueError("appearance embeddings must have non-zero norm")
    similarity = float(np.dot(left_vector, right_vector) / denominator)
    return 1.0 - min(1.0, max(-1.0, similarity))
