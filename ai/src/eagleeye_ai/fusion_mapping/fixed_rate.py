"""A publication clock independent of irregular measurement arrival times."""

from copy import deepcopy
from itertools import groupby


VEHICLE_STATE_HZ = 5
VEHICLE_STATE_PERIOD_NS = 200_000_000


def publication_events(associations, start_ns, end_ns):
    """Merge ordered measurements and 5 Hz ticks; equal-time measurements go first.

    Empty ticks are retained. No observation is reused or moved to a tick time.
    Bounds must come from the sensor stream, never from evaluation ground truth.
    """
    if start_ns < 0 or end_ns < start_ns:
        raise ValueError("invalid publication interval")
    groups = iter(groupby(associations, key=lambda row: int(row["timestamp_ns"])))
    current = next(groups, None)
    for tick in range(start_ns, end_ns + 1, VEHICLE_STATE_PERIOD_NS):
        while current is not None and current[0] <= tick:
            timestamp, group = current
            yield "measurement", timestamp, list(group)
            current = next(groups, None)
        yield "publish", tick, None


def snapshot_at(track_filter, last_state, timestamp_ns):
    """Predict without advancing the measurement filter or assimilating data twice."""
    if timestamp_ns < last_state.timestamp_ns:
        raise ValueError("cannot publish a future measurement in the past")
    if timestamp_ns == last_state.timestamp_ns:
        return last_state
    return deepcopy(track_filter).update(timestamp_ns, None)
