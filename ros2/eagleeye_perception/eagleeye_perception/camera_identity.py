"""Keep camera identity independent of the current measurement quality."""


def camera_sensor_ids(states):
    """Use the latest fusion association for each camera ID still retained.

    The engine retires expired tracks. Position/velocity validity belongs to
    the measurement, not the identity. Equal-time conflicting IDs are ambiguous.
    """
    latest = {}
    for state in states:
        camera_id = state.camera_track_id
        timestamp = state.source_timestamp_ns
        if camera_id not in latest or timestamp > latest[camera_id][0]:
            latest[camera_id] = (timestamp, {state.fusion_track_id})
        elif timestamp == latest[camera_id][0]:
            latest[camera_id][1].add(state.fusion_track_id)
    return {camera_id: next(iter(ids)) for camera_id, (_, ids) in latest.items()
            if len(ids) == 1}
