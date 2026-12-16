"""Associate rule scores with camera boxes using the Sangam camera calibration.

The association is provisional: a projected sensor point inside one box is not
proof that the two trackers follow the same physical vehicle.
"""

import json
import math


def direct_camera_states(raw, risks):
    """None means legacy source; fused IDs never fall back to spatial guesses."""
    frame = json.loads(raw)
    if frame.get('identity_source') != 'camera_lidar_fusion':
        return None
    by_id = {r.get('track_id'): r for r in risks if isinstance(r, dict)}
    result = {}
    targets = frame.get('targets', [])
    ids = [t.get('sensor_track_id') for t in targets if isinstance(t, dict)]
    for target in targets:
        number = target.get('sensor_track_id')
        if type(number) is not int or number <= 0 or ids.count(number) != 1:
            continue
        state = by_id.get(number)
        if state is None:
            continue
        speed, score = state.get('speed_kph'), state.get('risk_score')
        valid = lambda v: type(v) in (int, float) and math.isfinite(v) and v >= 0
        result[target['track_id']] = {
            'speed_kph': speed if valid(speed) else None,
            'risk_score': score if state.get('ready') is True and valid(score) and score <= 100 else None,
            'score_source': state.get('score_source', 'NONE'),
            'score_status': state.get('score_status', 'AI_NOT_RECEIVED'),
        }
    return result


def parse_camera_frame(raw):
    frame = json.loads(raw)
    if not isinstance(frame, dict) or not isinstance(frame.get('targets'), list):
        raise ValueError('camera targets must contain a targets list')
    width, height = frame.get('image_width'), frame.get('image_height')
    if not isinstance(width, int) or not isinstance(height, int) or width <= 0 or height <= 0:
        return []
    result = []
    for item in frame['targets'][:100]:
        if not isinstance(item, dict) or not isinstance(item.get('track_id'), str):
            continue
        box = item.get('bbox')
        if not isinstance(box, list) or len(box) != 4 or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in box):
            continue
        x1, y1, x2, y2 = box
        if not (0 <= x1 < x2 <= width and 0 <= y1 < y2 <= height):
            continue
        result.append((item['track_id'], tuple(box), width, height))
    return result


def parse_risk_scores(raw):
    message = json.loads(raw)
    if not isinstance(message, dict) or not isinstance(message.get('tracks'), list):
        raise ValueError('risk scores must contain a tracks list')
    return message['tracks'][:100]


def associate_camera_states(camera, risks, pose):
    """Return one sensor state per box; reject both kinds of ambiguous match."""
    if pose is None:
        return {}
    heading = pose.yaw
    forward_x, forward_y = math.cos(heading), math.sin(heading)
    matched = {}
    for item in risks:
        if not isinstance(item, dict):
            continue
        try:
            x, y, score = float(item['x']), float(item['y']), float(item['risk_score'])
        except (KeyError, TypeError, ValueError):
            continue
        if not all(math.isfinite(v) for v in (x, y, score)) or not 0 <= score <= 100:
            continue
        dx, dy = x - pose.x, y - pose.y
        depth = forward_x * dx + forward_y * dy - 1.76
        if not 1.0 < depth < 80.0:
            continue
        left = -forward_y * dx + forward_x * dy
        u = 320.0 * (-left / depth) + 320.0
        v = 320.0 * (1.08 / depth) + 240.0
        containing = [track_id for track_id, (x1, y1, x2, y2), width, height in camera
                      if x1 <= u * width / 640.0 <= x2 and y1 <= v * height / 480.0 <= y2]
        if len(containing) == 1:
            label = containing[0]
            matched.setdefault(label, []).append(item)
    result = {}
    for label, candidates in matched.items():
        if len(candidates) != 1:
            continue
        item = candidates[0]
        speed = item.get('speed_kph')
        speed = (float(speed) if isinstance(speed, (int, float))
                 and not isinstance(speed, bool) and math.isfinite(speed) and speed >= 0 else None)
        result[label] = {'speed_kph': speed,
                         'risk_score': float(item['risk_score']) if item.get('ready') is True else None}
        if 'score_source' in item:
            result[label]['score_source'] = item['score_source']
            result[label]['score_status'] = item.get('score_status', 'AI_NOT_RECEIVED')
    return result


def associate_camera_risks(camera, risks, pose):
    return {label: state['risk_score'] for label, state in
            associate_camera_states(camera, risks, pose).items()
            if state['risk_score'] is not None}
