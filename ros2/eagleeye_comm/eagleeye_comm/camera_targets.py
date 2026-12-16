"""Validate camera-local IDs before forwarding them to the monitoring API."""

import json
import re


_CAMERA_ID = re.compile(r'CAM-[0-9]+\Z')


def parse_camera_targets(raw):
    document = json.loads(raw)
    if not isinstance(document, dict) or not isinstance(document.get('targets'), list):
        raise ValueError('camera targets must contain a targets list')
    if len(document['targets']) > 100:
        raise ValueError('too many camera targets')
    result = []
    seen = set()
    for item in document['targets']:
        if not isinstance(item, dict) or not isinstance(item.get('track_id'), str):
            raise ValueError('invalid camera target')
        track_id = item['track_id']
        if not _CAMERA_ID.fullmatch(track_id):
            raise ValueError('invalid camera track ID')
        if track_id in seen:
            continue
        seen.add(track_id)
        result.append({
            'track_id': track_id,
            'risk_score': 0,
            'risk_level': 'LOW',
            'behavior': '카메라 추적',
        })
    return result
