"""Hold received values while the same camera target remains visible."""
import json
import math


class LastTargetValues:
    def __init__(self):
        self.values = {}
        self.identities = {}

    def apply(self, entries, camera_raw, matched):
        visible = {e['track_id'] for e in entries}
        self.values = {k: v for k, v in self.values.items() if k in visible}
        self.identities = {k: v for k, v in self.identities.items() if k in visible}
        identities = {t['track_id']: t.get('sensor_track_id')
                      for t in json.loads(camera_raw).get('targets', [])}
        for entry in entries:
            key = entry['track_id']
            identity = identities.get(key)
            if identity is not None:
                if key in self.identities and self.identities[key] != identity:
                    self.values.pop(key, None)
                self.identities[key] = identity
            stored = self.values.setdefault(key, {})
            current = matched.get(key, {})
            held = []
            for field, label in [('speed_kph', '속도'), ('risk_score', '점수')]:
                value = current.get(field)
                if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value):
                    stored[field] = value
                    if field == 'risk_score':
                        stored['behavior'] = entry['behavior']
                        stored['risk_level'] = entry['risk_level']
                elif field in stored:
                    held.append(label)
                if field in stored:
                    entry[field] = stored[field]
            if 'risk_score' in stored:
                entry['behavior'] = stored['behavior']
                entry['risk_level'] = stored['risk_level']
            if held:
                entry['behavior'] += ' / 마지막 수신값: ' + ', '.join(held)
