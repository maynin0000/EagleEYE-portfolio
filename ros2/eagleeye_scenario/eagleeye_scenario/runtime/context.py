# -*- coding: utf-8 -*-
"""run 의 `context/` — 지도와 센서 구성 스냅샷.

기록만으로 run 을 다시 해석할 수 있어야 한다. 지도가 갱신되거나 센서 구성이
바뀐 뒤에 옛 run 을 열면, 스냅샷이 없는 한 **그때 무엇을 보고 달렸는지 알 수
없다.** AI 파트도 이 파일들을 run 과 함께 연다.

    context/sensors.json            MORAI 센서 구성 **원본 그대로**
    context/camera_info.json        K · D · FOV · 장착 위치
    context/mgeo/link_set.json      차선 중심선
    context/mgeo/node_set.json
    context/mgeo/global_info.json   local_origin_in_global — GPS 변환에 필수

**`sensors.json` 은 파싱하지 않고 그대로 복사한다.** AI 의
`lidar_sample_data_adapter.find_sensor_offset` 이 `Lidar3DList`·`GPSList` 와
`m_SensorUniqueID`·`pos` 를 직접 읽는다. 우리 내부 형식으로 바꿔 두면 못 읽는다.
"""
from __future__ import annotations

import io
import json
import os
import shutil

# MGeo 에서 run 으로 가져오는 파일. `global_info.json` 이 빠지면 GPS 의
# WGS84 -> UTM 결과를 지도 좌표로 옮길 수 없다 (adapter:124).
MGEO_FILES = ('link_set.json', 'node_set.json', 'global_info.json')

# `sensor_revise.json` 의 카메라 블록에서 뽑는 것들. 픽셀 <-> 미터 변환에 필요하다.
CAMERA_LIST = 'cameraList'
CAMERA_BLOCK = 'cc'


def write_all(run_dir, mgeo_dir, sensor_file, log=None):
    """`context/` 를 채운다. 돌려주는 것은 남긴 것과 못 남긴 것.

    **하나가 실패해도 나머지는 남긴다.** 지도를 못 찾았다고 센서 구성까지
    버리면 run 이 더 못 쓰게 된다.
    """
    log = log or (lambda _m: None)
    done, missing = [], []
    context = os.path.join(run_dir, 'context')

    for name in MGEO_FILES:
        src = os.path.join(mgeo_dir or '', name)
        if mgeo_dir and os.path.isfile(src):
            try:
                shutil.copyfile(src, os.path.join(context, 'mgeo', name))
                done.append('mgeo/' + name)
                continue
            except OSError as exc:
                log('지도 %s 를 남기지 못했다 — %s' % (name, exc))
        missing.append('mgeo/' + name)

    if sensor_file and os.path.isfile(sensor_file):
        try:
            # 원본 그대로. AI 어댑터가 MORAI 형식을 직접 읽는다.
            shutil.copyfile(sensor_file, os.path.join(context, 'sensors.json'))
            done.append('sensors.json')
        except OSError as exc:
            log('센서 구성을 남기지 못했다 — %s' % exc)
            missing.append('sensors.json')
        info = camera_info(sensor_file)
        if info and _write_json(os.path.join(context, 'camera_info.json'), info):
            done.append('camera_info.json')
        else:
            missing.append('camera_info.json')
    else:
        missing.extend(['sensors.json', 'camera_info.json'])

    if missing:
        # 조용히 빠지면 학습 단계에서야 드러난다. 그때는 다시 달려야 한다.
        log('context 에 남기지 못한 것 — %s' % ' · '.join(missing))
    return {'written': done, 'missing': missing}


def camera_info(sensor_file):
    """카메라 내부·외부 파라미터. 카메라가 없으면 None."""
    try:
        with io.open(sensor_file, encoding='utf-8') as f:
            raw = json.load(f)
    except (OSError, ValueError):
        return None

    for item in (raw.get(CAMERA_LIST) or []):
        conf = item.get(CAMERA_BLOCK) or {}
        pos = item.get('pos') or {}
        rot = item.get('rot') or {}
        focal = float(conf.get('focalLengthpixel') or 0.0)
        point = conf.get('principalPoint') or {}
        cx = float(point.get('x', 0.0))
        cy = float(point.get('y', 0.0))
        return {
            'unique_id': item.get('m_SensorUniqueID'),
            'width': int(conf.get('cameraResWidth') or 0),
            'height': int(conf.get('cameraResHeight') or 0),
            'fov_deg': float(conf.get('cameraFOV') or 0.0),
            'focal_length_px': focal,
            'focal_length_mm': float(conf.get('focalLengthmm') or 0.0),
            'sensor_size_mm': conf.get('sensorSize') or {},
            'principal_point': [cx, cy],
            'K': [[focal, 0.0, cx], [0.0, focal, cy], [0.0, 0.0, 1.0]],
            'D': list(conf.get('lensDistortion') or []),
            'jpeg_quality': conf.get('compressedRatio'),
            # 차량 기준 장착 위치. LiDAR 와 카메라를 겹쳐 보려면 이것이 있어야 한다.
            'extrinsic_from_vehicle': {
                'location': {'x': float(pos.get('x', 0.0)),
                             'y': float(pos.get('y', 0.0)),
                             'z': float(pos.get('z', 0.0))},
                'rotation_rpy_deg': [float(rot.get('roll', 0.0)),
                                     float(rot.get('pitch', 0.0)),
                                     float(rot.get('yaw', 0.0))],
            },
        }
    return None


def _write_json(path, payload):
    try:
        with io.open(path, 'w', encoding='utf-8') as f:
            json.dump(payload, f, ensure_ascii=False, indent=2)
        return True
    except OSError:
        return False
