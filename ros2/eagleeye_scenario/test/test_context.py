# -*- coding: utf-8 -*-
"""run 의 `context/` 스냅샷 — AI 어댑터가 여는 형식 그대로여야 한다."""
from __future__ import annotations

import io
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from eagleeye_scenario.runtime import context as ctxmod                # noqa: E402
from eagleeye_scenario.sim import world as W                           # noqa: E402


def find_sensor_offset(sensor_data, list_name, sensor_id):
    """AI 의 `lidar_sample_data_adapter.find_sensor_offset` 과 같은 코드.

    베껴 온 이유는 그쪽이 **우리 `context/sensors.json` 을 읽는 실제 코드**라서다.
    형식이 어긋나면 여기서 먼저 깨진다.
    """
    for sensor in sensor_data[list_name]:
        current_id = sensor.get('m_SensorUniqueID', sensor.get('UniqueID'))
        if int(current_id) == sensor_id:
            position = sensor.get('pos', sensor.get('location'))
            return float(position['x']), float(position['y'])
    raise ValueError('센서 설정을 찾을 수 없습니다: ' + list_name)


class Snapshot(unittest.TestCase):

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.run = self.tmp.name
        for sub in ('context', os.path.join('context', 'mgeo')):
            os.makedirs(os.path.join(self.run, sub), exist_ok=True)

    def tearDown(self):
        self.tmp.cleanup()

    def mgeo(self):
        """MGeo 세 파일이 있는 임시 디렉터리."""
        path = os.path.join(self.tmp.name, 'mgeo_src')
        os.makedirs(path, exist_ok=True)
        payload = {
            'link_set.json': [{'idx': 'A219AR140196',
                               'points': [[0, 0, 0], [10, 0, 0]]}],
            'node_set.json': [{'idx': 'N1', 'point': [0, 0, 0]}],
            'global_info.json': {'local_origin_in_global': [302459.9, 4123456.7, 0.0],
                                 'global_coordinate_system': 'UTM52N'},
        }
        for name, value in payload.items():
            with io.open(os.path.join(path, name), 'w', encoding='utf-8') as f:
                json.dump(value, f)
        return path

    def test_지도_세_파일을_남긴다(self):
        result = ctxmod.write_all(self.run, self.mgeo(), W.default_sensor_file())
        for name in ctxmod.MGEO_FILES:
            path = os.path.join(self.run, 'context', 'mgeo', name)
            self.assertTrue(os.path.isfile(path), '%s 가 없다' % name)
        self.assertEqual(result['missing'], [])

    def test_global_info_에_지도_원점이_있다(self):
        # 이게 없으면 GPS 의 WGS84 -> UTM 결과를 지도 좌표로 못 옮긴다
        ctxmod.write_all(self.run, self.mgeo(), W.default_sensor_file())
        with io.open(os.path.join(self.run, 'context', 'mgeo',
                                  'global_info.json'), encoding='utf-8') as f:
            info = json.load(f)
        self.assertIn('local_origin_in_global', info)
        self.assertEqual(len(info['local_origin_in_global'][:2]), 2)

    def test_sensors_는_MORAI_원본_그대로다(self):
        ctxmod.write_all(self.run, self.mgeo(), W.default_sensor_file())
        path = os.path.join(self.run, 'context', 'sensors.json')
        with io.open(path, encoding='utf-8') as f:
            data = json.load(f)
        # AI 어댑터가 쓰는 그 코드로 읽힌다
        lidar = find_sensor_offset(data, 'Lidar3DList', 1)
        gps = find_sensor_offset(data, 'GPSList', 2)
        self.assertEqual(len(lidar), 2)
        self.assertEqual(len(gps), 2)
        self.assertIsInstance(lidar[0], float)

    def test_camera_info_에_K_와_장착_위치가_있다(self):
        ctxmod.write_all(self.run, self.mgeo(), W.default_sensor_file())
        with io.open(os.path.join(self.run, 'context', 'camera_info.json'),
                     encoding='utf-8') as f:
            info = json.load(f)
        self.assertEqual(len(info['K']), 3)
        self.assertEqual(info['unique_id'], 4)
        self.assertGreater(info['width'], 0)
        self.assertIn('location', info['extrinsic_from_vehicle'])

    def test_지도가_없어도_센서는_남긴다(self):
        # 하나가 실패했다고 나머지를 버리면 run 이 더 못 쓰게 된다
        result = ctxmod.write_all(self.run, None, W.default_sensor_file())
        self.assertTrue(os.path.isfile(
            os.path.join(self.run, 'context', 'sensors.json')))
        self.assertIn('mgeo/link_set.json', result['missing'])
        self.assertNotIn('sensors.json', result['missing'])

    def test_센서_구성이_없어도_지도는_남긴다(self):
        result = ctxmod.write_all(self.run, self.mgeo(), None)
        self.assertTrue(os.path.isfile(
            os.path.join(self.run, 'context', 'mgeo', 'link_set.json')))
        self.assertIn('sensors.json', result['missing'])
        self.assertIn('camera_info.json', result['missing'])


if __name__ == '__main__':
    unittest.main()
