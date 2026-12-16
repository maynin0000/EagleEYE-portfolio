# -*- coding: utf-8 -*-
"""맵 좌표 ↔ WGS84 위경도. ROS 없이 돈다(S15P21A205-102).

판단 노드가 관제 사건(SuspectEvent)의 대상 · 순찰차 위경도를 낼 때 쓴다. MGeo global_info.json 이 맵 원점을 준다.

  global_coordinate_system   +proj=utm +zone=52 +ellps=WGS84 (K-City 등 26.R1.0 가상 맵)
  local_origin_in_global     맵 (0, 0) 의 UTM (easting, northing) — K-City 302459.942 · 4122635.537

  맵 (x, y) ──▶ UTM (x + origin_e, y + origin_n) ──▶ 위경도      (인지 측위의 반대 방향 — perception/localization.py)

pyproj 를 쓰지 않고 식을 직접 둔다(인지 측위와 같은 이유 — 런타임 의존성을 늘리지 않는다). 북반구만.
"""

import json
import math
import os
import re

_A = 6378137.0                  # WGS84 장반경 (m)
_F = 1.0 / 298.257223563        # 편평률
_E2 = _F * (2.0 - _F)           # 제1이심률 제곱
_EP2 = _E2 / (1.0 - _E2)        # 제2이심률 제곱
_K0 = 0.9996                    # UTM 축척계수
_FALSE_EASTING = 500000.0


def zone_center_lon(zone):
    return -183.0 + 6.0 * zone


def wgs84_to_utm(lat_deg, lon_deg, zone=52):
    """위경도(도) → UTM (easting, northing) m. 북반구."""
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    lon0 = math.radians(zone_center_lon(zone))
    sin_lat, cos_lat, tan_lat = math.sin(lat), math.cos(lat), math.tan(lat)
    nu = _A / math.sqrt(1.0 - _E2 * sin_lat * sin_lat)
    t = tan_lat * tan_lat
    c = _EP2 * cos_lat * cos_lat
    a = cos_lat * (lon - lon0)
    m = _A * ((1 - _E2 / 4 - 3 * _E2 ** 2 / 64 - 5 * _E2 ** 3 / 256) * lat
              - (3 * _E2 / 8 + 3 * _E2 ** 2 / 32 + 45 * _E2 ** 3 / 1024) * math.sin(2 * lat)
              + (15 * _E2 ** 2 / 256 + 45 * _E2 ** 3 / 1024) * math.sin(4 * lat)
              - (35 * _E2 ** 3 / 3072) * math.sin(6 * lat))
    easting = _FALSE_EASTING + _K0 * nu * (
        a + (1 - t + c) * a ** 3 / 6 + (5 - 18 * t + t * t + 72 * c - 58 * _EP2) * a ** 5 / 120)
    northing = _K0 * (m + nu * tan_lat * (
        a * a / 2 + (5 - t + 9 * c + 4 * c * c) * a ** 4 / 24
        + (61 - 58 * t + t * t + 600 * c - 330 * _EP2) * a ** 6 / 720))
    return easting, northing


def utm_to_wgs84(easting, northing, zone=52):
    """UTM (easting, northing) m → 위경도(도). 북반구."""
    x = easting - _FALSE_EASTING
    mu = northing / _K0 / (_A * (1 - _E2 / 4 - 3 * _E2 ** 2 / 64 - 5 * _E2 ** 3 / 256))
    e1 = (1 - math.sqrt(1 - _E2)) / (1 + math.sqrt(1 - _E2))
    phi = (mu + (3 * e1 / 2 - 27 * e1 ** 3 / 32) * math.sin(2 * mu)
           + (21 * e1 ** 2 / 16 - 55 * e1 ** 4 / 32) * math.sin(4 * mu)
           + (151 * e1 ** 3 / 96) * math.sin(6 * mu)
           + (1097 * e1 ** 4 / 512) * math.sin(8 * mu))
    sin_p, cos_p, tan_p = math.sin(phi), math.cos(phi), math.tan(phi)
    n1 = _A / math.sqrt(1 - _E2 * sin_p * sin_p)
    t1 = tan_p * tan_p
    c1 = _EP2 * cos_p * cos_p
    r1 = _A * (1 - _E2) / (1 - _E2 * sin_p * sin_p) ** 1.5
    d = x / (n1 * _K0)
    lat = phi - (n1 * tan_p / r1) * (
        d * d / 2 - (5 + 3 * t1 + 10 * c1 - 4 * c1 * c1 - 9 * _EP2) * d ** 4 / 24
        + (61 + 90 * t1 + 298 * c1 + 45 * t1 * t1 - 252 * _EP2 - 3 * c1 * c1) * d ** 6 / 720)
    lon = (d - (1 + 2 * t1 + c1) * d ** 3 / 6
           + (5 - 2 * c1 + 28 * t1 - 3 * c1 * c1 + 8 * _EP2 + 24 * t1 * t1) * d ** 5 / 120) / cos_p
    return math.degrees(lat), zone_center_lon(zone) + math.degrees(lon)


class MapGeo:
    """한 맵의 원점 · UTM 대역. map_to_wgs84(x, y) → (위도, 경도)."""

    def __init__(self, origin_e, origin_n, zone=52):
        self.origin_e, self.origin_n, self.zone = float(origin_e), float(origin_n), int(zone)

    @classmethod
    def from_mgeo(cls, map_dir):
        """<맵 폴더>/global_info.json → MapGeo. UTM 북반구가 아니거나 원점이 없으면 ValueError."""
        with open(os.path.join(map_dir, 'global_info.json'), encoding='utf-8') as f:
            info = json.load(f)
        proj = str(info.get('global_coordinate_system', ''))
        zone = re.search(r'\+proj=utm\b.*?\+zone=(\d+)', proj)
        origin = info.get('local_origin_in_global') or []
        if zone is None or '+south' in proj or len(origin) < 2:
            raise ValueError(f'UTM 북반구 맵이 아니다 — {proj!r} · 원점 {origin!r}')
        return cls(origin[0], origin[1], int(zone.group(1)))

    def map_to_wgs84(self, x, y):
        return utm_to_wgs84(x + self.origin_e, y + self.origin_n, self.zone)

    def wgs84_to_map(self, lat, lon):
        e, n = wgs84_to_utm(lat, lon, self.zone)
        return e - self.origin_e, n - self.origin_n
