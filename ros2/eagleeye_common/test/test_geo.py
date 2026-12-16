"""geo — 맵 좌표 ↔ WGS84 위경도(UTM 52N · MGeo 원점)."""

import json
import math

import pytest

from eagleeye_common.geo import MapGeo, utm_to_wgs84, wgs84_to_utm

KCITY_ORIGIN = (302459.942, 4122635.537)


def test_utm_round_trip_is_within_a_millimetre():
    for lat, lon in ((37.24, 126.77), (37.5665, 126.978), (35.0, 129.0), (33.5, 126.5)):
        back = utm_to_wgs84(*wgs84_to_utm(lat, lon))
        assert math.isclose(back[0], lat, abs_tol=1e-8) and math.isclose(back[1], lon, abs_tol=1e-8)


def test_zone_center_meridian_maps_to_false_easting():
    e, n = wgs84_to_utm(37.0, 129.0)
    assert math.isclose(e, 500000.0, abs_tol=1e-6) and 4.0e6 < n < 4.2e6


def test_map_origin_and_offsets(tmp_path):
    info = {'global_coordinate_system': '+proj=utm +zone=52 +ellps=WGS84 +units=m +no_defs',
            'local_origin_in_global': [*KCITY_ORIGIN, 28.991]}
    (tmp_path / 'global_info.json').write_text(json.dumps(info), encoding='utf-8')
    geo = MapGeo.from_mgeo(str(tmp_path))
    lat0, lon0 = geo.map_to_wgs84(0.0, 0.0)
    assert 37.0 < lat0 < 37.5 and 126.5 < lon0 < 127.0              # 경기 화성 K-City 언저리
    lat1, lon1 = geo.map_to_wgs84(0.0, 1000.0)                      # 북쪽 1 km
    assert math.isclose((lat1 - lat0) * 111_000.0, 1000.0, rel_tol=0.01) and abs(lon1 - lon0) < 0.001
    x, y = geo.wgs84_to_map(lat1, lon1)
    assert math.isclose(x, 0.0, abs_tol=1e-3) and math.isclose(y, 1000.0, abs_tol=1e-3)


def test_non_utm_map_is_rejected(tmp_path):
    (tmp_path / 'global_info.json').write_text(json.dumps({'global_coordinate_system': '+proj=tmerc'}),
                                               encoding='utf-8')
    with pytest.raises(ValueError):
        MapGeo.from_mgeo(str(tmp_path))
