-- Production reference data only. Operator credentials are created separately.
INSERT INTO patrol_vehicles (patrol_vehicle_id, vehicle_code, vehicle_name, vehicle_model)
VALUES ('00000000-0000-4000-8000-000000000101', 'PV_001', '순찰 1호차', 'GV70')
ON CONFLICT (vehicle_code) DO NOTHING;

INSERT INTO patrol_routes (route_id, route_code, route_name) VALUES
('00000000-0000-4000-8000-000000000201', 'ROUTE_A', '상암 안전 순찰로'),
('00000000-0000-4000-8000-000000000202', 'ROUTE_B', '강남 도심 순찰로'),
('00000000-0000-4000-8000-000000000203', 'ROUTE_C', '종로 도심 순찰로'),
('00000000-0000-4000-8000-000000000204', 'ROUTE_D', '서부권 생활안전로'),
('00000000-0000-4000-8000-000000000205', 'ROUTE_E', '동북권 순찰로')
ON CONFLICT (route_code) DO NOTHING;

-- Temporary presentation data only. Replace with measured route data before relying on estimates.
-- Coordinates are short Sangam MGeo road segments for UI preview, NOT the ROS driving paths.
UPDATE patrol_routes AS route
SET estimated_duration_minutes = demo.minutes,
    estimated_distance_meters = demo.meters,
    patrol_areas = demo.areas,
    preview_map_name = 'R_KR_PR_Sangam_NoBuildings',
    preview_points = demo.points::jsonb
FROM (VALUES
  ('ROUTE_A', 30, 6800, ARRAY['상암', '마포']::text[], '[[-376.7,-1672.16],[-571.9,-1520.51],[-772.45,-1366.31],[-969.9,-1217.12],[-1171.21,-1063.93],[-1385.69,-802.35]]'),
  ('ROUTE_B', 35, 8100, ARRAY['강남', '서초']::text[], '[[-1385.69,-802.35],[-1187.61,-710.09],[-970.15,-684.19],[-756.91,-669.15],[-563.17,-714.72],[-328.31,-939.92]]'),
  ('ROUTE_C', 25, 5400, ARRAY['종로', '중구']::text[], '[[484.44,-2500.65],[353.27,-2376.47],[216.81,-2258.53],[72.25,-2148.78],[-72.19,-2038.89],[-286.16,-1877.47]]'),
  ('ROUTE_D', 40, 9200, ARRAY['마포', '서대문', '은평']::text[], '[[-532.99,-507.33],[-415.48,-597.62],[-301.88,-693.04],[-206.13,-806.37],[-104.03,-914.03],[53.5,-1060.81]]'),
  ('ROUTE_E', 30, 7100, ARRAY['성동', '광진', '동대문']::text[], '[[751.34,-1938.69],[752.49,-1838.38],[701.24,-1741.07],[649.17,-1638.02],[596.39,-1541.57],[484.75,-1429.03]]')
) AS demo(code, minutes, meters, areas, points)
WHERE route.route_code = demo.code
  AND route.estimated_duration_minutes IS NULL
  AND route.estimated_distance_meters IS NULL
  AND route.preview_points IS NULL;
