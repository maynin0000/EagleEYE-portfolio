-- Apply once to existing databases before deploying the expanded patrol-routes API.
ALTER TABLE patrol_routes
  ADD COLUMN IF NOT EXISTS estimated_duration_minutes INTEGER,
  ADD COLUMN IF NOT EXISTS estimated_distance_meters INTEGER,
  ADD COLUMN IF NOT EXISTS patrol_areas TEXT[] NOT NULL DEFAULT '{}',
  ADD COLUMN IF NOT EXISTS preview_map_name VARCHAR(100),
  ADD COLUMN IF NOT EXISTS preview_points JSONB;

DO $$ BEGIN
  IF NOT EXISTS (SELECT 1 FROM pg_constraint WHERE conname = 'patrol_routes_duration_positive') THEN
    ALTER TABLE patrol_routes ADD CONSTRAINT patrol_routes_duration_positive CHECK (estimated_duration_minutes > 0);
  END IF;
  IF NOT EXISTS (SELECT 1 FROM pg_constraint WHERE conname = 'patrol_routes_distance_positive') THEN
    ALTER TABLE patrol_routes ADD CONSTRAINT patrol_routes_distance_positive CHECK (estimated_distance_meters > 0);
  END IF;
  IF NOT EXISTS (SELECT 1 FROM pg_constraint WHERE conname = 'patrol_routes_preview_pair') THEN
    ALTER TABLE patrol_routes ADD CONSTRAINT patrol_routes_preview_pair CHECK ((preview_map_name IS NULL) = (preview_points IS NULL));
  END IF;
END $$;

COMMENT ON COLUMN patrol_routes.preview_map_name IS 'preview_points와 같은 좌표계의 지도 이름';
COMMENT ON COLUMN patrol_routes.preview_points IS '관제 지도 미리보기용 [x,y] 배열. 실제 경로를 확인한 뒤 채운다.';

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
