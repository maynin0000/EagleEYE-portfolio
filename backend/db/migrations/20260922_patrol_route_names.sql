-- Existing databases: update the five original display names without changing
-- route IDs, route codes, scenario IDs, active flags or session references.
-- Safe to repeat. Independently customized names are deliberately preserved.
BEGIN;

UPDATE patrol_routes AS route
SET route_name = names.new_name
FROM (VALUES
    ('ROUTE_A', 'A 루트', '상암 안전 순찰로'),
    ('ROUTE_B', 'B 루트', '강남 도심 순찰로'),
    ('ROUTE_C', 'C 루트', '종로 도심 순찰로'),
    ('ROUTE_D', 'D 루트', '서부권 생활안전로'),
    ('ROUTE_E', 'E 루트', '동북권 순찰로')
) AS names(route_code, old_name, new_name)
WHERE route.route_code = names.route_code
  AND route.route_name = names.old_name;

COMMIT;
