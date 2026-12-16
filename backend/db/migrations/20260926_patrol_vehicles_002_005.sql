-- S15P21A205-245: add display vehicles to an existing PostgreSQL database.
-- Repeatable: existing vehicle codes and their current state are never overwritten.
INSERT INTO patrol_vehicles (patrol_vehicle_id, vehicle_code, vehicle_name, vehicle_model)
VALUES
    ('00000000-0000-4000-8000-000000000102', 'PV_002', '순찰 2호차', 'GV70'),
    ('00000000-0000-4000-8000-000000000103', 'PV_003', '순찰 3호차', 'GV70'),
    ('00000000-0000-4000-8000-000000000104', 'PV_004', '순찰 4호차', 'GV70'),
    ('00000000-0000-4000-8000-000000000105', 'PV_005', '순찰 5호차', 'GV70')
ON CONFLICT (vehicle_code) DO NOTHING;
