-- Существующим роботам карту назначает оператор. Версии документов карт сохраняются.
ALTER TABLE maps ADD COLUMN map_instance_id uuid NOT NULL DEFAULT gen_random_uuid() UNIQUE;
ALTER TABLE robots
    ADD COLUMN registration_id uuid NOT NULL DEFAULT gen_random_uuid() UNIQUE,
    ADD COLUMN assigned_at timestamptz,
    ADD COLUMN config_revision bigint NOT NULL DEFAULT 1,
    ADD COLUMN assigned_map_id text REFERENCES maps(map_id) ON DELETE RESTRICT;
CREATE INDEX robots_assigned_map ON robots (assigned_map_id);
CREATE INDEX missions_requested_robot ON missions ((body->>'requestedRobotId'))
    WHERE state NOT IN ('COMPLETED', 'CANCELED', 'FAILED');

UPDATE robot_status AS s
SET status = jsonb_set(s.status, '{registrationId}', to_jsonb(r.registration_id))
FROM robots AS r WHERE s.robot_id = r.robot_id;
-- Старые оценки готовности не учитывали рабочую карту.
UPDATE robot_availability SET availability =
    '{"state":"AVAILABILITY_STATE_NOT_READY","reasons":[{"code":"MAP_NOT_ASSIGNED","message":"Choose a working map"}]}'::jsonb;
