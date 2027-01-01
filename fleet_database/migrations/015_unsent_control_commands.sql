-- Снятая до передачи команда не занимала ревизию в Dispatch.
-- Её command_id и точное содержимое остаются в истории навсегда.
ALTER TABLE control_commands
    ADD COLUMN cancelled_before_send BOOLEAN NOT NULL DEFAULT FALSE,
    ADD CONSTRAINT cancelled_command_is_closed CHECK (NOT cancelled_before_send OR resolved);

ALTER TABLE control_commands DROP CONSTRAINT control_commands_logical_command;

CREATE UNIQUE INDEX control_commands_logical_command
    ON control_commands (mission_id, attempt, kind, move_node_id, revision)
    WHERE NOT cancelled_before_send;
