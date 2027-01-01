-- Historical commands survive removal and re-registration of a robot.
CREATE TABLE operator_commands (
    request_id text PRIMARY KEY,
    command_id text NOT NULL UNIQUE,
    control_instance text NOT NULL,
    parameters jsonb NOT NULL,
    document jsonb NOT NULL
);
