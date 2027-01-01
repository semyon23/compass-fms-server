-- Historical documents keep version zero until the robot publishes a new passport.
ALTER TABLE robot_factsheets ADD COLUMN revision bigint NOT NULL DEFAULT 0 CHECK (revision >= 0);
