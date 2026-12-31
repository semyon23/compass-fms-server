"""Isolated configuration for the C++ processes launched by the stand tests."""
import os
from pathlib import Path

import yaml


TEMPLATE = Path(__file__).resolve().parents[2] / "deploy/fms_config.example.yaml"


def _endpoint(section, address):
    host, port = address.rsplit(":", 1)
    section.update(listen=host, host=host, port=int(port))


def _postgres(config, directory, url):
    from psycopg.conninfo import conninfo_to_dict

    db = conninfo_to_dict(url)
    config["postgresql"].update(host=db["host"], port=int(db["port"]),
                                username=db["user"], database=db["dbname"])
    credentials = directory / "credentials"
    credentials.mkdir(mode=0o700, exist_ok=True)
    if "password" in db:
        path = credentials / "postgresql_password"
        path.touch(mode=0o600)
        path.write_text(db["password"])
    else:
        source = Path(os.environ["PGPASSFILE"]).resolve(strict=True)
        path = credentials / "postgresql_passfile"
        if not path.exists():
            path.symlink_to(source)


def service_command(args, log, *, database=None, dispatch=None, http=None,
                    postgres=None, mqtt_port=None, profile=None):
    """Each service can use its own test proxy without changing another process."""
    service = Path(args[-1]).name
    if service not in {"fleet_dispatch", "fleet_database", "fleet_control", "robot_simulation"}:
        return args
    config = yaml.safe_load(TEMPLATE.read_text())
    config["fleet_dispatch"]["mqtt_username"] = ""  # Private test brokers allow anonymous clients.
    if database:
        _endpoint(config["fleet_database"]["grpc"], database)
    if dispatch:
        _endpoint(config["fleet_dispatch"]["grpc"], dispatch)
    if http:
        _endpoint(config[service]["http"], http)
    if mqtt_port is not None:
        config["mqtt"]["tcp"]["port"] = int(mqtt_port)
    path = Path(log).with_suffix(".fms.yaml")
    if postgres:
        _postgres(config, path.parent, postgres)
    path.write_text(yaml.safe_dump(config, sort_keys=False))
    if service == "robot_simulation":
        if not profile or not mqtt_port:
            raise ValueError("simulator requires an isolated profile and broker")
        return [*args, "--config", profile, "--fms-config", path]
    command = [*args, "--config", path]
    trace = os.getenv("FMS_TRAFFIC_REPLAY_MISSIONS")
    if service == "fleet_control" and trace:
        command.extend(["--trace-missions", trace])
    return command
