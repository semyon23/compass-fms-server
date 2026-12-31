"""These launch tests need neither MQTT nor running services."""
from pathlib import Path

import pytest
import yaml

from stand_config import service_command


def test_private_dispatch_and_control_use_distinct_proxies(tmp_path, monkeypatch):
    monkeypatch.setenv("MQTT_PORT", "9999")
    monkeypatch.setenv("FMS_TRAFFIC_REPLAY_MISSIONS", "m1,m2")
    prefix = ["stdbuf", "-oL", Path("bin/fleet_dispatch")]
    dispatch = service_command(prefix, tmp_path / "dispatch.log", mqtt_port=26885,
                               database="127.0.0.1:25002", dispatch="127.0.0.1:25001")
    control = service_command(["fleet_control"], tmp_path / "control.log",
                              database="127.0.0.1:24002", dispatch="127.0.0.1:24001",
                              http="127.0.0.1:28003")
    assert dispatch[:-1] == [*prefix, "--config"]
    assert control[3:] == ["--trace-missions", "m1,m2"]
    fd = yaml.safe_load(dispatch[-1].read_text())
    fc = yaml.safe_load(control[2].read_text())
    assert fd["mqtt"]["tcp"]["port"] == 26885
    assert fd["fleet_dispatch"]["mqtt_username"] == ""
    assert fd["fleet_dispatch"]["grpc"]["port"] == 25001
    assert fd["fleet_database"]["grpc"]["port"] == 25002
    assert fc["fleet_dispatch"]["grpc"]["port"] == 24001
    assert fc["fleet_database"]["grpc"]["port"] == 24002
    assert fc["fleet_control"]["http"]["port"] == 28003


def test_simulator_takes_a_profile_and_the_isolated_broker(tmp_path):
    profile = tmp_path / "simulator.yaml"
    profile.write_text("robots: [{serial_number: 101}]")
    binary = Path("bin/robot_simulation")
    log = tmp_path / "simulator.log"
    command = service_command([binary], log, profile=profile, mqtt_port=21884)
    assert command[:-1] == [binary, "--config", profile, "--fms-config"]
    assert yaml.safe_load(command[-1].read_text())["mqtt"]["tcp"]["port"] == 21884
    assert profile.read_text() == "robots: [{serial_number: 101}]"
    with pytest.raises(ValueError):
        service_command([binary], log, profile=profile)


def test_other_tools_receive_no_fms_arguments(tmp_path):
    args = ["mosquitto", "-c", tmp_path / "mosquitto.conf"]
    assert service_command(args, tmp_path / "broker.log") == args
    assert not list(tmp_path.iterdir())
