<p align="center">
  <img src="docs/banner.svg" alt="COMPASS Fleet Manager Server — Robot communication" width="100%">
</p>

# Robot communication · `fleet_dispatch`

Receives missions from fleet_control and sends orders to robots. It reports when a robot starts moving, reaches a node, completes an action, or encounters an error. It also delivers route extensions and cancellation requests.

## Build

Run the commands from the repository root. For the first build, set `VCPKG_ROOT` to your vcpkg installation and configure the build directory:

```bash
cmake -S . -B cmake-build-debug -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_TOOLCHAIN_FILE="$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake"
```

Once configured, build the service:

```bash
cmake --build cmake-build-debug --target fleet_dispatch -j 4
```

## Run

Start [fleet_database](../fleet_database/README.md) and the MQTT broker. On the WSL test machine, start Mosquitto with:

```bash
sudo systemctl start mosquitto
```

Set `mqtt.tcp.port` to `1884` for this test broker. Prepare the [site credentials](../deploy/README.md). Add `--check-config` to validate the file and credentials offline.

```bash
./cmake-build-debug/fleet_dispatch/fleet_dispatch --config deploy/fms_config.yaml
```

Look for `fleet_dispatch started` in the log. Fleet control uses the configured gRPC endpoint (default `127.0.0.1:5001`). The default health check reports inventory readiness. The named `mqtt` check reports broker acknowledgement. A missing order acknowledgement triggers a State request. Only an explicit order refusal counts as a rejection. To run a mission, connect a robot or the [simulator](../robot_simulation/README.md) to the same broker.

To run all four services together, see the [test stand guide](../deploy/README.md).
