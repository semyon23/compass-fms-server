<p align="center">
  <img src="docs/banner.svg" alt="COMPASS Fleet Manager Server — Fleet control" width="100%">
</p>

# Fleet control · `fleet_control`

Assigns missions to available robots and reserves the nodes and lanes they need. A robot waits when another robot holds the next section of its route. Operators use this service to create or cancel missions and see how far each robot is allowed to travel.

## Planning boundary

The [planning coordinator](planning/include/planning/PlanningCoordinator.hpp) links Control to the public APIs of both planning libraries. Its inputs are immutable snapshots. The running service still uses `MissionAssigner` and `MissionRunner` for live decisions. The coordinator has no connection to Dispatch.

- `prepare_candidates` checks that the mission and traffic snapshots share a map, map version and sequence. The result retains the traffic environment revision for later route estimates.
- `assess_traffic` asks the traffic planner for a schedule without requesting permission to move. Existing reservations remain protected. The caller owns the planning state.

The `fleet_control_planning_tests` target exercises both calls. To work on this boundary in isolation, use the `fleet_control/planning` directory as the CMake source. This build requires CMake 3.21 or later, C++23, Boost headers and Catch2 3 for tests.

## Build

Run the commands from the repository root. For the first build, set `VCPKG_ROOT` to your vcpkg installation and configure the build directory:

```bash
cmake -S . -B cmake-build-debug -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_TOOLCHAIN_FILE="$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake"
```

Once configured, build the service:

```bash
cmake --build cmake-build-debug --target fleet_control -j 4
```

## Run

Start [fleet_database](../fleet_database/README.md) and [fleet_dispatch](../fleet_dispatch/README.md), then launch fleet_control in a separate terminal:

```bash
./cmake-build-debug/fleet_control/fleet_control --config deploy/fms_config.yaml
```

Prepare the [site settings](../deploy/README.md) first. Add `--check-config` to validate them offline. The optional `fleet_control.legacy` section holds the old controller's battery threshold, margin and speed. Use `--trace-missions ID1,ID2` for a test replay.

Check the connections from another terminal with the configured HTTP port.

```bash
curl -sS http://127.0.0.1:8003/api/health
```

A healthy service returns `"status":"OK"`. If the status is `DEGRADED`, the `services` field shows which connection needs attention.

To run all four services together, see the [test stand guide](../deploy/README.md).
