<p align="center">
  <img src="docs/banner.svg" alt="COMPASS Fleet Manager Server — Mobile robot simulator" width="100%">
</p>

# Mobile robot simulator · `robot_simulation`

Runs virtual robots that accept orders, travel between nodes, perform actions, and report their position and battery level. Use it to exercise mission assignment, traffic conflicts, and cancellations before testing on the warehouse or factory floor.

## Build

### Standalone build

Open this directory as a CMake project in CLion or run the commands below
from the repository root. Keep the adjacent `shared` and `vda5050` directories.
The simulator uses C++23, CMake 3.21 or later, Boost.Asio, Boost.MQTT5, spdlog,
yaml-cpp, nlohmann_json and BehaviorTree.CPP 4. The tests also need Catch2 3.
No gRPC or PostgreSQL installation is required for this build.

```bash
cmake -S robot_simulation -B robot_simulation/cmake-build-debug -DFMS_BUILD_TESTS=ON
cmake --build robot_simulation/cmake-build-debug --parallel 2
ctest --test-dir robot_simulation/cmake-build-debug --output-on-failure --no-tests=error
```

If Boost.MQTT5 is installed separately, add
`-DBOOST_MQTT5_INCLUDE_DIR=/path/to/mqtt5/include` to the configure command
or the CLion CMake options. The directory must contain `boost/mqtt5/mqtt_client.hpp`.
For a ROS installation, load the ROS environment before configuring CMake.

The standalone executable is `robot_simulation/cmake-build-debug/robot_simulation`.
Use the same arguments shown below for both builds.

### Full server build

Run the commands from the repository root. For the first build, set `VCPKG_ROOT` to your vcpkg installation and configure the build directory:

```bash
cmake -S . -B cmake-build-debug -DCMAKE_BUILD_TYPE=Debug \
  -DCMAKE_TOOLCHAIN_FILE="$VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake"
```

Once configured, build the service:

```bash
cmake --build cmake-build-debug --target robot_simulation -j 4
```

## Run

Use the [robot profile](config/robot_simulator.yaml) for client identity, motion, dimensions, battery and starting positions. Each robot-specific section replaces its whole common section. Omitted values in that section use simulator defaults. The default behavior tree is [robot_tree.xml](trees/robot_tree.xml).

Use the same [site settings](../deploy/README.md) as Dispatch for the MQTT host and port. The simulator reads its own password from `credentials/mqtt_simulator_password` beside the FMS file. It rejects a broker address, port or password inside the robot profile. The two clients must have distinct client IDs.

Check the settings offline. To start the simulator with a running broker, omit `--check-config`.

```bash
./cmake-build-debug/robot_simulation/robot_simulation \
  --config robot_simulation/config/robot_simulator.yaml \
  --fms-config deploy/fms_config.yaml --check-config
```

The log shows each robot’s serial number and `Waiting for order`. To send a mission through COMPASS, start [fleet_dispatch](../fleet_dispatch/README.md) and [fleet_control](../fleet_control/README.md), register the robot using its logged serial number, and set its position on the map.

To run all four services together, see the [test stand guide](../deploy/README.md).
