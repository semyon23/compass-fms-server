<p align="center">
  <img src="docs/banner.svg" alt="COMPASS Fleet Manager Server — Mobile robot simulator" width="100%">
</p>

# Mobile robot simulator · `robot_simulation`

Runs virtual robots that accept orders, travel between nodes, perform actions, and report their position and battery level. Use it to exercise mission assignment, traffic conflicts, and cancellations before testing on the warehouse or factory floor.

## Build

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

Check the following settings in [config.yaml](config/config.yaml):

- `mqtt` sets the broker address, port, and credentials. Use the same broker as fleet_dispatch.
- `robots` lists the simulated robots. `initial_state` sets their starting map, position, and battery level. Use the mission’s map when testing in COMPASS.
- If set, `behavior_tree.xml_path` must point to [robot_tree.xml](trees/robot_tree.xml).

By default the executable reads the source checkout’s config/config.yaml. Pass `--config FILE` to select another file. The [two-robot example](config/robot_simulator.example.yaml) uses port 1883 and contains no password. Use a private copy for broker credentials. If you omit `behavior_tree.xml_path`, the simulator uses the tree from the build checkout. A robot-specific section replaces the corresponding common section. Omitted values within that section use simulator defaults.

Start the broker and simulator:

```bash
sudo systemctl start mosquitto
./cmake-build-debug/robot_simulation/robot_simulation
```

The log shows each robot’s serial number and `Waiting for order`. To send a mission through COMPASS, start [fleet_dispatch](../fleet_dispatch/README.md) and [fleet_control](../fleet_control/README.md), register the robot using its logged serial number, and set its position on the map.

To run all four services together, see the [test stand guide](../deploy/README.md).
