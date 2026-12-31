# COMPASS configuration

`compass_config` is a static C++23 library for Linux. It has no background process.
The three services can read a consistent snapshot from the same YAML file. Each
process owns its snapshot. Reload and service restarts belong to the caller.

## Standalone build

Run from the repository root with CMake, yaml-cpp and Catch2 3 installed.

```bash
cmake -S shared/compass_config -B build/compass-config -DCOMPASS_CONFIG_BUILD_TESTS=ON
cmake --build build/compass-config --parallel 3
ctest --test-dir build/compass-config --output-on-failure --no-tests=error
```

The tests use the server and simulator examples in the checkout. They need no
broker, PostgreSQL, gRPC or running robots.

## Server settings

Link `compass_config::compass_config` and include `compass_config/FmsConfig.hpp`.
The [server example](../../deploy/fms_config.example.yaml) is the installation
template. Copy it once when provisioning a new site. The library never creates
a missing working file or falls back to environment variables.

```cpp
const auto dispatch = compass_config::load_dispatch(path);
const auto& broker = dispatch.mqtt;
const auto& database = dispatch.database;
```

`load_database`, `load_dispatch` and `load_control` validate the complete file
and return only the settings for the requested service. Durations use chrono
types. An empty planning thread count means automatic selection. Keep passwords
and private keys outside the server document.

Only Control should call the editing interface. Read the document once and keep
its revision while editing. Send changes only after checking user permissions.

```cpp
auto next = compass_config::load_fms(path);
next.control.traffic.pbs_max_branches = 128;
next.revision = compass_config::save_fms(path, next);
```

Version 1 uses the seven uppercase keys from the initial design. Reading it
normalizes those keys in memory. An explicit save writes schema 2 with lowercase
keys and increments the revision. The writer emits a new document and discards
comments and custom formatting. It rejects mixed spellings and unknown keys.
Omitting clear_path, auto_parking or auto_charging disables the corresponding
action. The optional `fleet_control.legacy` block preserves the three settings of the current controller until the planner cutover. The server and simulator have different
schemas.

On Linux the writer locks the parent directory across the revision check and
replacement. Use a dedicated local directory. The writer needs permission to
create and rename files there and preserve the original owner, group and mode.
An invalid edit, conflict or failure before rename leaves the original intact.
On `Error::Conflict`, reload and reconcile the edit. On `Error::Durability`,
rename succeeded but the directory sync failed. Reload before retrying.
The lock coordinates writers that use this library.

## Service startup

Use `compass_config/Startup.hpp` to parse `--config` and `--check-config`. Each service reads the same file at startup. The default path is `/etc/compass-fms/fms_config.yaml`. The [stand guide](../../deploy/README.md) lists the required credentials. Offline validation does not test network access or authenticate to PostgreSQL or MQTT.

## Simulator

The [robot profile](../../robot_simulation/config/robot_simulator.yaml) uses its own schema.
The simulator reads the broker endpoint from the FMS document selected by `--fms-config`.
Its adapter links `compass_config::yaml`. Robot types, defaults and section replacement
stay in the simulator. The FMS editing interface cannot save a simulator profile.
