# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

`slam_toolbox` is a ROS 2 package for 2D SLAM (mapping and localization) from laser scans. It is built on a heavily modified fork of the `open_karto` scan-matching library (vendored in `lib/karto_sdk`) and uses pluggable nonlinear solvers (Google Ceres by default) for pose-graph optimization.

The current development branch is `ros2`. Build system is `ament_cmake`; the package is a `rosidl_interface_package` (it generates its own service messages).

## Build, Test, Lint

This is a ROS 2 package built with `colcon` inside a workspace (`<ws>/src/slam_toolbox`).

```bash
# Install dependencies (run from workspace root, ROS env sourced)
rosdep install -q -y -r --from-paths src --ignore-src

# Build (Release is the default and is set in CMakeLists.txt)
colcon build --packages-select slam_toolbox

# Build a single package + its deps
colcon build --packages-up-to slam_toolbox

# Source the overlay before running anything
source install/setup.bash
```

### Tests

Test wiring in `CMakeLists.txt` (the `BUILD_TESTING` block, ~lines 190-197) is **commented out**. To run the gtest `test/lifelong_metrics_test.cpp`, uncomment that block first, then:

```bash
colcon test --packages-select slam_toolbox
colcon test-result --verbose          # show results
```

Lint tools are declared as `test_depend` in `package.xml`: `ament_cmake_flake8` (Python), `ament_cmake_cpplint` and `ament_cmake_uncrustify` (C++). They run via `ament_lint_auto` when the test block is enabled.

`test/process_constraints.py` is a standalone analysis script (reads `test/constraints_on_graph.dat`), not part of the test suite.

## Running

Launch files live in `launch/`; each pairs with a config in `config/`:

```bash
ros2 launch slam_toolbox online_async_launch.py   # async mapping (default for live robots)
ros2 launch slam_toolbox online_sync_launch.py    # sync mapping (processes every scan)
ros2 launch slam_toolbox localization_launch.py   # elastic pose-graph localization
ros2 launch slam_toolbox lifelong_launch.py       # experimental lifelong mapping
ros2 launch slam_toolbox offline_launch.py        # offline processing of a bag
```

Nodes subscribe to `/scan` (`sensor_msgs/LaserScan`) + `tf`, and publish `map`, `pose`, and the `map`→`odom` transform. Runtime control is via ROS services (`/slam_toolbox/serialize_map`, `/deserialize_map`, `/pause_new_measurements`, `/manual_loop_closure`, etc.) — see the API section of `README.md`.

## Architecture

### Node-type class hierarchy

All node executables derive from one common base. The base is abstract — `laserCallback` is pure virtual, which is where each mode differs.

- `SlamToolbox` (`slam_toolbox_common.{hpp,cpp}`) — abstract base, a `rclcpp_lifecycle::LifecycleNode`. Owns TF, ROS interfaces, parameters, the solver plugin, the mapper, and all shared service callbacks. Lifecycle transitions (`on_configure`/`on_activate`/...) drive setup/teardown.
- `AsynchronousSlamToolbox` — processes the latest scan, drops backlog (robot never falls behind).
- `SynchronousSlamToolbox` — queues every scan (`std::queue<PosedScan> q_`) and processes in order; adds the `ClearQueue` service.
- `LocalizationSlamToolbox` (derives from Synchronous) — loads a serialized graph, keeps a rolling buffer of recent scans, does not grow the map.
- `LifelongSlamToolbox` (`experimental/`) — adds + decays nodes over time; experimental.
- `MapAndLocalizationSlamToolbox` (`experimental/`) — switchable mapping/localization mode at runtime.

Each `*_node.cpp` is a thin `main()` wrapper; each `*.cpp` library is also registered as an `rclcpp_components` composable node (see `rclcpp_components_register_nodes` at the end of `CMakeLists.txt`).

### Library layering (from `CMakeLists.txt`)

```
kartoSlamToolbox (lib/karto_sdk)   scan matching + Mapper, vendored open_karto fork
        ↑
toolbox_common                     SlamToolbox base + helpers (map_saver,
                                   loop_closure_assistant, laser_utils, slam_mapper)
        ↑
async/sync/localization/lifelong/map_and_localization   one shared lib each
        ↑
*_node executables  +  merge_maps_kinematic
```

`SlamToolboxPlugin` (RVIZ plugin, `rviz_plugin/`) and `ceres_solver_plugin` (`solvers/`) are independent shared libraries.

### Helper components (owned by `SlamToolbox`)

- `SMapper` (`slam_mapper.{hpp,cpp}`) — wraps the karto `Mapper`; the actual SLAM algorithm.
- `LaserAssistant` / `ScanHolder` (`laser_utils`) — convert ROS `LaserScan` to karto types, cache scans.
- `GetPoseHelper` (`get_pose_helper`) — TF-based odometry pose lookup.
- `MapSaver` (`map_saver`) — wraps `nav2_map_server` map saving.
- `LoopClosureAssistant` (`loop_closure_assistant`) — interactive-markers graph manipulation + manual loop closure.

`toolbox_types.hpp` / `toolbox_msgs.hpp` centralize type aliases and message includes. `serialization.hpp` handles boost-serialization of the pose graph (`.posegraph` files).

### Solver plugins

`karto::ScanSolver` is an abstract class loaded via `pluginlib`. `solver_plugins.xml` registers the implementations. Ceres (`solvers/ceres_solver.cpp`) is the only one built by default; G2O/SPA/GTSAM code paths exist but are not compiled. The `mode` param (`mapping` vs `localization`) changes how the Ceres problem is constructed for add/remove performance.

### Service messages

`srv/*.srv` are generated at build time by `rosidl_generate_interfaces` in `CMakeLists.txt`. Adding a new service requires both a `srv/` file and an entry in that `rosidl_generate_interfaces` call.

## Conventions

- C++17, ROS 2 / `ament_cmake`. Core node code lives in `src/` + `include/slam_toolbox/`; experimental modes in the `experimental/` subdirectories.
- `lib/karto_sdk/` is a vendored third-party library with its own `package.xml`, `CMakeLists.txt`, and `CHANGELOG.rst` — treat changes there as modifications to an upstream fork.
- License is LGPL; source files carry the CCPL/Willow Garage header block — preserve it on existing files.
- PRs must pass CI and maintain ABI compatibility within a released ROS distribution (per `README.md`). Serialized `.posegraph` file format is ABI-sensitive — see the "03/23/2021 Note On Serialized Files" section of `README.md`.
- Use the issue and PR templates in `.github/`.
