# Motion primitives

Link `ur_motion` and include `motion.hpp`. These routines work on numbers in memory. They open no device connections.

## From joint angles to a path

```cpp
#include "motion.hpp"

void plan() {
    const rb::Arm arm;
    const rb::Q start(0., -1.5, 1.5, -1.5, -1.5, 0.);
    const auto center = arm.frame(start).tcp;
    rb::Q seed = start;
    for (int i = 0; i <= 100; ++i) {
        const auto goal = rb::eightAt(center, i / 100., 0.03, 0.015);
        seed = arm.inverse(goal, seed);
    }
    const rb::Home home(arm, start, 1e-4);
    const auto endpoint_error = home.inspect(arm, seed);
}
```

The example checks whether the computed loop closes. Physical Home verification takes a fresh six-joint measurement as the second argument to `inspect`. A command acknowledgement alone cannot establish arrival. The result includes the largest absolute joint error, its one-based joint index, the joint acceptance flag and separate Cartesian errors. A full turn counts as a joint error even when the tool pose coincides.

- Joint order starts with shoulder pan and ends with wrist 3. Angles are radians and lengths are metres.
- `Arm()` uses nominal UR10e dimensions with zero tool offset. `Arm(offset)` accepts a translation and rotation vector in tool coordinates. `Arm(yaml_text, offset)` accepts the contents of a UR calibration YAML with six fixed transforms under `kinematics`. Keep the calibration specific to each robot. The built-in geometry uses the UR controller base convention, which differs from the ROS `base_link` orientation by half a turn about Z.
- `arm.frame(q)` returns the TCP transform and geometric Jacobian, with linear rows followed by angular rows in the base frame. `arm.dh(q)` evaluates a Denavit–Hartenberg chain derived from the same fixed transforms. Comparing these calculations checks internal consistency only.
- `arm.inverse(target, seed)` uses local damped iterations. Pass the previous solution as the next seed. It throws on non-convergence. A solution can still violate joint limits or intersect another link.
- `jointAt(start, end, u)` interpolates each joint with a quintic profile, clamping normalized time to [0, 1]. `eightAt(center, u, x, y)` keeps orientation and height fixed while tracing a sinusoidal figure eight in base XY. The two amplitudes are measured from the centre. Uniform phase produces varying Cartesian speed.

## Optional mesh check

Install the [UR robot description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description) separately. The nominal dimensions and mesh placements follow the UR10e model in `ur_description` 2.13.0. This package supplies no third-party mesh files.

```sh
cmake -S . -B build -DBUILD_TESTING=ON \
  -DUR10E_MESH_DIR="$(ros2 pkg prefix --share ur_description)/meshes/ur10e/collision"
cmake --build build --target motion_test
ctest --test-dir build -R '^motion' --output-on-failure
```

`UR10E_MESH_DIR` enables the optional test. Application code supplies its mesh directory to the checker explicitly.

```cpp
rb::SelfCheck check(mesh_dir);
std::string hit = check(arm.frame(q));
```

Construct the checker once and sample each planned trajectory before using it. The directory must contain binary STL files in metres named `base`, `shoulder`, `upperarm`, `forearm`, `wrist1`, `wrist2` and `wrist3`, each with extension `.stl`. Missing or malformed files raise an exception. The checker returns the first intersecting non-adjacent link pair as indices, with base at 0 and wrist 3 at 6. An empty return covers that one sampled posture only. Tools, neighbouring links, surrounding fixtures and motion between samples are outside this check.
