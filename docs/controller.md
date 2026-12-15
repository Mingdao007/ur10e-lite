# Trace one tick

[Scenario](../examples/eight.json) → [reference and plant](../src/runtime/simulation.hpp) → [controller](../src/control/controller.hpp) → [journal and replay](../src/runtime/main.cpp)

Each tick starts with an `Observation` containing the tick index, time in seconds and six measured or simulated joint positions and velocities. The offline runner computes `Reference::q` for the **next** instant. For a Cartesian path it seeds inverse kinematics with the current joint position. `Reference::dt` is in seconds.

The example `JointTracker` returns `(next.q - sample.q) / next.dt` in rad/s.
For example, a 0.0002 rad difference over 0.002 s requests 0.1 rad/s. The runner converts the request to a setpoint by adding `dt * qd` to the current position. The simulated joint moves a fraction `1 - exp(-dt / servo_s)` toward it. In this example that fraction is about 0.1813. The plant represents first-order lag only. It has no contact dynamics or hardware limits.

## Try your own controller

In [controller.hpp](../src/control/controller.hpp), add a default-constructible type inside `namespace rb` with the method `ControlOutput step(const Observation&, const Reference&)`. Change the `Controller` alias to select the type. Each offline run and replay constructs a fresh instance. Keep state in that instance, use the recorded time step and return six finite joint velocities. Rebuild and use a new output directory. The example tracker has no speed limiter and is intended for the simulator.

## Save and reuse a joint point

```sh
base=$(mktemp -d)
./build/ur goto --scenario examples/joints.json --out "$base/first"
./build/ur mark demo --snapshot "$base/first/snapshot.json" --out "$base/waypoint"
./build/ur goto --scenario examples/joints.json --mark "$base/waypoint/mark.json" --out "$base/second"
./build/ur home --scenario examples/joints.json --out "$base/home"
./build/ur replay "$base/second"
```

The mark stores the final observed position. The joint example supplies an illustrative Home target and tolerance. Each invocation starts at the configured start state.

## Read the evidence

| File | Meaning |
|---|---|
| `run.jsonl` | Scenario at start and observed state after the final update |
| `samples.jsonl` | One observation, reference, requested position and requested velocity per tick |
| `snapshot.json` | Final state for a later mark |
| `kwr.tlog` | Zero fixture for testing binary recording |

Replay uses the saved observations and reconstructs the reference and requests. It checks sample order, time, count and absolute differences up to 1e-12 in joint radians and rad/s. With the same controller, expect a zero exit status. A mismatch or malformed run exits nonzero. A replay match says nothing about physical tracking or what a different controller would have measured. Passive RTDE captures lack controller inputs and are outside this replay format.
