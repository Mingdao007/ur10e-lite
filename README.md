# UR10e Lite

[简体中文](README.zh-CN.md) · [Field notes / 实验经验库](experience/README.md) · [Controller example](docs/controller.md) · [Apache-2.0](LICENSE)

A small C++20 research toolkit for the UR10e. Trace a joint command from a reference through a controller to a recorded response, then recompute it from the recorded inputs. The examples run on Linux without a robot, ROS installation or force sensor.

**Start with a figure eight.** The CLI simulates free-space motion. It can also subscribe to a separately configured RTDE source for passive capture. The C++ communication libraries and the Teach Pendant template are integration material for developers.

## Build on Ubuntu 22.04

Run from the checkout root. Python and NumPy support the tests and log reader.

```sh
sudo apt-get update
sudo apt-get install -y build-essential cmake libeigen3-dev libjsoncpp-dev libyaml-cpp-dev libfcl-dev libboost-dev python3-numpy
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 4
ctest --test-dir build --output-on-failure
```

## Run and replay

```sh
out="$(mktemp -d)/eight"
./build/ur run --scenario examples/eight.json --out "$out"
./build/ur replay "$out"
python3 tools/tlog.py "$out/kwr.tlog"
```

Expect 2,100 ticks and `"match":true`. Open `samples.jsonl` to compare `reference_q_rad`, `request_qd_rad_s` and `actual_q_rad`.
Here, actual means the simulated state at the start of the tick. The KWR file contains synthetic zero samples to demonstrate binary I/O. It carries no measured contact forces.

## Where to start

| Goal | Entry point |
|---|---|
| Replace the example tracker, inspect a run or use a saved point | [Controller and CLI](docs/controller.md) |
| Compute FK, IK, a figure eight, Home error or self-intersections | [Motion](docs/motion.md) |
| Follow a Dashboard query, RTDE frame and reverse command through a loopback | [Communication](docs/communication.md) |
| Record joint motion and TCP poses without issuing motion | [Passive capture](docs/capture.md) |
| Decode KWR75 packets and transform wrenches | [Sensor](docs/sensor.md) |
| Write, inspect and recover partial binary logs | [Recording](docs/recording.md) |
| Search 39 Chinese troubleshooting notes in a browser | Download [index.html](experience/index.html) and open the file locally |

## Layout

`src/` contains the libraries and runtime. `tests/` contains fake peers and regression tests.
`examples/` holds synthetic scenarios. `config/` contains a blank-host RTDE template.
`tp/` holds the unconfigured URScript receiver. `tools/` contains the TLOG reader.
The [skill references](codex-app-ur10e-lite/references/) and offline HTML use one [case table](codex-app-ur10e-lite/references/experience/lessons.tsv).

## Codex App

Copy the complete skill directory from this checkout. The command preserves any existing installation.

```sh
dest="$HOME/.agents/skills"
mkdir -p "$dest"
test ! -e "$dest/codex-app-ur10e-lite" && cp -R codex-app-ur10e-lite "$dest/"
```

Start a new session and try `$codex-app-ur10e-lite Explain how to distinguish missing RTDE samples from a delayed reader.`
The skill includes the search tool. Build commands require this checkout.

## Claude CLI

Paste the [Claude Code excerpt](claude-code-cli/CLAUDE.ur10e-lite.md) into your project's `CLAUDE.md`. Keep `codex-app-ur10e-lite/references/` at the project root for case lookup.
Try asking which observations establish that a new Teach Pendant program is running.

## Privacy and hardware scope

Keep local configurations and captures outside version control. Joint positions, TCP offsets and program paths can identify a workstation.
The CLI never loads the TP program or commands physical motion. Only `record` and `teach` use the network with an explicit `--io` file.
The low-level libraries can interact with hardware. The TP template contains motion primitives. Review the controller version, tool, calibration, limits and site risks before integrating them. This release has offline and local loopback tests only. No research contact controller, lab calibration, automatic recovery service or physical performance claim is included.

See [dependencies](DEPENDENCIES.md) and [release notes](CHANGELOG.md).
