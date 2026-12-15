# Dependencies and provenance

This source release extracts reusable code from a UR10e research workspace. The original `tase` namespaces and TLOG identifiers are retained for format compatibility. Examples use generated inputs. The standalone skill and field notes are edited from laboratory experience and share the same case IDs.

| Component | Provided separately by the build environment |
|---|---|
| Build | Linux, CMake 3.20 or newer, C++20 compiler, POSIX threads |
| Runtime and planning | Eigen3, JsonCpp, yaml-cpp, FCL, Boost headers |
| Tests and log reader | Python 3 and NumPy |
| Optional mesh test | [UR robot description](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description), see [mesh layout](docs/motion.md) |

The repository contains source and documentation under [Apache-2.0](LICENSE). External libraries and robot meshes are installed separately and retain their own licenses. No controller firmware, site program, recorded experiment or robot mesh is bundled.
