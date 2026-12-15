# Following one command through the wire

Use this test to see how an outbound request relates to an inbound observation.
The real clients and C++ test peers exchange bytes over TCP on the loopback interface.
The test uses ephemeral ports. It never discovers a controller or runs URScript.

```sh
ctest --test-dir build -R '^wire_loopback$' -V
```

Read [roundtrip()](../tests/wire_loopback.cpp) alongside the [RTDE peer](../tests/wire_rtde_peer.hpp)
and [velocity receiver](../tests/wire_peer606.hpp). The receiver integrates a single
joint velocity in memory so a duplicate command would visibly change the expected angle twice.
It has no inertia, contact or actuator model.

## C++ interfaces

Link `ur_wire` and include the headers relative to [src/communication](../src/communication/).
Use one owner per connection.

| Header | Interface | Behavior |
|---|---|---|
| `io/dashboard_client.hpp` | `tase::io::DashboardClient` | Blocking setup, greeting check and one-line commands. The test queries `programState`. |
| `io/rtde_client.hpp` | `tase::io::RtdeClient` | RTDE v2 negotiation followed by nonblocking receive. Names in `RtdeConfig::outputs` determine the fields. An empty input list requests no write recipe. |
| `io/reverse_server.hpp` | `tase::io::ReverseServer` | Accept one client from the selected IPv4. A partial packet write closes the stream. |
| `wire/packet606.hpp` | `tase::wire::Packet` | Use named slots and `encode_ascii30` to serialize an array. A zero length signals an encoding error. |

Treat setup and Dashboard work as blocking. Keep them outside the control loop.
The Dashboard client exposes commands that can affect a connected controller.
For passive observations use the [capture example](capture.md).

After RTDE `open` and `start`, drain `on_readable` once for data buffered with the start reply,
then call it on readable events. Process `states()` before the next drain. If the drain
returns a fault, check for complete states already received before the fault and end the stream.
When a single drain receives more than `kMaxBatch` frames, the last slot holds the newest frame.
Check `stats().states_overwritten` for the loss count. Check the negotiated field names and
types before interpreting a member initialized to zero.

`RobotState::robot_timestamp` is controller time in seconds.
`received_ns` is a host monotonic estimate in nanoseconds. The client uses kernel receive
timestamps where available and falls back to the host receive time. Multiple RTDE frames in a
single socket read may share a stamp. A fragmented frame uses the earliest contributing stamp.
Calculate sample periods within one clock domain.

## What the receiver echoes

The reverse channel carries 30 ASCII numbers per record, including one packed control word.
The codec preserves the 606 field layout. The light receiver uses this subset.

| Exchange | Packed word | Expected response |
|---|---:|---|
| Ready | 0 | Establish epoch and acknowledge the packet in state 78 |
| Arm | 364 | Consume a new session sequence and enter state 21 |
| Update | 324 | Match the session, epoch and token, then consume the six joint velocities in rad/s |
| Stop | 456 | Report state 90 and reason 4 |

Output integer registers 24 through 30 contain epoch, ordinal, state, token, reason,
consumed session sequence and kind. Output double register 24 echoes the packet sequence.
Use these fields to identify the acknowledged request. Use `actual_q` and `actual_qd`
from separate RTDE observations to evaluate motion. A successful send, a Dashboard
reply or a TP echo alone cannot establish arrival.

[light.script.in](../tp/light.script.in) is an unrendered Teach Pendant (TP) template.
It contains real motion primitives. Host IPv4, reverse port, speed acceleration and stop
deceleration in rad/s² are intentionally unassigned. The library neither installs nor
starts this template. A physical integration requires its own controller compatibility
checks, motion limits and risk assessment.

The template reads the packet timeout in seconds from RTDE input double register 47
once per connection. An invalid value ends the session. An expired lease produces
reason 43. A duplicate velocity packet leaves the lease unchanged. The loopback test
passes a synthetic timeout through the input recipe and advances a test clock to
exercise this case. Its result covers the C++ receiver and packet transport only.
