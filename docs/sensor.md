# External KWR75 force and torque

Link the C++20 target `ur_sensor` on Linux. The example in
[the sensor test](../tests/sensor_check.cpp) uses a TCP peer on loopback only.
Run it from the build directory with `ctest -R sensor_loopback --output-on-failure`.

## Receiving a frame

The driver supports the serial-over-TCP stream with a 28-byte frame,
`48 AA` followed by six little-endian float32 values and `0D 0A`.
Confirm this format and the kgf and kgf·m units for your sensor variant.

- Set a numeric IPv4 address and port explicitly in `tase::io::KwrConfig`.
  [KwrClient](../src/sensors/io/kwr_client.hpp) owns its sockets.
  Call `open` for the TCP connection, then `start` for the sensor stream.
- Service `fd()` and `timer_fd()` from the same event loop using
  `on_readable` and `on_timer`. Pass `tase::io::mono_now()` from
  `io/net.hpp` for timestamps. Timer events handle ACK pacing, the first
  frame deadline and bounded retries of the sensor stream command.
- Consume `frames()` in order and copy anything needed before `drain()`.
  The receiver retains up to 512 frames between drains. Each frame keeps
  wire bytes, the host parse ordinal, arrival times and SI values in
  `wrench` ordered as Fx, Fy, Fz, Mx, My, Mz.
- Inspect the fault result before using any sample. A rejected nonfinite
  sample remains available as evidence. Its bytes may span multiple reads,
  so `fault_chunk()` alone may contain only the last fragment.
  `fresh(now_ns, limit_ns)` checks the latest valid frame against a
  caller-supplied maximum age using kernel arrival time where available,
  otherwise host receive time. Neither time measures sensor acquisition.
- End acquisition with `stop()`. This closes the sensor connection only.

## Tare and reference point

[The wrench transform](../src/sensors/kwr_wrench.hpp) takes the six SI
values measured as the stationary unloaded reference in sensor axes.
Set `tare_gravity_tcp` to the gravity unit vector in TCP axes at that pose.
Set `tcp_from_sensor` to the sensor-to-tool rotation and
`sensor_to_tcp_m` to the vector from the sensor origin to the TCP in tool axes.
The signed mass and first moment must use the sensor's force sign convention.
Default zero mass and first moment disable gravity correction.

`at_tcp(frame, base_from_tcp)` subtracts tare and the change in gravity load,
rotates forces and moments into base axes, then shifts the moment to the TCP
by subtracting the cross product of the displacement and force.
Use the tool orientation associated with the sample.
The receiver handles framing and timing. It does not enforce application
force limits or supply replacement measurements when data are missing.

## Keep the original bytes

Include `kwr_record.hpp` and register the two [TLOG streams](recording.md) before acquisition.
For each received batch, push `tase::io::rawRecord(frame)` once per frame before calling `drain()`.
On a fault, also push `tase::io::faultRecord(client)` when the fault chunk has a nonzero length.
Check the writer counters after close. An unavailable filtered value has no valid bit.
