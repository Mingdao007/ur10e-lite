# Passive recording and teaching

The CLI only reads RTDE outputs. The `teach` label identifies a demonstration already underway. The command never enters Freedrive, loads a program, requests a velocity or changes a controller input. Both modes subscribe to the same four outputs.

## Try it without hardware

Run the loopback test from the repository root after building.

```sh
python3 tests/capture.py ./build/ur
```

The test creates its own temporary configuration and an ephemeral server on the loopback interface. It checks the exact subscription and every outbound packet. It also exercises a stream that ends partway through its final frame.

## Record from an explicitly configured source

Copy [the template](../config/io.example.json) outside the repository. Set `host` to your RTDE server's IPv4 address and use a new output directory for each capture. The blank host in the template is intentional. The example requests 125 frames at 125 Hz. Elapsed time depends on the frames actually received.

```sh
./build/ur record --io ../local-io.json --out ../recording
./build/ur teach --io ../local-io.json --out ../demonstration
```

## Interpret the data

- `run.jsonl` records the requested frequency and frame count. A complete run adds an end event with the captured frame count.

- `samples.jsonl` contains one observation per line with `scope=rtde_capture` and `issued=false`. No synthetic controller requests are attached.
- `tick` starts at zero and counts received frames. `t` is the controller's RTDE timestamp in seconds. Use its differences to assess sampling intervals.
- `host_rx_ns` is on the host monotonic clock. `kernel_timestamp` signals use of a kernel receive timestamp. Several frames can share a host stamp. Do not subtract the two clocks directly.
- `actual_q_rad` and `actual_qd_rad_s` contain six joint angles and velocities. `tcp_m_rad` contains the reported TCP position in metres and rotation vector in radians.
- `snapshot.json` contains the final observation after reaching the requested count. An early disconnect can leave a partial sample file without a completed snapshot.

Keep real captures private if they contain site-specific positions.
