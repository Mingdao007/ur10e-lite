# Reading and recording KWR streams

The native logger writes one little-endian file per stream, with the schema embedded in its header.
It works without a robot or a sensor.
Build the project and run the two tests from the repository root to get a small synthetic dataset.

```sh
ctest --test-dir build -R '^tlog_' --output-on-failure
python3 tools/tlog.py --fields build/src/recording/samples/kwr.tlog
```

| File | Payload | What to check |
|---|---|---|
| `kwr.tlog` | One parsed sample per row | `sequence` tracks parsed samples. Several samples may share a receive chunk. |
| `kwr_fault.tlog` | Receive chunk in which a source fault was detected | Inspect only `bytes[:length]`. This stream contains no guarantee of data before or after that chunk. |
| `events.tlog` | Optional phase, drop and close events | Kind 3 gives the cumulative ring drops for a stream. Kind 7 records the count observed at close. |

## Read in Python

```python
from tools import tlog

data = tlog.open_tlog("build/src/recording/samples/kwr.tlog")
print(data.summary())
samples = data.records
print(samples["wrench"][:3])  # force in N, torque in N·m
has_wire = (samples["flags"] & (1 << 2)) != 0
print(samples["wire"][has_wire][:1])
```

The reader uses NumPy to memory-map the records.
Use `kKwrTimeKnown` (bit 0) to check timestamps, `kKwrVendorValid` (bit 1) for the filtered wrench and `kKwrWireValid` (bit 2) for the exact 28 input bytes.
The CTest fixture uses synthetic byte patterns for a round-trip check.
A sequence assigned by the parser cannot establish that every physical measurement reached the host.

## Write in C++

Link `ur_log` and include `log/tlog.hpp`.
Use a new directory per run because opening a stream truncates the file with the same name.

```cpp
using namespace tase::log;
TlogWriter writer(output_directory);
auto* samples = writer.add_stream<KwrRecord>(1024, R"({"synthetic":true})");
if (!samples || !writer.start()) throw std::runtime_error("cannot open stream");
KwrRecord row{};
row.sequence = 0;
samples->push(row);
writer.stop();
bool complete = samples->drops() == 0 && samples->write_errors() == 0
             && samples->written() == 1;
```

Set up all streams before starting the writer.
Give each stream one producer. A full ring returns `false` from `push` and counts a drop.
Stop the producers before calling `stop()` so the writer can drain the rings and close the files.
Check final drop and I/O error counters before treating a run as complete.

## Interpret partial files

Each stored record starts with a 16-byte prefix containing the file ordinal `_seq` and the cumulative drop count `_drops` at enqueue time.
The readers ignore a partial final record and stop at the first ordinal mismatch.
These checks cannot detect arbitrary payload corruption.
A drop after the last enqueued row will not appear in that row's prefix.
Check the final counters in the process that recorded the data.

## File layout and additional streams

The first 16 bytes hold eight magic bytes (`TASETLOG`), a 32-bit format version and a 32-bit padded header length.
The JSON header ends at a 64-byte boundary.
Each fixed-width record occupies `record_size` bytes including the prefix.
The format signature, stream names and field layouts preserve compatibility with existing sensor logs.

To add a stream, declare a field list and derive both its C++ type and its embedded schema from that list.

```cpp
namespace tase::log {
#define JOINT_FIELDS(S, A, M) \
    S(std::int64_t, t_ns, "ns", "Host monotonic time") \
    A(double, q, 6, "rad", "Measured joints")
TASE_LOG_RECORD(JointRecord, "joints", 1, JOINT_FIELDS)
#undef JOINT_FIELDS
}
```

Declare wide fields first and pad explicitly to an eight-byte boundary.
The generated static assertions reject implicit padding.
Register `writer.add_stream<JointRecord>(capacity)` before `start()`.
Capacity rounds up to a power of two with at least two slots per stream.
The producer does no file I/O. The writer thread drains preallocated buffers, calls `fdatasync` periodically, and synchronizes again at close.
Keep the writer alive until all producer threads have stopped.
