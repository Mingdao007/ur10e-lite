#!/usr/bin/env python3
"""ctest: numpy reader against files written by tlog_test (C++)."""
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import tlog  # noqa: E402

d = Path(sys.argv[1])
fails = []


def check(cond, what):
    if not cond:
        fails.append(what)
        print("FAIL", what)


raw = tlog.open_tlog(d / "kwr.tlog")
kwr = raw.records
check(len(kwr) == 1024 and raw.header["meta"]["synthetic"], "native header and count")
check(np.array_equal(kwr["wire"], (kwr["sequence"][:, None] + np.arange(28)).astype(np.uint8)),
      "exact wire bytes")
fault = tlog.load(d / "kwr_fault.tlog")
check(len(fault) == 1 and fault[0]["length"] == 8192, "fault chunk")
check(list(fault[0]["bytes"][[0, -1]]) == [0x7c, 0x4e], "fault bytes")
check(np.array_equal(kwr["sequence"], np.arange(len(kwr))), "kwr sequence")
check(kwr["raw_kg"].dtype == np.dtype("<f4") and np.all(np.isnan(kwr["vendor_wrench"][:, 0])), "kwr float32/NaN")
check(np.array_equal(kwr["wrench"], kwr["raw_kg"].astype(np.float64) * 9.80665), "kwr wrench")

ev = tlog.load(d / "events.tlog")
txt = tlog.text(ev["text"])
check(txt[0] == "tlog_test start", "first event text")
queue = tlog.load(d / "backlog" / "events.tlog")
drop_ev = queue[queue["kind"] == 3]
check(len(drop_ev) >= 1 and tlog.text(drop_ev["text"])[0] == "kwr", "ring-drop event logged")
close_ev = ev[ev["kind"] == 7]
check(len(close_ev) == 3 and close_ev["b"][0] == raw.valid_records, "stream-close events with counts")

try:
    tlog.open_tlog(d / "bad-version.tlog.bin")
    check(False, "unsupported version must fail")
except tlog.TlogError:
    pass

torn = tlog.open_tlog(d / "torn.tlog.bin")
check(torn.valid_records == raw.valid_records - 1 and torn.torn_bytes > 0, "torn tail ignored")
zero = tlog.open_tlog(d / "zerotail.tlog.bin")
check(zero.valid_records == raw.valid_records and zero.full_records == raw.valid_records + 2, "zero tail cut")

with tempfile.TemporaryDirectory() as tmp:
    schema, _ = tlog.read_header(d / "events.tlog")
    a = tlog.empty(schema, 3)
    a["t_ns"] = [1, 2, 3]
    a["text"] = [b"a", b"bb", b"ccc"]
    tlog.write_tlog(Path(tmp) / "events.tlog", schema, a, meta={"k": 1})
    b = tlog.open_tlog(Path(tmp) / "events.tlog")
    check(b.data_offset % 64 == 0 and list(tlog.text(b.records["text"])) == ["a", "bb", "ccc"], "python writer round trip")

print(f"python reader: {len(kwr)} kwr, {len(ev)} events; " + ("FAIL" if fails else "OK"))
sys.exit(1 if fails else 0)
