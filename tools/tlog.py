#!/usr/bin/env python3
"""Reader/writer for ``.tlog`` binary streams (format: src/recording/log/tlog.hpp).

    rec = tlog.load('run/kwr.tlog')
    t = tlog.open_tlog('run/kwr.tlog')
    rec['wrench'][:, :2]

The header JSON carries every field's name, ctype, shape, unit and byte offset,
so the numpy dtype is derived from the file itself (schema evolution safe).
Torn tails: whole records only, then truncate at the first ``_seq != index``.
"""
from __future__ import annotations

import json
import os
import struct
import sys
import time
from pathlib import Path

import numpy as np

MAGIC = b"TASETLOG"
VERSION = 1
DATA_ALIGN = 64

_CTYPES = {"f64": "<f8", "f32": "<f4", "i64": "<i8", "u64": "<u8", "i32": "<i4", "u32": "<u4",
           "i16": "<i2", "u16": "<u2", "i8": "i1", "u8": "u1"}


class TlogError(ValueError):
    pass


def dtype_from_header(header: dict) -> np.dtype:
    names, formats, offsets = [], [], []
    for f in header["fields"]:
        shape = tuple(f["shape"])
        if f["ctype"] == "char":
            fmt = f"S{shape[0] if shape else 1}"
        else:
            base = _CTYPES[f["ctype"]]
            fmt = (base, shape) if shape else base
        names.append(f["name"])
        formats.append(fmt)
        offsets.append(f["offset"])
    dt = np.dtype({"names": names, "formats": formats, "offsets": offsets, "itemsize": header["record_size"]})
    if dt.itemsize != header["record_size"]:
        raise TlogError("record_size mismatch")
    return dt


def read_header(path) -> tuple[dict, int]:
    with open(path, "rb") as f:
        pre = f.read(16)
        if len(pre) < 16 or pre[:8] != MAGIC:
            raise TlogError(f"{path}: not a .tlog file")
        version, length = struct.unpack("<II", pre[8:16])
        if version != VERSION:
            raise TlogError(f"{path}: unsupported version {version}")
        if length > os.fstat(f.fileno()).st_size - 16:
            raise TlogError(f"{path}: truncated header")
        text = f.read(length)
        if len(text) != length:
            raise TlogError(f"{path}: truncated header")
    header = json.loads(text.decode("utf-8"))
    if header.get("byte_order") != "little":
        raise TlogError("only little-endian files are supported")
    return header, 16 + length


class Tlog:
    def __init__(self, path, validate: bool = True):
        self.path = Path(path)
        self.header, self.data_offset = read_header(self.path)
        self.dtype = dtype_from_header(self.header)
        size = self.path.stat().st_size
        body = max(0, size - self.data_offset)
        rs = self.header["record_size"]
        self.full_records = body // rs
        self.torn_bytes = body % rs
        if self.full_records:
            mm = np.memmap(self.path, dtype=self.dtype, mode="r", offset=self.data_offset,
                           shape=(self.full_records,))
        else:
            mm = np.zeros(0, dtype=self.dtype)
        n = self.full_records
        if validate and n:
            bad = np.flatnonzero(mm["_seq"] != np.arange(n, dtype=np.uint64))
            if bad.size:
                n = int(bad[0])
        self.valid_records = n
        self.records = mm[:n]
        self.drops = int(self.records["_drops"][-1]) if n else 0

    @property
    def stream(self) -> str:
        return self.header["stream"]

    def summary(self) -> dict:
        return {"path": str(self.path), "stream": self.stream, "record": self.header["record"],
                "record_size": self.header["record_size"], "full_records": self.full_records,
                "valid_records": self.valid_records, "torn_bytes": self.torn_bytes,
                "invalid_tail_records": self.full_records - self.valid_records,
                "ring_drops_at_last_record": self.drops}


def open_tlog(path, validate: bool = True) -> Tlog:
    return Tlog(path, validate)


def load(path, validate: bool = True) -> np.ndarray:
    return Tlog(path, validate).records


def empty(schema: dict, n: int) -> np.ndarray:
    """Zeroed record array for a schema (writers fill explicit NaN/-1 for absent)."""
    return np.zeros(n, dtype=dtype_from_header(schema))


def header_text(schema: dict, meta: dict | None = None) -> bytes:
    h = {"created_monotonic_ns": time.monotonic_ns(), "created_realtime_ns": time.time_ns()}
    h.update({key: value for key, value in schema.items() if key not in h and key != "meta"})
    if meta is not None:
        h["meta"] = meta
    body = json.dumps(h, separators=(",", ":"), allow_nan=False).encode("utf-8")
    total = 16 + len(body) + 1
    padded = (total + DATA_ALIGN - 1) // DATA_ALIGN * DATA_ALIGN
    return body + b" " * (padded - total) + b"\n"


def write_tlog(path, schema: dict, records: np.ndarray, meta: dict | None = None) -> int:
    """Offline writer (converters/tests). Stamps _seq; returns bytes written."""
    dt = dtype_from_header(schema)
    if records.dtype != dt:
        raise TlogError("records dtype differs from schema")
    records = np.array(records, copy=True, order="C")
    records["_seq"] = np.arange(len(records), dtype=np.uint64)
    head = header_text(schema, meta)
    tmp = Path(str(path) + ".tmp")
    with open(tmp, "wb") as f:
        f.write(MAGIC + struct.pack("<II", VERSION, len(head)))
        f.write(head)
        f.write(records.tobytes())
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    return Path(path).stat().st_size


def text(field) -> np.ndarray:
    """Decode a char[] field array to Python str objects."""
    return np.char.decode(np.asarray(field), "utf-8", "replace")


def main(argv=None) -> int:
    import argparse
    p = argparse.ArgumentParser(description="Summarise .tlog files")
    p.add_argument("files", nargs="+")
    p.add_argument("--fields", action="store_true", help="print the schema fields")
    a = p.parse_args(argv)
    for name in a.files:
        t = open_tlog(name)
        print(json.dumps(t.summary()))
        if a.fields:
            for f in t.header["fields"]:
                print(f"  {f['offset']:5d} {f['name']:<34} {f['ctype']:<4} {str(f['shape']):<8} {f['unit']:<10} {f['doc']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
