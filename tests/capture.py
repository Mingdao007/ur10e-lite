import json
import socket
import struct
import subprocess
import sys
import tempfile
from pathlib import Path


def packet(tag, data):
    return struct.pack(">Hc", len(data) + 3, tag) + data


def expect(peer, tag, data=b""):
    message = packet(tag, data)
    received = bytearray()
    while len(received) < len(message):
        chunk = peer.recv(len(message) - len(received))
        assert chunk
        received.extend(chunk)
    assert received == message


def frame(i):
    return packet(b"U", struct.pack(">B19d", 1, 10 + i / 125, *range(i, i + 18)))


def attempt(mode, root, complete):
    with socket.socket() as server:
        server.bind(("127.0.0.1", 0))
        server.listen()
        server.settimeout(5)
        cfg = root / "io.json"
        out = root / (mode if complete else "short")
        cfg.write_text(json.dumps(dict(host="127.0.0.1", port=server.getsockname()[1],
                                       frequency_hz=125, count=2)))
        args = [sys.argv[1], mode, "--io", cfg, "--out", out]
        with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as p:
            with server.accept()[0] as peer:
                peer.settimeout(5)
                expect(peer, b"V", b"\x00\x02")
                peer.sendall(packet(b"V", b"\x01"))
                expect(peer, b"v")
                peer.sendall(packet(b"v", struct.pack(">4I", 5, 0, 0, 0)))
                expect(peer, b"O", struct.pack(">d", 125) + b"timestamp,actual_q,actual_qd,actual_TCP_pose")
                peer.sendall(packet(b"O", b"\x01DOUBLE,VECTOR6D,VECTOR6D,VECTOR6D"))
                expect(peer, b"S")
                peer.sendall(packet(b"S", b"\x01") + frame(0) + frame(1)[:13])
                if complete:
                    peer.sendall(frame(1)[13:])
                peer.shutdown(socket.SHUT_WR)
                assert peer.recv(1) == b""
            stdout, stderr = p.communicate(timeout=5)
            assert (p.returncode == 0) == complete, (stdout, stderr)
        rows = list(map(json.loads, (out / "samples.jsonl").read_text().splitlines()))
        assert len(rows) == (2 if complete else 1)
        for i, row in enumerate(rows):
            assert row["tick"] == i and row["t"] == 10 + i / 125
            assert row["issued"] is False and row["scope"] == "rtde_capture"
            assert row["actual_q_rad"] == list(range(i, i + 6))
            assert row["actual_qd_rad_s"] == list(range(i + 6, i + 12))
            assert row["tcp_m_rad"] == list(range(i + 12, i + 18))
            assert row["host_rx_ns"] > 0
        events = list(map(json.loads, (out / "run.jsonl").read_text().splitlines()))
        assert [e["event"] for e in events] == (["start", "end"] if complete else ["start"])
        assert events[0]["mode"] == mode
        snapshot = out / "snapshot.json"
        assert snapshot.exists() == complete
        if complete:
            assert json.loads(snapshot.read_text()) == rows[-1]


with tempfile.TemporaryDirectory() as directory:
    attempt("record", Path(directory), True)
    attempt("teach", Path(directory), True)
    attempt("record", Path(directory), False)
