import json
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory


def run(*args, ok=True):
    result = subprocess.run([sys.argv[1], *args], capture_output=True, text=True, timeout=10)
    assert result.returncode == (0 if ok else 1), (args, result.stdout, result.stderr)
    if ok:
        return json.loads(result.stdout)


with TemporaryDirectory() as workspace:
    root = Path(workspace)
    eight = root / 'eight'
    info = run('run', '--scenario', 'examples/eight.json', '--out', eight)
    assert info['scope'] == 'offline_model' and info['ticks'] == info['synthetic_kwr_frames']
    assert not info['collision_checked']
    assert run('replay', eight)['max_request_error_rad_s'] == 0
    run('run', '--scenario', 'examples/eight.json', '--out', eight, ok=False)
    log = eight / 'samples.jsonl'
    lines = log.read_text().splitlines(keepends=True)
    assert len(lines) == info['ticks']
    xy = [json.loads(row)['tcp_m_rad'][:2] for row in lines]
    assert max(abs(xy[0][i]-xy[-1][i]) for i in range(2)) < 1e-7
    for axis, span in zip(zip(*xy), [0.06, 0.03]):
        assert abs(max(axis)-min(axis)-span) < 0.0002
    altered = json.loads(lines[40])
    altered['request_qd_rad_s'][2] += 1
    for broken in (lines[:-1], lines[:40]+lines[41:], lines+['{'],
                   lines[:40]+[json.dumps(altered)+'\n']+lines[41:]):
        log.write_text(''.join(broken))
        run('replay', eight, ok=False)
    log.write_text(''.join(lines))
    events = eight / 'run.jsonl'
    events.write_text(events.read_text().splitlines()[0]+'\n')
    run('replay', eight, ok=False)
    cfg = 'examples/joints.json'
    run('goto', '--scenario', cfg, '--out', root/'a')
    assert run('replay', root/'a')['match']
    mark = run('mark', 'demo', '--snapshot', root/'a'/'snapshot.json', '--out', root/'b')
    assert mark['name'] == 'demo'
    run('goto', '--scenario', cfg, '--mark', root/'b'/'mark.json', '--out', root/'c')
    assert run('replay', root/'c')['match']
    home = run('home', '--scenario', cfg, '--out', root/'home')
    assert home['home']['inside_joint_tolerance']
    assert run('replay', root/'home')['match']
    run('run', '--io', cfg, '--out', root/'wrong', ok=False)
    run('record', '--io', 'config/io.example.json', '--out', root/'blank', ok=False)
    run('goto', '--scenario', cfg, '--meshes', root/'missing', '--out', root/'d', ok=False)
    invalid = root/'bad.json'
    invalid.write_text('{"path":"eight","path":"joints"}')
    run('run', '--scenario', invalid, '--out', root/'bad', ok=False)
