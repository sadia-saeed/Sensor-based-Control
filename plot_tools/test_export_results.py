"""Exports survive caller exit, recover deleted artifacts, and expose failures."""
import json
import os
from pathlib import Path
import subprocess
import sys
import time

import pytest

from test_experiment_report import recording
from export_results import export_run, export_is_complete, read_json


def test_full_export_recovers_deleted_pngs_and_public_video(recording, tmp_path, monkeypatch):
    monkeypatch.setattr(os, 'nice', lambda value: 0)
    output = tmp_path/'plots'/'run'/'complete_report'
    public = tmp_path/'videos'/'run.mp4'
    state = export_run(recording, output, public, fps=1., speed=4.)
    assert state['state'] == 'complete' and state['png_count'] > 20
    assert public.is_file() and public.read_bytes() == (output/'experiment_replay.mp4').read_bytes()
    assert (tmp_path/'plots'/'latest').resolve() == output
    assert (tmp_path/'videos'/'latest.mp4').resolve() == public
    assert export_is_complete(recording, output)
    (output/'01_trajectory_all_events.png').unlink()
    public.unlink()
    assert not export_is_complete(recording, output)
    restored = export_run(recording, output, public, fps=1., speed=4.)
    assert restored['state'] == 'complete' and export_is_complete(recording, output)
    assert (output/'01_trajectory_all_events.png').is_file() and public.is_file()


def test_independent_worker_finishes_after_queuing_process_exits(recording, tmp_path):
    output = tmp_path/'plots'/'detached'/'complete_report'
    public = tmp_path/'videos'/'detached.mp4'
    output.mkdir(parents=True)
    # A stale job may name a PID that has since been reused. The absence of
    # its file lock must allow recovery instead of waiting forever.
    (output/'export_status.json').write_text(json.dumps(dict(state='running', pid=os.getpid())))
    # The queuing process exits immediately. Its worker must still finish and
    # write validated PNG/video artifacts without any GUI or ROS process.
    code = ('import sys,json;sys.path.insert(0,sys.argv[1]);'
            'from export_results import queue_export;'
            'print(json.dumps(queue_export(sys.argv[2],sys.argv[3],sys.argv[4],fps=1.,speed=4.)))')
    parent = subprocess.run([sys.executable, '-c', code, str(Path(__file__).parent),
                             str(recording), str(output), str(public)], capture_output=True, text=True, check=True)
    queued = json.loads(parent.stdout)
    assert queued['state'] == 'queued'
    deadline = time.monotonic()+60
    while time.monotonic() < deadline:
        state = read_json(output/'export_status.json')
        if state.get('state') in ('complete', 'failed'):
            break
        time.sleep(.1)
    assert state['state'] == 'complete', (state, (output/'export.log').read_text())
    assert public.is_file() and (output/'01_trajectory_all_events.png').is_file()


def test_startup_failure_with_no_tracking_is_explicitly_skipped(tmp_path):
    source = tmp_path/'logs'/'sta_empty.csv';source.parent.mkdir()
    source.write_text('elapsed,x,y\n')
    source.with_suffix('.status.json').write_text(json.dumps(dict(completed=False, fault='No odometry')))
    state = export_run(source)
    assert state['state'] == 'skipped' and state['tracking_samples'] == 0
    assert 'Fewer than two tracking samples' in state['reason']
    assert not Path(state['public_video']).exists()


def test_malformed_recording_reports_export_failure(tmp_path):
    source = tmp_path/'logs'/'sta_bad.csv';source.parent.mkdir()
    source.write_text('elapsed,x,y\n0,0,0\n1,1,1\n')
    source.with_suffix('.status.json').write_text('{"completed": true}')
    with pytest.raises(KeyError):
        export_run(source)
    state = read_json(tmp_path/'plots'/'sta_bad'/'complete_report'/'export_status.json')
    assert state['state'] == 'failed' and 'KeyError' in state['error']
    assert not (tmp_path/'videos'/'latest.mp4').exists()
