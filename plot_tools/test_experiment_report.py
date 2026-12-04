"""Error definitions, event alignment and actual video decoding; no ROS."""
import csv
import json

import matplotlib
matplotlib.use('Agg')
import numpy as np
import pytest

from experiment_report import Experiment, Dashboard, polyline_distance, read_csv, save_video
from types import SimpleNamespace


@pytest.fixture
def recording(tmp_path):
    path = tmp_path/'sta_fixture.csv'
    fields = ('sim_time', 'elapsed', 'xd', 'yd', 'theta_d', 'x', 'y', 'theta',
              'v_ref', 'omega_ref', 'v_cmd', 'omega_cmd', 'v_measured', 'omega_measured', 'sigma1')
    with path.open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fields); writer.writeheader()
        for t in (0., .4, 1.2, 2.):
            writer.writerow(dict(sim_time=102+t, elapsed=t, xd=t+.3, yd=.4,
                theta_d=np.pi-.05, x=t, y=0., theta=-np.pi+.05,
                v_ref=.1, omega_ref=.2, v_cmd=.08, omega_cmd=.15,
                v_measured=.06, omega_measured=.1, sigma1='' if t == .4 else .01))
    path.with_name('approach_fixture.csv').write_text('sim_time,elapsed,x,y,theta\n100,0,-.5,-.5,0\n101,1,0,0,0\n')
    path.with_suffix('.status.json').write_text(json.dumps(dict(completed=True, tracking_error_events=[dict(
        reason='tracking_deviation', started_elapsed=.4, ended_elapsed=1.2,
        first_entry_elapsed=1., recovered=True, recovery_seconds=.8,
        first_entry_seconds=.6, rejoined_reference_pose=[1.5, .4, 0.])], recovery_events=[])))
    return path


def test_errors_units_heading_wrap_and_event_time_alignment(recording):
    run = Experiment(recording)
    assert run.offset == 2.
    assert run.initial == (-.5, -.5)
    assert run.signals['x_error'] == pytest.approx([.3]*4)
    assert run.signals['y_error'] == pytest.approx([.4]*4)
    assert run.signals['position_error'] == pytest.approx([.5]*4)
    assert run.signals['heading_error'] == pytest.approx([-.1]*4)
    assert run.signals['v_reference_error'] == pytest.approx([.04]*4)
    assert run.signals['v_command_error'] == pytest.approx([.02]*4)
    event = run.events[0]
    assert event['start'] == pytest.approx(2.4)
    assert event['entry'] == pytest.approx(3.)
    assert event['end'] == pytest.approx(3.2)
    assert event['departure'] == (.4, 0.)
    assert event['recovery'] == (1.2, 0.)
    assert np.isnan(run.data['sigma1'][1])


def test_polyline_projection_includes_segment_interiors_and_endpoints():
    result = polyline_distance(np.array([.5, 2., -.5]), np.array([.3, 0., 0.]),
                               (np.array([0., 1.]), np.array([0., 0.])))
    assert result == pytest.approx([.3, 1., .5])


def test_live_reader_drops_partial_rows_and_does_not_invent_recovery(recording):
    recording.with_suffix('.status.json').unlink()
    with recording.open('a') as handle:
        handle.write('103,unfinished')
    assert len(read_csv(recording, live=True)['elapsed']) == 4
    assert Experiment(recording, live=True).events == []


def test_live_capture_end_is_provisional_until_final_status(recording):
    recording.with_suffix('.status.json').unlink()
    with recording.open() as handle:
        rows = list(csv.DictReader(handle))
    for row, flag in zip(rows, (0, 1, 1, 0)):
        row['tracking_deviation'] = flag
    with recording.open('w', newline='') as handle:
        writer = csv.DictWriter(handle, list(rows[0])); writer.writeheader(); writer.writerows(rows)
    run = Experiment(recording)
    assert len(run.events) == 1
    assert not run.events[0]['recovered'] and run.events[0]['end'] is None
    assert run.events[0]['provisional_end'] == 4.


def test_opening_old_run_does_not_restore_deleted_results(recording, tmp_path, monkeypatch):
    from experiment_report import observe
    import export_results
    def unexpected_export(*args, **kwargs):
        pytest.fail('An already closed historical run must not be auto-exported')
    monkeypatch.setattr(export_results, 'queue_export', unexpected_export)
    output = tmp_path/'deleted_plots'
    args = SimpleNamespace(csv=recording, results_directory=tmp_path, output=output,
        headless=True, once=True, video=True, no_auto_export=False, fps=10., speed=1., refresh=.01)
    observe(args)
    assert not output.exists()


def test_video_reveals_events_in_order_and_exports_decodable_frames(recording, tmp_path):
    cv2 = pytest.importorskip('cv2')
    import matplotlib.pyplot as plt
    run = Experiment(recording)
    board = Dashboard(run)
    board.update(1.)
    assert not any('deviation detected' in a.get_label() for a in board.marker_artists if a.get_visible())
    board.update(2.5)
    assert any('D1: deviation detected' == a.get_label() for a in board.marker_artists if a.get_visible())
    assert not any('R1: confirmed recovery' == a.get_label() for a in board.marker_artists if a.get_visible())
    plt.close(board.fig)
    save_video(run, tmp_path, fps=1., speed=1.)
    info = json.loads((tmp_path/'video.json').read_text())
    assert info['frames'] == 5 and info['playback_speed'] == 1.
    cap = cv2.VideoCapture(str(tmp_path/'experiment_replay.mp4'))
    decoded = 0
    while cap.read()[0]:
        decoded += 1
    cap.release()
    assert decoded == 5
