"""Numerical checks for the separate plotting tool; no controller imports."""
import csv
import importlib.util
from pathlib import Path

import numpy as np
import pytest

spec = importlib.util.spec_from_file_location('tracking_plot_tool', Path(__file__).with_name('plot_tracking.py'))
plot = importlib.util.module_from_spec(spec)
spec.loader.exec_module(plot)


def test_rms_irregular_samples_and_fractional_left_boundary():
    t = np.array([0.0, 0.6, 1.4, 2.0])
    times, rms = plot.moving_rms(t, np.array([0.0, 1.0, 1.0, 0.0]))
    assert times.tolist() == [1.4, 2.0]
    # At 1.4: 0.2 seconds of a ramp from squared value 2/3 to 1, then 0.8 at 1.
    assert rms[0] == pytest.approx(np.sqrt(0.2 * (2 / 3 + 1) / 2 + 0.8))
    # At 2.0: 0.4 seconds at 1 plus a 0.6-second triangle.
    assert rms[1] == pytest.approx(np.sqrt(0.4 + 0.3))
    _, constant = plot.moving_rms(t, np.full(4, -3.0))
    assert constant == pytest.approx([3, 3])


def test_rms_short_run_has_no_padded_results():
    times, rms = plot.moving_rms([0.0, 0.1, 0.2], [5.0, 5.0, 5.0])
    assert len(times) == len(rms) == 0


def fixture_csv(path):
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=plot.FIELDS)
        writer.writeheader()
        for t in (0.0, 0.4, 1.2, 2.0):
            writer.writerow(dict(elapsed=t, xd=t + 0.3, yd=0.4,
                                 theta_d=np.pi - 0.05, x=t, y=0.0, theta=-np.pi + 0.05,
                                 v_ref=1, omega_ref=0, v_cmd=1, omega_cmd=0,
                                 v_measured=1, omega_measured=0))


def test_report_metrics_distance_heading_wrap_and_exports(tmp_path):
    import matplotlib
    matplotlib.use('Agg')
    path = tmp_path / 'fixture.csv'
    fixture_csv(path)
    summary = plot.save_report(path, tmp_path / 'report')
    assert summary['odometry_distance_m'] == pytest.approx(2.0)
    assert summary['position_rmse_m'] == pytest.approx(0.5)
    assert summary['whole_run_rms']['etheta'] == pytest.approx(0.1)
    assert len(list((tmp_path / 'report').glob('*.png'))) == 8
    assert (tmp_path / 'report/evaluation.pdf').read_bytes().startswith(b'%PDF')
    assert 'no independent ground truth' in summary['measurement_source'].lower()


def test_live_reader_ignores_unfinished_row(tmp_path):
    path = tmp_path / 'fixture.csv'
    fixture_csv(path)
    with path.open('a') as stream:
        stream.write('3.0,unfinished')
    assert len(plot.read_tracking(path, live=True)['elapsed']) == 4
    with pytest.raises((ValueError, TypeError)):
        plot.read_tracking(path)


def test_package_output_is_rejected():
    with pytest.raises(ValueError, match='outside the controller package'):
        plot.prepare_output(plot.WORKSPACE / 'src/STA_controller/plots')


def test_fixed_reference_exists_before_tracking_and_does_not_follow_initial_pose():
    metadata = {'parameters': dict(trajectory_amplitude_x=.5, trajectory_amplitude_y=.5,
                                  trajectory_frequency=.08),
                'fixed_start_pose': [.5, 0., np.pi/2]}
    x, y = plot.full_reference(None, metadata)
    assert x[0] == pytest.approx(.5) and y[0] == pytest.approx(0.)
    assert np.max(x) <= .5 and np.min(x) >= -.5
    assert np.max(y) == pytest.approx(.5, abs=1e-5)


def test_approach_file_is_read_without_tracking_samples(tmp_path):
    tracking = tmp_path / 'sta_test.csv'
    fixture_csv(tracking)
    approach = plot.approach_path(tracking)
    approach.write_text('sim_time,elapsed,x,y,theta\n100,0,0,0,0\n101,1,.1,0,0\n102,2,.2')
    data = plot.read_approach(tracking, live=True)
    assert len(data['elapsed']) == 2
    assert plot.cumulative_distance(data['x'], data['y'])[-1] == pytest.approx(.1)
    assert plot.approach_path(tmp_path / 'tracking.csv') == tmp_path / 'approach_tracking.csv'
