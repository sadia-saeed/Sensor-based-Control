"""Focused, sequential Phase 3B Gazebo validation using the existing runner."""
import argparse
from copy import deepcopy
import hashlib
import json
from pathlib import Path
import random
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from .experiments import (WORKSPACE, PACKAGE_SOURCE, run_experiment, dump, read_csv,
                          controlled_scenarios, physics_checks, audit_run)
from .simulation_model import read_config, scenario, randomized_scenario, BASELINE_GAINS

OUTPUT = WORKSPACE/'results/phase3b'


def configuration():
    config = read_config(PACKAGE_SOURCE)
    profile = yaml.safe_load((PACKAGE_SOURCE/'config/phase3b.yaml').read_text())
    config['simulation'].update(profile['simulation'])
    config['nominal'].update(profile['nominal'])
    if config['simulation']['solver_type'] != 'world':
        raise ValueError('Phase 3B requires the direct solver')
    config['imu_uncertainty'] = profile['imu_uncertainty']
    config['random_seeds'] = profile['random_seeds']
    return config


def execute(definition, directory, config, resume):
    assert definition['gains'] == BASELINE_GAINS
    assert definition['physical']['odometry_mode'] == 'wheel_imu'
    assert definition['physical']['imu_enabled']
    return run_experiment(definition, directory, config, resume)


def tracking(config, resume):
    definitions = controlled_scenarios(config)
    for seed in config['random_seeds']:
        d = randomized_scenario(config, seed)
        rng = random.Random(seed+50000)
        d['physical'].update({key:rng.uniform(*bounds) for key,bounds in config['imu_uncertainty'].items()})
        definitions.append(d)
    dump(OUTPUT/'randomization_definitions.json', definitions)
    results = []
    for d in definitions:
        results.append(execute(d, OUTPUT/'randomization'/d['id'], config, resume))
        dump(OUTPUT/'randomization_summary.json', results)
    imu = [scenario(config, 'imu_degraded', 1100, {
        'imu_yaw_bias': .1, 'imu_yaw_drift_rate': .001, 'imu_gyro_bias': .002,
        'imu_yaw_noise': .01, 'imu_noise_tau': .2, 'imu_latency': .04,
        'imu_drop_probability': .03, 'imu_dropout_start': 35., 'imu_dropout_duration': .15}),
        scenario(config, 'imu_outage_watchdog', 1100, {
        'imu_dropout_start': 10., 'imu_dropout_duration': .4})]
    results = [execute(d, OUTPUT/'imu'/d['id'], config, resume) for d in imu]
    dump(OUTPUT/'imu_summary.json', results)


def blowers(config, resume):
    # Exact nominal OFF matching all sensor/physical parameters and seed.
    nominal = json.loads((OUTPUT/'randomization/nominal/metrics.json').read_text())
    results = [dict(nominal, id='nominal_off')]
    for force in (.5, 2., 3., 4.):
        d = scenario(config, f'force_{force:g}N', 1100, {'blower': {'enabled':True, 'force':force}})
        result = execute(d, OUTPUT/'blower'/d['id'], config, resume)
        results.append(result)
        dump(OUTPUT/'blower_summary.json', results)
        if result['result'] != 'completed':
            break
    d = scenario(config, 'low_friction_off', 1100, {'friction': .25})
    off = execute(d, OUTPUT/'blower'/d['id'], config, resume)
    results.append(off)
    if off['result'] != 'completed':
        dump(OUTPUT/'blower_summary.json', results)
        return
    for force in (2., 3.):
        d = scenario(config, f'low_friction_{force:g}N', 1100,
                     {'friction': .25, 'blower': {'enabled':True, 'force':force}})
        result = execute(d, OUTPUT/'blower'/d['id'], config, resume)
        results.append(result)
        dump(OUTPUT/'blower_summary.json', results)
        if result['result'] != 'completed':
            break
    dump(OUTPUT/'blower_summary.json', results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=('pilot','tracking','confirmation','blower','probes','report','all'), default='all')
    parser.add_argument('--resume', action='store_true')
    args = parser.parse_args()
    OUTPUT.mkdir(parents=True, exist_ok=True)
    config = configuration()
    if args.mode == 'pilot':
        d = scenario(config, 'rtf4_pilot', 1100); d['duration'] = 6.
        result = execute(d, OUTPUT/'rtf4_pilot', config, args.resume)
        if result['result'] != 'completed':
            raise RuntimeError('Acceleration pilot failed; choose a lower campaign rate before starting')
        return
    if args.mode in ('tracking','all'):
        tracking(config, args.resume)
    if args.mode in ('confirmation','all'):
        slower = deepcopy(config)
        slower['simulation']['real_time_factor'] = 2.
        failures = json.loads((OUTPUT/'randomization_summary.json').read_text())
        results = []
        for result in failures:
            if 'Unsafe control interval' not in result.get('failure_reason',''):
                continue
            metadata = json.loads((Path(result['run_directory'])/'scenario.json').read_text())
            d = {key:deepcopy(metadata[key]) for key in ('id','seed','physical','duration','gains','trajectory')}
            d['id'] += '_rtf2_confirmation'
            results.append(execute(d, OUTPUT/'confirmation'/d['id'], slower, args.resume))
        dump(OUTPUT/'confirmation_summary.json', results)
    if args.mode in ('blower','all'):
        blowers(config, args.resume)
    if args.mode in ('probes','all'):
        physics_checks(config, args.resume, OUTPUT/'physical_probes')
    if args.mode in ('report','all'):
        report(config)


def report(config):
    domain = json.loads((OUTPUT/'randomization_summary.json').read_text())
    imu = json.loads((OUTPUT/'imu_summary.json').read_text())
    confirmations = json.loads((OUTPUT/'confirmation_summary.json').read_text())
    blower = json.loads((OUTPUT/'blower_summary.json').read_text())
    probes = json.loads((OUTPUT/'physical_probes/physical_probe_summary.json').read_text())
    assert len(domain) == 20 and len(imu) == 2
    all_runs = domain+imu+confirmations+[r for r in blower if r['id'] != 'nominal_off']
    audits = []
    diagnostics = {}
    for result in all_runs:
        directory = Path(result['run_directory'])
        metadata = json.loads((directory/'scenario.json').read_text())
        assert metadata['physics']['solver_type'] == 'world'
        assert metadata['physical']['odometry_mode'] == 'wheel_imu'
        assert metadata['gains'] == BASELINE_GAINS
        assert ET.parse(directory/'world.world').findtext('world/physics/ode/solver/type') == 'world'
        audits.append(audit_run(directory))
        sensor = read_csv(directory/'imu.csv')
        valid = sensor['dropped'] == 0
        latency = sensor['delivery_time'][valid]-sensor['sim_time'][valid]
        imu_delay = metadata['physical'].get('imu_latency', 0)
        if imu_delay:
            assert np.min(latency) >= imu_delay-1e-8
        truth = read_csv(directory/'ground_truth.csv')
        theta = np.unwrap(truth['theta_world'])
        dt = np.diff(truth['sim_time'])
        middle = (theta[1:]+theta[:-1])/2
        lateral = (-np.diff(truth['x_world'])*np.sin(middle)+
                   np.diff(truth['y_world'])*np.cos(middle))/dt
        diagnostics[str(directory)] = {
            'imu_received':len(sensor), 'imu_dropped':int(np.sum(~valid)),
            'imu_latency_mean':float(np.mean(latency)), 'imu_latency_max':float(np.max(latency)),
            'body_lateral_velocity_rms':float(np.sqrt(np.mean(lateral*lateral))),
            'body_lateral_velocity_max':float(np.max(np.abs(lateral)))}
    dump(OUTPUT/'log_audits.json', audits)
    dump(OUTPUT/'sensor_and_slip_diagnostics.json', diagnostics)
    for result in blower:
        if not result.get('blower_requests'):
            continue
        off = next(r for r in blower if r['id'] == ('low_friction_off' if result['id'].startswith('low_') else 'nominal_off'))
        actual = read_csv(Path(result['run_directory'])/'aligned_tracking.csv')
        baseline = read_csv(Path(off['run_directory'])/'aligned_tracking.csv')
        offset = np.hypot(actual['x_true']-np.interp(actual['elapsed'],baseline['elapsed'],baseline['x_true']),
                          actual['y_true']-np.interp(actual['elapsed'],baseline['elapsed'],baseline['y_true']))
        during = (actual['elapsed']>=20)&(actual['elapsed']<25)
        result['matched_off_peak_offset_during_force'] = float(np.max(offset[during])) if np.any(during) else None
        result['matched_off_final_offset'] = float(offset[-1])
        result['significant_matched_displacement'] = bool(np.any(during) and np.max(offset[during])>.02)
        result['matched_off_recovery_seconds'] = None
        for index in np.where(actual['elapsed']>=25)[0]:
            mask = (actual['elapsed']>=actual['elapsed'][index])&(actual['elapsed']<=actual['elapsed'][index]+2)
            if actual['elapsed'][-1]>=actual['elapsed'][index]+2 and np.all(offset[mask]<=.02):
                result['matched_off_recovery_seconds'] = float(actual['elapsed'][index]-25)
                break
    dump(OUTPUT/'blower_summary.json', blower)
    old = json.loads((OUTPUT/'prechange_sha256.json').read_text())
    protected = {name:hashlib.sha256((PACKAGE_SOURCE/name).read_bytes()).hexdigest()==digest
                 for name,digest in old.items() if name not in (
                     'sta_controller/simulation_model.py','sta_controller/simulation_interfaces.py')}
    assert all(protected.values())
    tests = ET.parse(OUTPUT/'tests.xml').getroot()
    suites = [tests] if tests.tag == 'testsuite' else list(tests)
    counts = {k:sum(int(s.get(k,0)) for s in suites) for k in ('tests','errors','failures','skipped')}
    ros_xml = ET.parse(OUTPUT/'ros_tests.xml').getroot()
    ros_suites = [ros_xml] if ros_xml.tag == 'testsuite' else list(ros_xml)
    ros_counts = {k:sum(int(s.get(k,0)) for s in ros_suites) for k in ('tests','errors','failures','skipped')}
    verification = {'protected_files_unchanged':protected,'unit_tests':counts,
        'ros_transport_watchdog_tests':ros_counts,
        'tracking_runs':len(all_runs),'tracking_completed':sum(r['result']=='completed' for r in all_runs),
        'tracking_failed':sum(r['result']!='completed' for r in all_runs),
        'passing_log_audits':sum(a['passed'] for a in audits),
        'command_bound_violations':sum(not r.get('command_bounds_verified',False) for r in all_runs),
        'rate_violations':sum(r.get('rate_violations',0) for r in all_runs),
        'zero_commands_recorded':sum(r.get('zero_command_sent',False) for r in all_runs),
        'physical_stops_observed':sum(r.get('physical_stop_observed',False) for r in all_runs),
        'physical_probe_checks':probes['checks']}
    dump(OUTPUT/'verification.json',verification)
    def number(value):
        return 'not observed' if value is None else f'{value:.6f}'
    def table(results):
        lines = ['| Scenario | Result | Span s | True RMS m | Odom RMS m | Localization RMS m | Final drift m | Heading RMS rad | Sat % | Slew % |',
                 '|---|---|---:|---:|---:|---:|---:|---:|---:|---:|']
        for r in results:
            keys=('sim_seconds','true_position_rmse','estimated_position_rmse','localization_rmse',
                  'localization_final','true_heading_rmse','velocity_saturation_percent','rate_limiting_percent')
            lines.append('| '+r['id']+' | '+r['result']+' | '+' | '.join(number(r.get(k)) for k in keys)+' |')
        return '\n'.join(lines)
    completed = [r for r in domain if r['result']=='completed']
    nominal = next(r for r in domain if r['id']=='nominal')
    worst = max(domain,key=lambda r:r.get('true_position_rmse',0))
    most_oscillatory = max(domain,key=lambda r:r.get('oscillation_index',0))
    safe_forces = [json.loads((Path(r['run_directory'])/'scenario.json').read_text())['physical']['blower']['force']
                   for r in blower if r.get('blower_requests') and r['result']=='completed' and r.get('physical_stop_observed')]
    profile = (PACKAGE_SOURCE/'config/phase3b.yaml').read_text()
    untested = [name for name in ('force_0.5N','force_2N','force_3N','force_4N',
                'low_friction_2N','low_friction_3N') if not any(r['id']==name for r in blower)]
    source_hashes = {str(p.relative_to(PACKAGE_SOURCE)):hashlib.sha256(p.read_bytes()).hexdigest()
                     for p in (PACKAGE_SOURCE/'sta_controller').glob('*.py')}
    dump(OUTPUT/'final_source_hashes.json',source_hashes)
    lines = [f'''# Phase 3B — final focused simulation robustness validation

Workspace: {WORKSPACE}; package: {PACKAGE_SOURCE.relative_to(WORKSPACE)}.
Actual environment: ROS 2 Humble, Gazebo Classic 11.10.2, TurtleBot3 Burger.
All performance numbers below come from executed Gazebo runs, not analytical fixtures.
Raw results: results/phase3b; every trial has its own model, world, YAML, CSVs and metadata.
Earlier Phase 1–3 results and working YAML configurations were preserved.
Prechange source/configuration backup and hashes are in results/phase3b.

## Changes and estimator semantics

simulation_model.py: added ImuMeasurements, a deterministic sensor-error model.
simulation_interfaces.py: added IMU delivery queue, packet-loss logging and original timestamps.
phase3b.py: thin sequential campaign/report driver around the existing run_experiment.
config/phase3b.yaml: campaign-only overlay; it does not overwrite working defaults.
tests/test_simulation_model.py: bias/drift distinction, correlated noise, loss and validation checks.
No change to STA equations, gains, trajectory or original ROS controller calculations.
No new controller architecture, estimator fusion framework or dependency was added.

Yaw measurement = sensor orientation + constant bias + drift_rate*elapsed + correlated noise.
Noise is stationary Ornstein–Uhlenbeck error: a=exp(-dt/tau), n=a*n+sigma*sqrt(1-a*a)*N(0,1).
This represents correlated AHRS orientation uncertainty, not white gyro noise integrated twice.
The native relative-yaw initialization cancels a constant absolute orientation bias.
Residual yaw drift remains observable as changing orientation and affects heading integration.
Raw gyro bias is added only to the reported rate; native orientation-based odometry does not integrate it.
Thus a raw rate bias and residual orientation drift are deliberately distinct parameters.
The new ranges are uncalibrated hardware priors, not manufacturer measurements.
The simulated sensor plugin remains libgazebo_ros_imu_sensor.so, publishing sensor_msgs/Imu.
Its ideal orientation is degraded at the sensor interface before encoder/IMU odometry.
No P3D world position or attitude enters controller feedback or the encoder adapter.

Latency delays actual delivery; measurement timestamps are never replaced by delivery time.
Independent packet loss and a specified finite burst outage are supported and logged.
The adapter waits for IMU samples bracketing the joint timestamp, with a 50 ms maximum bracket.
Missing IMU data never falls back to simulator truth or wheel-only yaw.
The unchanged controller's stale-odometry stop is exercised by the deliberate long outage.
All sensor RNGs are reset per trial; mechanical scenarios use recorded fixed seeds.

## Campaign parameters

The physics solver is ODE world/direct in every generated trial, checked from saved world XML.
The 1 ms integration step is unchanged; only requested wall-clock acceleration is 4x.
A separate six-second pilot checked timing and stopping before the full campaign.
There is one Gazebo instance at a time, restarted with seed 24680 before each trial.
Control stays at 30 Hz; reference A=B=.5 m, w=.08 rad/s, full period 78.539816 s.
STA gains stay [.12,.01,.4,.03], delta1=.9, delta2=3; no optimization was performed.
All limits, torque settings and finite contact/slip parameters remain active.
Randomization uses twelve controlled scenarios plus eight seeded combined scenarios.
Mechanical ranges are copied from the existing domain_randomization.yaml without enlargement.
Mass/inertia scale .85–1.15; radius .97–1.03; separation .95–1.05.
Wheel friction .35–1; slip1 .0001–.004; slip2 .0001–.008; damping 15–60.
Torque .08–.25 N m; motor tau_v .04–.18 s, tau_w .05–.22 s.
Command latency 0–.08 s; odom delay 0–.10 s; encoder increment noise 0–.0015 rad.
Left/right encoder calibration factors .998–1.002; physical and drive geometry change together.
Independent inertia-shape errors were not tested; inertias scale with mass and geometry.

Exact campaign-only overlay:
```yaml
{profile.rstrip()}
```

## Nominal and degraded IMU results

{table([nominal]+imu)}

Degraded case: absolute bias .1 rad, residual drift .001 rad/s, gyro bias .002 rad/s.
Orientation sigma .01 rad, correlation tau .2 s, delivery latency .04 s, packet loss 3%.
It also includes a .15 s burst at sensor elapsed 35 s.
Outage/watchdog case removes .4 s of IMU measurements at sensor elapsed 10 s.
Outage time is measured from the first sensor sample, not from trajectory start.
The default nominal uses sigma=.003 rad, tau=.15 s and no added delay/loss/drift.
The earlier Phase 3 4.75 mm reference used IID yaw jitter, so its noise model differs.
Partial failed trajectories must not be ranked against completed full periods.

## Twenty-scenario domain randomization

{table(domain)}

Completed: {len(completed)}/20; failed: {20-len(completed)}.
Mean of completed-run true RMSE: {number(float(np.mean([r['true_position_rmse'] for r in completed])))} m.
Worst observed true RMSE: {number(worst['true_position_rmse'])} m ({worst['id']}, {worst['result']}).
Mean command-residual oscillation index: {np.mean([r['oscillation_index'] for r in domain]):.6f} /s;
maximum {most_oscillatory['oscillation_index']:.6f} /s in {most_oscillatory['id']} (normalized total variation, not a stability certificate).
Recorded accepted control dt spans {min(r['control_dt_min'] for r in domain):.6f}–{max(r['control_dt_max'] for r in domain):.6f} s; rejected intervals are described separately.
Failure cases are retained and not converted to zero-cost successes.
The existing runner's .5 m loss-of-tracking criterion was not retuned for this campaign.
Full physical/sensor/gain/trajectory definitions: results/phase3b/randomization_definitions.json.
No gain candidates were selected or tuned using these scenarios.

## Matched blower results

{table(blower)}

Forces are uncalibrated equivalent wrenches, not measured fan strengths.
The unchanged ApplyLinkWrench pipeline acts on burger::base_link in world coordinates.
Direction is +Y; body-COM offset is [0,0,.03] m; activation is tracking seconds 20–25.
OFF/ON pairs share physical parameters, sensor settings, gains and seed 1100.
Nominal OFF reuses the exact nominal full-period run, avoiding a redundant simulation.
Low-friction OFF is separately executed with mu=.25; its ON cases use the same mu.
Normal forces were attempted in order .5, 2, 3, 4 N, stopping after any unsuccessful case.
Low-friction forces were attempted in order 2, 3 N, with the same stop policy.
Higher forces beyond a stopped sequence remain untested, not implicitly safe.
Planned but unexecuted cases: {', '.join(untested) if untested else 'none'}.
Maximum completed force with observed stopping: {max(safe_forces,default=0):g} N, in simulation only.

| Blower case | Max true error during force m | Final localization m | True 2 cm return delay s | Peak ON–OFF displacement m | Significant displacement? | Matched OFF return delay s | Peak tilt rad | Peak lateral speed m/s |
|---|---:|---:|---:|---:|---|---:|---:|---:|''']
    for r in blower:
        if r.get('blower_requests'):
            lines.append('| '+r['id']+' | '+' | '.join([
                number(r.get('true_during_blower_max')),number(r.get('localization_final')),
                number(r.get('true_recovery_seconds')),number(r.get('matched_off_peak_offset_during_force')),
                str(r.get('significant_matched_displacement')),number(r.get('matched_off_recovery_seconds')),
                number(max(r['max_roll'],r['max_pitch'])),
                number(diagnostics[r['run_directory']]['body_lateral_velocity_max'])])+' |')
    lines.append('''
The 2 cm / 2 s continuous band is the existing recovery metric, not a new gain-selection target.
A zero return delay when no significant deviation occurred means staying in tolerance.
Recovery is claimed only if a measured displacement occurred and a subsequent return was observed.
Both absolute desired-path error and matched OFF/ON displacement are retained.
Peak tilt and lateral body speed use the full raw truth record, including shutdown.
For aborted trials, no post-force recovery is inferred from a partial record.

## Physical realism and verification
''')
    lines.append('| Physical probe | World Y displacement m | Motor 10–90% rise s |\n|---|---:|---:|')
    for r in probes['results']:
        lines.append(f"| {r['id']} | {number(r.get('displacement_y'))} | {number(r.get('motor_rise_10_90_seconds'))} |")
    lines.append('Scheduling confirmations at the original 2x requested wall-clock rate:\n'+table(confirmations))
    lines.append('These independent repeats retain physical parameters and do not replace failures in the 20-run table.\n')
    for key,value in probes['checks'].items():
        lines.append(f'- {key}: {value}.')
    lines.append(f'''
These checks rerun the existing seven physical probes using the direct solver and IMU mode.
Force probes use .8 N for .8 s, mu=.02 versus .8, mass scales 1 versus 1.15 and yaw 0 versus pi/2.
Motor probes request .18 m/s for 2 s, tau_v=.04 versus .20 s and torque .15 versus .01 N m.
The extreme .02 friction and .01 torque are diagnostic stress values, outside the randomization prior.
They compare actual force-driven displacement, yaw-independent world direction, mass, friction,
motor lag and low torque. They are physical-response checks, not another tracking controller.
Finite friction still permits external-force motion; direct solving does not prohibit slip.
Per-trial lateral body velocity and sensor delivery/loss counts are saved independently.
Live topic graph evidence is saved in results/phase3b/topic_graph.json.
Controller consumes /odom (nav_msgs/Odometry) and /clock; commands use geometry_msgs/Twist.
Adapter consumes joint states and actual /imu; it has no ground-truth subscription.
Ground truth is used only for logging, offline metrics, blower geometry and abort guards.
These interfaces match common Humble TurtleBot3 topics; hardware QoS/timing still need testing.
True localization uses the existing offline rigid alignment at the saved encoder-zero time.
All time-weighted metrics include tracking startup; failed records keep their observed span.

Unit tests: {counts}; ROS transport/watchdog tests: {ros_counts}.
Independent passing trajectory log audits: {verification['passing_log_audits']}/{len(audits)}.
Tracking experiments: {len(all_runs)}, completed {verification['tracking_completed']}, failed {verification['tracking_failed']}.
Additional physics probes: {len(probes['results'])}; acceleration pilot: one, separately labelled.
Bound-check failures: {verification['command_bound_violations']}; slew violations: {verification['rate_violations']}.
Zero commands recorded: {verification['zero_commands_recorded']}/{len(all_runs)}; physical stops observed: {verification['physical_stops_observed']}/{len(all_runs)}.
Preserved original STA modules, original/robust YAML and Phase 3 handoff: {all(protected.values())}.
Source hashes and exact per-trial manifests are retained for independent checking.

## Failures, limits and hardware verdict
''')
    for r in all_runs:
        if r['result'] != 'completed':
            lines.append(f"- {r['id']}: {r.get('failure_reason','')}; recorded span {r.get('sim_seconds',0):.3f} s.")
    lines.append(f'''
Retain the original STA gains. This campaign tests their limits; it does not certify or optimize them.
Completion alone is not a guarantee of acceptable accuracy for a specific hardware mission.
There is no new formal stability certificate or distribution-free robustness guarantee.
Small prior-driven sample, idealized AHRS dynamics and uncalibrated contact/torque remain risks.
IMU yaw cannot observe arbitrary lateral translation, and drift can corrupt heading over time.
The truth-based workspace/tilt abort belongs to the test harness; equivalent hardware protection is not implemented here.
Correlated Gaussian error and packet loss omit temperature, magnetic anomalies and rare AHRS jumps.
Hardware-ready verdict: ready for supervised calibration experiments, not validated autonomous deployment.
Calibrate wheel geometry, IMU mounting/drift/noise, transport timing and motor response before transfer.
Use independent position measurement to validate lateral slip and real blower-force response.
Neither stock Gazebo world-pose /odom nor an alternative controller was used for these results.

## Reproduction

Run sequentially in the existing workspace; --resume verifies compatible saved configurations.
Use a new results root (change OUTPUT) for an independent campaign instead of overwriting these runs.
```bash
cd {WORKSPACE}
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select sta_controller --symlink-install
python3 -m pytest src/STA_controller/tests/test_controller_math.py src/STA_controller/tests/test_simulation_model.py src/STA_controller/tests/test_experiment_metrics.py -q
OPENBLAS_NUM_THREADS=1 python3 -m sta_controller.phase3b --mode pilot --resume
OPENBLAS_NUM_THREADS=1 python3 -m sta_controller.phase3b --mode tracking --resume
OPENBLAS_NUM_THREADS=1 python3 -m sta_controller.phase3b --mode confirmation --resume
OPENBLAS_NUM_THREADS=1 python3 -m sta_controller.phase3b --mode blower --resume
OPENBLAS_NUM_THREADS=1 python3 -m sta_controller.phase3b --mode probes --resume
OPENBLAS_NUM_THREADS=1 python3 -m sta_controller.phase3b --mode report
```
The runner sets localhost ROS domain 86, Gazebo port 11386, and restarts all state for each trial.
Actual Gazebo launch argv are appended to the existing executed_commands.jsonl.
''')
    text = '\n'.join(lines)
    # Keep the requested handoff compact without removing any measured rows.
    if len(text.splitlines()) > 250:
        compact = []
        fenced = False
        paragraph = []
        for line in text.splitlines():
            prose = line and not fenced and not line.startswith(('#','|','-','```'))
            if prose:
                paragraph.append(line)
                if len(paragraph) < 2:
                    continue
                compact.append(' '.join(paragraph)); paragraph = []
                continue
            if paragraph:
                compact.append(' '.join(paragraph)); paragraph = []
            compact.append(line)
            if line.startswith('```'):fenced = not fenced
        if paragraph:compact.append(' '.join(paragraph))
        text = '\n'.join(compact)+'\n'
    (PACKAGE_SOURCE/'PHASE3B_HANDOFF.md').write_text(text)
    print(f'Wrote PHASE3B_HANDOFF.md: {len(text.splitlines())} lines', flush=True)


if __name__ == '__main__':
    main()
