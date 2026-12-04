#!/usr/bin/env python3
"""Summarize saved DUB184 force-load cases; no ROS imports or robot commands."""
import argparse
import csv
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

os.environ.setdefault('MPLCONFIGDIR', '/tmp/sta_makita_matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
import numpy as np


DIRECTIONS = {(1,0,0): '+X', (-1,0,0): '-X', (0,1,0): '+Y', (0,-1,0): '-Y'}


def summarize(root):
    records = json.loads((root/'assessment_results.json').read_text())
    rows, catalogue, model = [], None, None
    for record in records:
        c, r = record['case'], record['result']
        baseline = c.get('baseline', False)
        if baseline:
            outcome = 'BASELINE' if r.get('passed') else 'BASELINE FAIL'
        elif r.get('safety_abort'):
            outcome = 'TILT / WORKSPACE STOP'
        elif r.get('execution', {}).get('runner_failure') or r.get('controller_fault'):
            outcome = 'EXECUTION / CONTROL STOP'
        elif not r.get('controller_completed'):
            outcome = 'INCOMPLETE'
        elif not r.get('full_window_force_coverage'):
            outcome = 'UNVERIFIED FORCE CONTINUITY'
        elif r.get('passed'):
            outcome = 'PASS: '+r.get('disturbance_outcome', '')
        else:
            outcome = 'FAIL: TRACKING / MOTION'
        rows.append(dict(case=c['id'], force_n=c['force_n'], rated_fraction=c['fraction'],
            direction=DIRECTIONS.get(tuple(c['direction']), str(c['direction'])), outcome=outcome,
            passed=r.get('passed', False),
            true_path_error_max_m=r.get('maximum_true_path_error_during_window_m'),
            odometry_target_error_max_m=r.get('maximum_estimated_target_error_during_window_m'),
            localization_error_max_m=r.get('maximum_localization_error_during_window_m'),
            recovery_confirmed_seconds=r.get('confirmed_seconds'),
            true_path_error_last_two_seconds_max_m=r.get('last_two_seconds_true_path_error_max_m'),
            minimum_true_forward_velocity_mps=r.get('minimum_true_forward_velocity_during_window_mps'),
            full_window_force_coverage=r.get('full_window_force_coverage', False),
            run_directory=c['run_directory']))
        if r.get('blower_model'):
            catalogue = r['blower_model']['catalogue']
        manifest = Path(c['run_directory'])/'scenario.json'
        if model is None and manifest.exists():
            metadata = json.loads(manifest.read_text())
            sdf = Path(c['run_directory'])/'model.sdf'
            mass = sum(float(i.findtext('mass')) for i in ET.parse(sdf).findall('model/link/inertial'))
            p = metadata['physical']
            model = dict(mass_kg=mass, friction=p['friction'], wheel_torque_nm=p['wheel_torque'],
                application_offset_body_m=p['blower']['offset_from_com'], gains=metadata['gains'],
                seed=metadata['seed'], physics_seed=metadata['physics_seed'],
                use_ground_truth_for_feedback=False, wrench_hold_seconds=metadata.get('wrench_hold_seconds', .055))
    rows.sort(key=lambda row: (row['force_n'], row['direction']))
    candidates = []
    for force in sorted({row['force_n'] for row in rows if row['force_n'] > 0}):
        group = [row for row in rows if row['force_n'] == force]
        if {row['direction'] for row in group} == {'+X','-X','+Y','-Y'} and all(row['passed'] for row in group):
            candidates.append(force)
    result = dict(catalogue=catalogue, user_reported_conditions=dict(nozzle_distance_m=.1016, trigger='full'),
        target_force_measured=False, hardware_equivalence_validated=False,
        model_assumptions=model, evaluation=dict(position_tolerance_m=.02, heading_tolerance_rad=.15,
            confirmation_seconds=.5, constant_force_tracking_window_seconds=[8.,52.]),
        highest_tested_force_passing_all_four_directions_n=max(candidates, default=None),
        limitations=[
            'Rating fractions are assumed effective loads, not trigger settings or a distance-force law.',
            'The 10.9 N rating is not a force measurement on the TurtleBot at four inches.',
            'Directions are separate constant-world-vector cases, not simultaneous independent full-rated loads.',
            'The application point, mass, friction and actuator capability are not hardware-calibrated.',
            'Single-seed load cases do not establish an all-disturbance robustness or hardware guarantee.',
            'A force/torque measurement on the physical target is required for force equivalence.'], cases=rows)
    (root/'force_assessment.json').write_text(json.dumps(result, indent=2)+'\n')
    with (root/'force_assessment.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader(); writer.writerows(rows)
    plot(root, result)
    return result


def plot(root, assessment):
    rows = assessment['cases']
    fig, (table_ax, ax) = plt.subplots(1, 2, figsize=(15, 9), gridspec_kw={'width_ratios': [1.6,1]})
    cells = []
    for row in rows:
        error = row['true_path_error_max_m']
        status = ('BASELINE' if row['force_n'] == 0 else 'TILT STOP' if row['outcome'].startswith('TILT') else
                  'UNVERIFIED' if row['outcome'].startswith('UNVERIFIED') else 'PASS' if row['passed'] else 'FAIL')
        cells.append([f"{row['force_n']:.4g}", row['direction'], status,
                      '-' if error is None else f'{100*error:.2f}',
                      '-' if not row['passed'] or row['recovery_confirmed_seconds'] is None else f"{row['recovery_confirmed_seconds']:.2f}"])
    table_ax.axis('off')
    table_ax.set_title('Assumed target loads — 2 cm / 0.15 rad criterion', fontsize=12)
    table = table_ax.table(cellText=cells, colLabels=['Force [N]','World axis','Outcome','Max error [cm]','Recovery t [s]'],
                          cellLoc='center', loc='center')
    table.auto_set_font_size(False); table.set_fontsize(9); table.scale(1., 1.8)
    colors = {'+X':'#4477aa','-X':'#aa4499','+Y':'#228833','-Y':'#cc6677'}
    for index, row in enumerate(rows, start=1):
        status = cells[index-1][2]
        table[index,2].set_facecolor('#d8efdc' if status in ('PASS','BASELINE') else '#ffe8d0' if status=='UNVERIFIED' else '#f4d9d9')
        if row['force_n'] <= 0 or row['true_path_error_max_m'] is None:
            continue
        marker = '^' if status == 'TILT STOP' else 'o' if row['passed'] else 'x'
        ax.scatter(row['force_n'], 100*row['true_path_error_max_m'], marker=marker,
                   color=colors.get(row['direction'],'black'), s=70)
    ax.axhline(2., ls='--', lw=1, color='black', label='2 cm tracking band')
    ax.set_xscale('log'); ax.set_yscale('symlog', linthresh=2.)
    ax.set_ylim(bottom=0.)
    levels = sorted({row['force_n'] for row in rows if row['force_n'] > 0})
    ax.set_xticks(levels, [f'{v:.4g}' for v in levels], rotation=35)
    ax.set(xlabel='Assumed force actually applied to robot [N]', ylabel='Maximum true path distance [cm]',
           title='Independent Gazebo truth')
    ax.grid(alpha=.2)
    handles = [Line2D([],[],marker='o',ls='',color=color,label=direction) for direction,color in colors.items()]
    handles += [Line2D([],[],marker='o',ls='',color='black',label='Pass'),
                Line2D([],[],marker='x',ls='',color='black',label='Tracking/motion fail'),
                Line2D([],[],marker='^',ls='',color='black',label='Tilt/workspace stop')]
    ax.legend(handles=handles, fontsize=8, loc='best')
    fig.suptitle('Makita DUB184 — conditional force-load assessment, not a calibrated blower replica', fontsize=15)
    fig.text(.5,.045,'Full trigger and ~4-inch standoff reported by user. Captured target force has NOT been measured.\n'
             '10.9 N manufacturer rating is a reference stress load. Tilt-stopped cases end early; their small recorded error is not a successful trial.',
             ha='center', fontsize=9)
    fig.text(.5,.012,'Model priors: mass ≈1.005 kg, friction 0.8, motor torque 0.15 N m/wheel; application offset (0.05, 0, 0.03) m.',
             ha='center', fontsize=8)
    fig.tight_layout(rect=(0,.09,1,.94))
    fig.savefig(root/'force_assessment.png', dpi=150); fig.savefig(root/'force_assessment.pdf'); plt.close(fig)
    localization_plot(root, rows)


def localization_plot(root, rows):
    case = next((row for row in rows if row['case']=='p10_y'), None)
    if case is None:
        return
    run = Path(case['run_directory'])
    truth = np.genfromtxt(run/'truth_recovery.csv', delimiter=',', names=True)
    source = next(run.glob('sta_*.csv'))
    data = np.genfromtxt(source, delimiter=',', names=True, invalid_raise=False)
    t = truth['elapsed']
    fig, axes = plt.subplots(3,1,figsize=(10,8), sharex=True)
    axes[0].plot(t, 100*truth['true_path_error'], label='True distance from original reference curve')
    axes[0].plot(data['elapsed'],100*np.hypot(data['xd']-data['x'],data['yd']-data['y']),
                 label='Odometry error to timed target (different metric)',alpha=.8)
    axes[0].axhline(2.,color='black',ls='--',label='True path tolerance: 2 cm')
    axes[0].set_ylabel('Error [cm]')
    axes[0].set_title('1.09 N assumed +Y load: estimated recovery can hide physical displacement')
    localization=np.hypot(truth['true_x']-data['x'],truth['true_y']-data['y'])
    axes[1].plot(t,100*localization,label='Position difference: odometry vs independent truth')
    axes[1].set_ylabel('Localization error [cm]')
    axes[2].plot(t,truth['true_forward_velocity'],label='True speed along local path tangent')
    axes[2].plot(data['elapsed'],data['v_cmd'],label='Forward command',alpha=.8)
    axes[2].set(xlabel='Tracking time [s]',ylabel='Speed [m/s]')
    for ax in axes:
        ax.axvspan(8.,52.,color='orange',alpha=.13,label='Prescribed push stays ON')
        ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.tight_layout();fig.savefig(root/'localization_1_09N.png',dpi=150);plt.close(fig)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    args=parser.parse_args()
    result=summarize(args.directory.resolve())
    print(json.dumps({key:result[key] for key in
        ('target_force_measured','highest_tested_force_passing_all_four_directions_n')},indent=2))
