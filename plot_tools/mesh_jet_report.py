#!/usr/bin/env python3
"""Saved CAD/jet estimates and actual Gazebo recovery results; no robot commands."""
import argparse
import csv
import json
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR','/tmp/sta_mesh_jet_report')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
import numpy as np


def read(path):
    return json.loads(path.read_text())


def collect(workspace):
    records=[]
    default=workspace/'results/mesh_jet_validation_20261125/com_aim'
    records.append(dict(case='Default +Y',run_directory=str(default),result=read(default/'recovery_metrics.json')))
    for directory,filename in [('mesh_jet_directions_20261125','matrix_results.json'),
                               ('mesh_jet_sensitivity_20261125','sensitivity_results.json'),
                               ('mesh_jet_height_validation_20261125','height_results.json')]:
        path=workspace/'results'/directory/filename
        if path.exists():
            for record in read(path):
                name=('Direction '+record['direction']) if 'direction' in record else record['case']
                records.append(dict(case=name,run_directory=record['run_directory'],result=record['result']))
    rows=[]
    for record in records:
        r=record['result'];guard=r.get('safety_abort')
        outcome=('BASELINE' if r.get('baseline') else 'PASS' if r.get('passed') else
                 'TILT STOP' if guard and max(abs(guard['roll']),abs(guard['pitch']))>.65 else
                 'WORKSPACE STOP' if guard else 'TRACKING FAIL' if r.get('controller_completed') else 'INCOMPLETE / FAULT')
        rows.append(dict(case=record['case'],outcome=outcome,passed=r.get('passed',False),
            force_range_n=r.get('accepted_target_force_range_n',[0.,0.]),
            maximum_true_path_error_cm=100*r.get('maximum_true_path_error_during_window_m',0.),
            maximum_odometry_target_error_cm=100*r.get('maximum_estimated_target_error_during_window_m',0.),
            maximum_localization_error_cm=100*r.get('maximum_localization_error_during_window_m',0.),
            recovery_confirmed_seconds=r.get('confirmed_seconds') if r.get('passed') else None,
            forward_throughout_load=r.get('forward_motion_throughout_force'),
            full_window_force_coverage=r.get('full_window_force_coverage'),
            run_directory=record['run_directory']))
    return default,rows


def model_figure(default,workspace):
    scenario=read(default/'scenario.json');jet=scenario['physical']['blower']['jet']
    audit=read(default/'model_audit.json');rows=np.array(jet['table'])
    fig,axes=plt.subplots(1,2,figsize=(12,5))
    axes[0].plot(np.rad2deg(rows[:,0]),rows[:,1],label='COM-height aim, Cd 1.2')
    for name,label in [('chassis','10 cm aim'),('upper','17 cm aim')]:
        path=workspace/'results/mesh_jet_height_validation_20261125'/name/'scenario.json'
        if path.exists():
            data=np.array(read(path)['physical']['blower']['jet']['table'])
            axes[0].plot(np.rad2deg(data[:,0]),data[:,1],label=label)
    axes[0].axhline(10.9,color='black',ls='--',label='10.9 N assumed source budget')
    axes[0].set(xlabel='Air push direction in robot body [degrees]',ylabel='Estimated target force [N]',
                title='Source rating and intercepted target load')
    axes[1].plot(np.rad2deg(rows[:,0]),100*rows[:,4],label='Calculated pressure centroid')
    axes[1].axhline(100*audit['com_model_m'][2],color='black',ls='--',label='Whole-model COM / reference aim')
    axes[1].set(xlabel='Air push direction in robot body [degrees]',ylabel='SDF model height [cm]',
                title='Force application comes from CAD interception')
    for ax in axes:ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.suptitle('DUB184: uncalibrated jet/geometry model — not CFD or a physical force measurement')
    fig.text(.5,.015,'Assumptions: 80 mm nozzle, 4-inch standoff, 7° spread half-angle, Cd 1.2. Source profile: ~42.1 m/s, ~12.7 m³/min.\n'
             'Robot mass ~1.005 kg; friction and motor capability remain unmeasured priors.',ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.10,1,.93))
    return fig


def tracking_figure(default):
    data=np.genfromtxt(next(default.glob('sta_*.csv')),delimiter=',',names=True,invalid_raise=False)
    truth=np.genfromtxt(default/'truth_recovery.csv',delimiter=',',names=True)
    force=np.genfromtxt(default/'blower.csv',delimiter=',',names=True)
    force=force[force['accepted']>0]
    epoch=read(default/'reference_epoch.json')['sim_time']
    fig,axes=plt.subplots(3,1,figsize=(11,8),sharex=True)
    axes[0].plot(truth['elapsed'],100*truth['true_path_error'],color='#2288dd',label='Actual distance from original curve')
    axes[0].plot(data['elapsed'],100*np.hypot(data['xd']-data['x'],data['yd']-data['y']),
                 color='#228833',label='Odometry error to timed target (different metric)')
    axes[0].axhline(2.,color='black',ls='--',label='True path tolerance: 2 cm')
    axes[0].set_ylabel('Error [cm]')
    axes[1].plot(force['start_time']-epoch,np.sqrt(force['fx_world']**2+force['fy_world']**2+force['fz_world']**2),
                 color='#ee8800',label='Accepted target-force magnitude')
    axes[1].set_ylabel('Force [N]')
    axes[2].plot(data['elapsed'],data['v_cmd'],label='Forward command')
    axes[2].plot(truth['elapsed'],truth['true_forward_velocity'],label='Actual speed along local path tangent')
    axes[2].set(xlabel='Trajectory tracking time [s]',ylabel='Speed [m/s]')
    for ax in axes:
        ax.axvspan(8.,52.,color='orange',alpha=.12,label='Continuous jet stays ON')
        ax.grid(alpha=.2);ax.legend(fontsize=8)
    fig.suptitle('Default COM-height +Y case: no tipping, but true recovery still fails')
    fig.tight_layout(rect=(0,0,1,.95))
    return fig


def table_figure(rows):
    fig,ax=plt.subplots(figsize=(13,9));ax.axis('off')
    cells=[]
    for r in rows:
        low,high=r['force_range_n']
        cells.append([r['case'],f'{low:.2f}–{high:.2f}',r['outcome'],f'{r["maximum_true_path_error_cm"]:.2f}',
                      f'{r["maximum_odometry_target_error_cm"]:.2f}',
                      '-' if r['recovery_confirmed_seconds'] is None else f'{r["recovery_confirmed_seconds"]:.2f}'])
    table=ax.table(cellText=cells,colLabels=['Case','Target force [N]','Outcome','True max [cm]',
                                          'Odom max [cm]','Recovery t [s]'],cellLoc='center',loc='center')
    table.auto_set_font_size(False);table.set_fontsize(8);table.scale(1.,1.75)
    for i,r in enumerate(rows,1):
        table[i,2].set_facecolor('#d8efdc' if r['passed'] else '#f4d9d9')
    fig.suptitle('Gazebo load and sensitivity results — failures retained, no ground-truth controller feedback',fontsize=13)
    fig.text(.5,.055,'Criterion: 2 cm / 0.15 rad; positive actual forward motion throughout load; recovery confirmed while force remains present.\n'
             'Odom and true errors use different metrics. Native odometry can conceal physical slip. Baseline has no applied load.',ha='center',fontsize=9)
    fig.text(.5,.015,'All jet cases use the same assumed full-source budget. Coefficient, aim, nozzle and spread changes are sensitivity cases, not calibrated settings.\n'
             'Tilt/workspace stops end early. Passing an assumed case does not establish physical blower equivalence.',ha='center',fontsize=8)
    fig.tight_layout(rect=(0,.1,1,.95))
    return fig


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--workspace',type=Path,default=Path(__file__).resolve().parents[1])
    parser.add_argument('--output',type=Path)
    args=parser.parse_args();workspace=args.workspace.resolve()
    output=(args.output or workspace/'results/mesh_jet_report_20261125').resolve();output.mkdir(parents=True,exist_ok=True)
    default,rows=collect(workspace)
    summary=dict(default_recovery_passed=rows[0]['passed'],hardware_equivalence_validated=False,
        model_audit=read(default/'model_audit.json'),jet_model=read(default/'jet_model.json'),cases=rows)
    (output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    with (output/'case_results.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
    with PdfPages(output/'jet_report.pdf') as pdf:
        for name,fig in [('model_and_jet',model_figure(default,workspace)),
                         ('default_tracking',tracking_figure(default)),('case_results',table_figure(rows))]:
            pdf.savefig(fig);fig.savefig(output/(name+'.png'),dpi=150);plt.close(fig)
    print(json.dumps(dict(cases=len(rows),passed=sum(r['passed'] for r in rows),default_passed=rows[0]['passed'],report=str(output/'jet_report.pdf')),indent=2))


if __name__=='__main__':main()
