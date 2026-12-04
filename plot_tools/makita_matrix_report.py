#!/usr/bin/env python3
"""Plot the finite full-rated Gazebo matrix from saved results; no ROS calls."""
import argparse
import json
import os
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR','/tmp/sta_makita_matrix_matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap
import numpy as np


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    args=parser.parse_args()
    root=args.directory.resolve()
    records=json.loads((root/'matrix_results.json').read_text())
    manifest=json.loads((root/'matrix.json').read_text())
    if manifest.get('load_model')=='mesh_jet':
        parser.error('This report is for prescribed point loads; use mesh_jet_report.py for CAD-jet results')
    columns=[(frame,application) for frame in manifest['frames'] for application in manifest['applications']]
    directions=manifest['directions']
    forces=sorted({record['force_n'] for record in records})
    for force in forces:
        values=np.full((len(directions),len(columns)),3.)
        labels=np.full(values.shape,'pending',dtype=object)
        for record in records:
            if record['force_n'] != force:
                continue
            r=record['result']
            i,j=directions.index(record['direction']),columns.index((record['frame'],record['application']))
            if r.get('safety_abort'):
                values[i,j]=1.
                epoch=json.loads((Path(record['run_directory'])/'reference_epoch.json').read_text())['sim_time']
                elapsed=r['safety_abort']['sim_time']-epoch
                guard=r['safety_abort']
                kind='TILT STOP' if max(abs(guard['roll']),abs(guard['pitch']))>.65 else 'WORKSPACE STOP'
                labels[i,j]=f'{kind}\nt = {elapsed:.2f} s'
            elif r.get('passed'):
                values[i,j]=0.;labels[i,j]='PASS'
            else:
                values[i,j]=2.
                labels[i,j]='TRACKING FAIL' if r.get('controller_completed') else 'INCOMPLETE / FAULT'
        fig,ax=plt.subplots(figsize=(12,8))
        ax.imshow(values,cmap=ListedColormap(['#d8efdc','#f4d9d9','#ffe8d0','#eeeeee']),vmin=0,vmax=3,aspect='auto')
        ax.set_xticks(range(len(columns)),[f'{frame}\n{application}' for frame,application in columns])
        ax.set_yticks(range(len(directions)),directions)
        ax.set_ylabel('Normalized push direction; diagonals keep the same total force')
        for i in range(len(directions)):
            for j in range(len(columns)):
                ax.text(j,i,labels[i,j],ha='center',va='center',fontsize=9)
        ax.set_xticks(np.arange(-.5,len(columns)),minor=True)
        ax.set_yticks(np.arange(-.5,len(directions)),minor=True)
        ax.grid(which='minor',color='white',linewidth=2)
        ax.tick_params(which='minor',bottom=False,left=False)
        completed=sum(record['force_n']==force for record in records)
        fig.suptitle(f'Makita DUB184: {force:g} N prescribed target-force stress cases\n'
                     f'{completed}/{len(directions)*len(columns)} cases recorded; force scheduled ON at tracking 8 s',fontsize=14)
        fig.text(.5,.055,'Guards stop the trial for |roll| or |pitch| > 0.65 rad, or distance from world origin > 3 m. These are failed recoveries.\n'
                 'Stop times are tracking times, not seconds since launching Gazebo. Planned load window: 8–52 s.',ha='center',fontsize=9)
        fig.text(.5,.012,'Assumed model: 1.005 kg, friction 0.8, 0.15 N m/wheel. COM-relative points: com (0,0,0), chassis (.05,0,.03), upper (.05,0,.12) m.\n'
                 'Full trigger / ~4-inch standoff reported; target coupling is unmeasured. Finite load cases do not establish hardware equivalence.',ha='center',fontsize=8)
        fig.tight_layout(rect=(0,.12,1,.92))
        name=f'capacity_matrix_{force:g}N'
        fig.savefig(root/(name+'.png'),dpi=150)
        fig.savefig(root/(name+'.pdf'))
        plt.close(fig)
    print(f'Saved matrix plots in {root}')


if __name__ == '__main__':
    main()
