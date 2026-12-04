"""Run a finite Makita capacity matrix in isolated Gazebo processes."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
from datetime import datetime, timezone
from itertools import product
import json
from pathlib import Path
from queue import SimpleQueue
import subprocess
import time

import yaml

from .experiments import PACKAGE_SOURCE, WORKSPACE
from .makita_blower import DIRECTIONS, APPLICATIONS, override_load_case, target_force_settings


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=PACKAGE_SOURCE/'config/makita_dub184.yaml')
    parser.add_argument('--fractions', type=float, nargs='+', default=[1.])
    parser.add_argument('--directions', choices=DIRECTIONS, nargs='+', default=list(DIRECTIONS))
    parser.add_argument('--frames', choices=('world','body'), nargs='+', default=['world'])
    parser.add_argument('--applications', choices=APPLICATIONS, nargs='+', default=['chassis'])
    parser.add_argument('--load-model', choices=('rated_point_force','mesh_jet'), default='rated_point_force',
                        help='Point-load matrix or CAD-intercepted full-source jet')
    parser.add_argument('--jobs', type=int, default=1)
    parser.add_argument('--domain-start', type=int, default=90)
    parser.add_argument('--output-directory', type=Path)
    options = parser.parse_args(args)
    if not 1 <= options.jobs <= 3 or not 88 <= options.domain_start <= 101-options.jobs:
        parser.error('Use 1–3 jobs with isolated ROS domains between 88 and 100')
    settings = yaml.safe_load(options.config.read_text())
    if options.load_model=='mesh_jet' and options.fractions!=[1.]:
        parser.error('Jet cases use full source rating; fractions select explicit point-load cases')
    settings['blower_model']['load_model']=options.load_model
    cases = []
    for fraction, direction, frame, application in product(options.fractions, options.directions,
                                                           options.frames, options.applications):
        case = override_load_case(settings, None if options.load_model=='mesh_jet' else fraction,
                                  direction, frame, application)
        target_force_settings(case)  # Validate every load before creating files or starting Gazebo.
        name = f'{len(cases):03d}_f{fraction:g}_{frame}_{direction.replace("+","p").replace("-","m")}_{application}'
        cases.append((name, fraction, direction, frame, application, case))
    stamp = datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
    root = (options.output_directory or WORKSPACE/'results'/('makita_matrix_'+stamp)).resolve()
    root.mkdir(parents=True, exist_ok=False)
    (root/'configs').mkdir(); (root/'runs').mkdir()
    slots = SimpleQueue()
    for index in range(options.jobs):
        slots.put(options.domain_start+index)
    (root/'matrix.json').write_text(json.dumps(dict(case_count=len(cases),
        fractions=options.fractions, directions=options.directions, frames=options.frames,
        applications=options.applications, load_model=options.load_model, hardware_equivalence_validated=False), indent=2)+'\n')

    def run(case):
        name, fraction, direction, frame, application, config = case
        domain = slots.get()
        try:
            config['simulation'].update(ros_domain=domain, gazebo_port=11400+domain)
            path, directory = root/'configs'/(name+'.yaml'), root/'runs'/name
            path.write_text(yaml.safe_dump(config, sort_keys=False))
            command = ['ros2','run','sta_controller','sta_gazebo_disturbance',
                       '--config',str(path),'--output-directory',str(directory)]
            started = time.monotonic()
            with (root/(name+'.log')).open('x') as log:
                process = subprocess.run(command, stdout=log, stderr=subprocess.STDOUT)
            metrics = directory/'recovery_metrics.json'
            result = json.loads(metrics.read_text()) if metrics.exists() else dict(passed=False,reason='No metrics file')
            return dict(case=name, fraction=fraction, direction=direction, frame=frame, application=application,
                force_n=target_force_settings(config)['disturbance']['force'], run_directory=str(directory),
                load_model=options.load_model,accepted_target_force_range_n=result.get('accepted_target_force_range_n'),
                command=command, returncode=process.returncode, wall_seconds=time.monotonic()-started, result=result)
        finally:
            slots.put(domain)

    results = []
    print(f'{len(cases)} Gazebo cases; saved to {root}', flush=True)
    with ThreadPoolExecutor(max_workers=options.jobs) as executor:
        futures = [executor.submit(run, case) for case in cases]
        for future in as_completed(futures):
            record = future.result()
            results.append(record)
            results.sort(key=lambda row: row['case'])
            (root/'matrix_results.json').write_text(json.dumps(results,indent=2)+'\n')
            r = record['result']
            outcome = 'PASS' if r.get('passed') else 'TILT / WORKSPACE STOP' if r.get('safety_abort') else 'FAIL'
            print(f'{len(results)}/{len(cases)} {record["case"]}: source/point {record["force_n"]:g} N; '
                  f'target range {record.get("accepted_target_force_range_n")} N {outcome}',flush=True)
    fields = ['case','force_n','load_model','accepted_target_force_range_n','direction','frame','application','passed','true_path_error_max_m',
              'localization_error_max_m','confirmed_seconds','safety_abort','run_directory']
    with (root/'matrix_results.csv').open('w',newline='') as stream:
        writer = csv.DictWriter(stream,fieldnames=fields); writer.writeheader()
        for record in results:
            r = record['result']
            row = {key:record[key] for key in ('case','force_n','load_model','accepted_target_force_range_n',
                                             'direction','frame','application','run_directory')}
            row.update(passed=r.get('passed'),true_path_error_max_m=r.get('maximum_true_path_error_during_window_m'),
                localization_error_max_m=r.get('maximum_localization_error_during_window_m'),
                confirmed_seconds=r.get('confirmed_seconds'),safety_abort=json.dumps(r.get('safety_abort')))
            writer.writerow(row)
    print(f'Completed {len(results)} cases. Results: {root/"matrix_results.csv"}',flush=True)
    raise SystemExit(0 if all(row['result'].get('passed') for row in results) else 1)
