"""Executa somente seus processos turtlesim, com evidência em nova pasta por run."""
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
from datetime import datetime, timezone

ROOT = Path(__file__).resolve().parent
RUN = ROOT / 'results' / datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%SZ')
ENV = dict(os.environ, ROS_DOMAIN_ID='186', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
           ROS_LOCALHOST_ONLY='1', QT_QPA_PLATFORM='offscreen',
           LIBGL_ALWAYS_SOFTWARE='1')
RESULTS = []


def stop_owned(proc):
    if proc.poll() is None:
        os.killpg(proc.pid, signal.SIGINT)
        try:
            proc.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGTERM)
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=4)


def case(name, options, expected='completed', with_simulator=True):
    directory = RUN / name
    directory.mkdir()
    namespace = f'/aula02_{os.getpid()}_{name}'
    ros_args = ['--ros-args', '-r', f'__ns:={namespace}']
    processes, handles = [], []

    def launch(label, args):
        handle = (directory / f'{label}.log').open('w')
        handles.append(handle)
        proc = subprocess.Popen(args, env=ENV, stdout=handle, stderr=subprocess.STDOUT,
                                start_new_session=True)
        processes.append(proc)
        return proc

    try:
        if with_simulator:
            sim = launch('turtlesim', ['ros2', 'run', 'turtlesim', 'turtlesim_node'] + ros_args)
        observer = launch('pose_observer', ['python3', str(ROOT / 'src/pose_observer.py'),
                          '--output', str(directory / 'trajectory.csv')] + ros_args)
        time.sleep(1.5)
        controller = launch('controller', ['python3', str(ROOT / 'src/position_controller.py'),
                            '--output', str(directory / 'controller.json')] + options + ros_args)
        if with_simulator:
            for label, command in [
                ('nodes', ['ros2', 'node', 'list', '--no-daemon']),
                ('pose_topic', ['ros2', 'topic', 'info', namespace + '/turtle1/pose']),
                ('velocity_topic', ['ros2', 'topic', 'info', namespace + '/turtle1/cmd_vel'])]:
                completed = subprocess.run(command, env=ENV, capture_output=True, text=True, timeout=12)
                (directory / f'{label}.log').write_text(completed.stdout + completed.stderr)
        controller.wait(timeout=80)
        time.sleep(1.0)
        if with_simulator and sim.poll() is not None:
            raise RuntimeError('Simulador encerrou antes da verificação.')
    finally:
        for proc in reversed(processes):
            stop_owned(proc)
        for handle in handles:
            handle.close()
    result = json.loads((directory / 'controller.json').read_text())
    with (directory / 'trajectory.csv').open() as handle:
        rows = [{k: float(v) for k, v in row.items()} for row in csv.DictReader(handle)]
    stationary = None
    if rows:
        final_rows = [row for row in rows if row['monotonic_s'] >= rows[-1]['monotonic_s'] - 0.5]
        drift = max(math.hypot(row['x'] - final_rows[0]['x'], row['y'] - final_rows[0]['y'])
                    for row in final_rows)
        velocity = max(abs(row['linear_velocity']) + abs(row['angular_velocity']) for row in final_rows)
        stationary = {'samples': len(final_rows), 'max_drift': drift,
                      'max_velocity_sum': velocity, 'passed': drift < 0.001 and velocity < 0.001}
    final_error = None
    if rows and result.get('targets'):
        x, y = result['targets'][-1]
        final_error = math.hypot(x - rows[-1]['x'], y - rows[-1]['y'])
    checks = {'expected_status': result['status'] == expected,
              'zero_commands_on_exit': result['stop_zero_commands'] >= 5,
              'exit_code': controller.returncode == (0 if expected == 'completed' else 2)}
    if with_simulator:
        checks['stationary_after_stop'] = stationary['passed']
        checks['pose_observation'] = len(rows) > 20
    if expected == 'completed':
        checks['all_waypoints_reached'] = len(result['waypoints']) == len(result['targets'])
        checks['final_error_tolerance'] = final_error <= 0.05
    summary = {'name': name, 'namespace': namespace, 'status': result['status'],
               'checks': checks, 'passed': all(checks.values()), 'trajectory_samples': len(rows),
               'duration_s': result['duration_s'], 'final_error': final_error,
               'stationary': stationary, 'waypoints': result['waypoints'],
               'processes_finished': all(p.poll() is not None for p in processes)}
    RESULTS.append(summary)
    print(json.dumps(summary), flush=True)
    return summary


def main():
    RUN.mkdir(parents=True)
    try:
        case('quadrado', ['--mode', 'square', '--side', '2', '--timeout', '55'])
        case('posicao', ['--mode', 'target', '--x', '2', '--y', '8', '--timeout', '30'])
        case('timeout', ['--mode', 'target', '--x', '9', '--y', '9', '--timeout', '0.6'], 'timeout')
        case('sem_pose', ['--mode', 'target'], 'pose_unavailable', with_simulator=False)
    finally:
        result = {'executed_at_utc': datetime.now(timezone.utc).isoformat(),
                  'ros_domain_id': ENV['ROS_DOMAIN_ID'], 'discovery': 'LOCALHOST',
                  'renderer': 'Qt offscreen; no visible GUI', 'result_dir': str(RUN),
                  'source_hashes': {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                                    for p in list((ROOT / 'src').glob('*.py')) + [Path(__file__)]},
                  'results': RESULTS, 'all_passed': len(RESULTS) == 4 and all(r['passed'] for r in RESULTS)}
        (RUN / 'result.json').write_text(json.dumps(result, indent=2), encoding='utf-8')
        print(f'RESULT={RUN / "result.json"}', flush=True)


if __name__ == '__main__':
    main()
