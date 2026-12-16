"""Run a bounded Nav2 warehouse aisle trial with an isolated nine-class vision node."""
import json
import os
from pathlib import Path
import subprocess
import time


ROOT = Path('/home/admin/atongmu_deploy_20261120')
CODE = Path('/home/admin/jetbot-warehouse/code_deploy_20261120')
STAGE = Path('/home/admin/datasets/stack_smoke_20261213')
CASE = Path('/home/admin/jetbot-warehouse/artifacts/warehouse_visual_stack_20261213_01')


def read(path):
    try:
        return json.loads(path.read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        return {}


def wait(predicate, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if (CASE / 'RUNNER_RESULT.json').exists():
            raise RuntimeError('simulation ended')
        if (CASE / 'ODOM_FAULT.json').exists() or read(CASE / 'GATE_PROGRESS.json').get('fault'):
            raise RuntimeError('odometry or velocity gate fault')
        result = predicate()
        if result:
            return result
        time.sleep(1)
    raise TimeoutError('trial wait expired')


def main():
    if os.geteuid() == 0:
        os.execvp('runuser', ['runuser', '-u', 'admin', '--', 'python3', str(Path(__file__).resolve())])
    if CASE.exists():
        raise FileExistsError(CASE)
    route = read(STAGE / 'route.json')
    if route.get('frame_id') != 'map' or not route.get('map_sha256') or len(route.get('waypoints', [])) < 2:
        raise ValueError('invalid route')
    config = read(CODE / 'warehouse_vision_record_20261120.json')
    config.update(timeout_wall_s=1800, scope='16m short rack aisle visual stack smoke with explicit turn and nine-class vision candidate')
    config['extensions']['controller_probe'] = False
    config['visualization'] = dict(headless=False, follow=True, record_video=True)
    (STAGE / 'experiment_config.json').write_text(json.dumps(config, indent=2))
    report = dict(case=str(CASE), passed=False, missions=[], model='/home/admin/datasets/warehouse9_runs/real_synth120_adamw_fixed20/weights/last.pt')
    capture = None
    started = False
    try:
        subprocess.run(['bash', str(CODE / 'manage_jetbot.sh'), 'start', CASE.name, '600', 'operator', 'stationary', str(STAGE / 'experiment_config.json')], check=True)
        started = True
        subprocess.run(['tmux', 'new-session', '-d', '-s', 'atongmu-vision-20261120',
                        'bash ' + str(STAGE / 'start_candidate_vision.sh') + ' > ' + str(STAGE / 'vision.log') + ' 2>&1'], check=True)
        env = os.environ.copy()
        env['ROS_DOMAIN_ID'] = '51'
        log = (STAGE / 'capture.log').open('w')
        capture = subprocess.Popen(['bash', str(STAGE / 'start_capture.sh')],
                                   stdout=log, stderr=subprocess.STDOUT, env=env)
        def ready():
            return (read(CASE / 'OPERATOR_READY.json') and read(CASE / 'OPERATOR_STATUS.json').get('state') == 'IDLE'
                    and read(CASE / 'PROGRESS.json').get('sim_s', 0) >= 10)
        wait(ready, 300)
        (CASE / 'REQUESTED_ROUTE.json').write_text(json.dumps(route, indent=2))
        for index, (x, y, yaw) in enumerate(route['waypoints'], 1):
            mission = f'random_aisle_{index:02d}'
            subprocess.run(['python3', str(CODE / 'submit_goal.py'), '--case', str(CASE), '--id', mission,
                            '--x', str(x), '--y', str(y), '--yaw', str(yaw), '--timeout', '360'], check=True)
            result = wait(lambda: read(CASE / 'missions' / mission / 'RESULT.json'), 375)
            report['missions'].append(result)
            (CASE / 'EXPERIMENT_PROGRESS.json').write_text(json.dumps(report, indent=2))
            if not result.get('passed'):
                raise RuntimeError(f'navigation failed: {mission}')
            wait(ready, 20)
        report['navigation_passed'] = True
    except Exception as exc:
        report['error'] = str(exc)
    finally:
        if CASE.exists():
            (CASE / 'VISIBLE_DEMO_RESULT.json').write_text(json.dumps(dict(report, passed=report.get('navigation_passed', False)), indent=2))
        if capture is not None:
            try:
                report['capture_exit'] = capture.wait(timeout=30)
            except subprocess.TimeoutExpired:
                capture.terminate()
                try:
                    report['capture_exit'] = capture.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    capture.kill()
                    report['capture_exit'] = capture.wait(timeout=10)
        summary = read(CASE / 'route_evidence' / 'SUMMARY.json')
        report['capture_summary'] = summary
        report['passed'] = (report.get('navigation_passed', False) and report.get('capture_exit') == 0 and summary.get('passed', False))
        if CASE.exists():
            (CASE / 'TRIAL_RESULT.json').write_text(json.dumps(report, indent=2))
        if started:
            subprocess.run(['bash', str(ROOT / 'stop_demo.sh')], check=False)
        (STAGE / 'TRIAL_RESULT.json').write_text(json.dumps(report, indent=2))
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
