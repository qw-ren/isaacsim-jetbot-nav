"""A successful Nav2 action must not hide incomplete visual evidence."""
import importlib.util
import json
from pathlib import Path
import tempfile

script = Path(__file__).resolve().parents[2]/'experiments/vision_quality_data_20261208/audit_route_trial.py'
spec = importlib.util.spec_from_file_location('route_acceptance', script)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def fixture(case):
    ev=case/'route_evidence';ev.mkdir()
    def save(path,data):
        path.write_text(json.dumps(data))
    save(case/'VISIBLE_DEMO_RESULT.json',dict(passed=True,missions=[dict(passed=True,native_status=4,goal=[1,2,0])]))
    save(case/'TRIAL_RESULT.json',dict(capture_exit=0))
    save(case/'REQUESTED_ROUTE.json',dict(waypoints=[[1,2,0]]))
    save(ev/'SUMMARY.json',dict(passed=True,images=1,estimated_path_length_m=3))
    save(ev/'trajectory.jsonl',dict(stamp=10,xy=[1,2]))
    save(ev/'frames.jsonl',dict(stamp=10,file='det.png',raw=dict(rgb='rgb.png',depth='depth.npy'),
                              detections=dict(stamp=10),planar=dict(stamp=10,model=dict(weights_sha256='sha'))))
    for name in ('det.png','rgb.png','depth.npy'):
        (ev/name).write_bytes(b'fixture')


def test_route_capture_failure_cannot_pass_navigation():
    with tempfile.TemporaryDirectory() as td:
        p=Path(td);fixture(p)
        assert module.audit(p,'sha')['passed']
        (p/'TRIAL_RESULT.json').write_text(json.dumps(dict(capture_exit=1)))
        assert not module.audit(p,'sha')['passed']


def test_route_missing_raw_and_wrong_model_rejected():
    with tempfile.TemporaryDirectory() as td:
        p=Path(td);fixture(p)
        assert not module.audit(p,'other')['passed']
        (p/'route_evidence/rgb.png').unlink()
        assert not module.audit(p,'sha')['checks']['files']


def test_route_truncated_recording_rejected():
    with tempfile.TemporaryDirectory() as td:
        p=Path(td);fixture(p)
        (p/'route_evidence/trajectory.jsonl').write_text(json.dumps(dict(stamp=20,xy=[0,0])))
        result=module.audit(p,'sha')
        assert not result['passed']
        assert not result['checks']['final_image_coverage']
        assert not result['checks']['waypoint_coverage']
