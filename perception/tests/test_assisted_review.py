import copy
import hashlib
import importlib.util
from pathlib import Path
import tempfile

ROOT=Path(__file__).resolve().parents[2]/'experiments/vision_quality_data_20261208'


def load(name):
    spec=importlib.util.spec_from_file_location(name,ROOT/(name+'.py'))
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


def test_assisted_suggestions_require_explicit_confirmation():
    m=load('export_reviewed')
    with tempfile.TemporaryDirectory() as td:
        root=Path(td);(root/'raw.png').write_bytes(b'image')
        row=dict(image='raw.png',sha256=hashlib.sha256(b'image').hexdigest(),width=320,height=240,
                 source_group='trial',split_role='holdout_candidate',status='unreviewed',reviewer='',reviewed_at=None,
                 boxes=[dict(class_id=8,bbox=[1,2,30,40],ignore=False,provenance='model_suggestion',
                             model_sha256='a'*64,confidence=.8,original_prediction=dict(class_id=8,bbox=[1,2,30,40]))])
        manifest={'raw.png':copy.deepcopy(row)}
        data=dict(schema='atongmu.human_annotations.v1',classes=m.CLASSES,images=[row])
        errors,_,_,reviewed,pending=m.check(data,manifest,root)
        assert not errors and not reviewed and len(pending)==1
        row.update(status='human_reviewed',reviewer='test',reviewed_at='2026-12-11')
        assert m.check(data,manifest,root)[0]
        row['boxes'][0]['provenance']='human_confirmed_model'
        result=m.check(data,manifest,root)
        assert not result[0] and len(result[3])==1 and not result[4]
        row['boxes'][0]['model_sha256']='invalid'
        assert m.check(data,manifest,root)[0]


def test_assisted_selection_preserves_random_sample_and_budget():
    m=load('build_assisted_review')
    rows=[dict(stamp=i*2.,forklift_any_model=i%11==0,disagreement=i/104) for i in range(104)]
    chosen=m.select(rows)
    assert len(chosen)==20 and len(set(chosen))==20
    assert sum(v=='随机抽查' for v in chosen.values())==8
    assert chosen==m.select(rows)


def test_assisted_disagreement_matches_one_to_one():
    m=load('build_assisted_review')
    box=dict(class_id=2,confidence=.9,bbox=[0,0,10,10])
    assert m.disagreement([box],[box])==0
    assert m.disagreement([],[])==0
    assert m.disagreement([box],[])==1
    assert 0<m.disagreement([box,box],[box])<1
