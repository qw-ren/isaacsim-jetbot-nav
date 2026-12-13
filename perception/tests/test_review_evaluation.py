import importlib.util
from pathlib import Path
import sys


def module():
    root=Path(__file__).resolve().parents[2]/'experiments/vision_quality_data_20261208'
    spec=importlib.util.spec_from_file_location('review_evaluation',root/'evaluate_assisted_review.py')
    result=importlib.util.module_from_spec(spec)
    sys.path.insert(0,str(root))
    try: spec.loader.exec_module(result)
    finally: sys.path.pop(0)
    return result


def test_review_evaluation_duplicate_and_wrong_class_do_not_match():
    m=module();gt=[dict(class_id=2,bbox=[0,0,10,10])]
    p=dict(class_id=2,bbox=[0,0,10,10],confidence=.9)
    s=m.score([p,p],gt)['box']
    assert s==dict(tp=1,fp=1,fn=0,support=1)
    scores=m.score([dict(p,class_id=0)],gt)
    assert scores['box']['fn']==1 and scores['shelf']['fp']==1


def test_review_evaluation_threshold_and_absent_class_metrics():
    m=module();gt=[dict(class_id=8,bbox=[0,0,10,10])]
    scores=m.score([dict(class_id=8,bbox=[0,0,10,10],confidence=.24)],gt)
    summary=m.aggregate([scores])
    assert summary['forklift']['fn']==1 and summary['forklift']['recall']==0
    assert summary['person']['recall'] is None and summary['person']['precision'] is None
