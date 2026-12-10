"""Offline validation of the aisle-only Isaac training fixture split/jitter."""
import copy
import json
from pathlib import Path
import numpy as np

from first_run_core import plan

ROOT = Path(__file__).resolve().parent
FIXTURE_DIR = ROOT/'aisle30_fixtures'
WAREHOUSE = ROOT/'upstream/isaac_sim/warehouse'
with np.load(WAREHOUSE/'scenes/base_map.npz', allow_pickle=False) as data:
    RES = float(data['res'][0]); ORIGIN = data['origin'].copy()
    FREE = data['interior'] & ~data['fixed_occ']
MANIFEST = json.loads((FIXTURE_DIR/'MANIFEST.json').read_text(encoding='utf-8'))
CASES = {row['id']: json.loads((FIXTURE_DIR/row['file']).read_text(encoding='utf-8'))
         for row in MANIFEST['cases']}
EVAL_IDS = {'05_single_orig_pos', '07_single_adj_pos', '12_same_orig_neg',
            '19_same_adj_pos', '23_stagger_orig_pos', '27_stagger_adj_pos'}
TRAIN_IDS = set(CASES)-EVAL_IDS


def box_on_fixed_free(box):
    cx, cy = box
    for x in np.linspace(cx-.35, cx+.35, 9):
        for y in np.linspace(cy-.25, cy+.25, 7):
            ix, iy = np.floor((np.array((x, y))-ORIGIN)/RES).astype(int)
            if not (0 <= iy < FREE.shape[0] and 0 <= ix < FREE.shape[1] and FREE[iy, ix]):
                return False
    return True


def main():
    assert len(CASES) == 30 and len(EVAL_IDS) == 6 and TRAIN_IDS.isdisjoint(EVAL_IDS)
    assert {'06_single_adj_neg','08_single_adj_neg','10_single_adj_neg','18_same_adj_neg'} <= TRAIN_IDS
    rng = np.random.default_rng(20261205)
    checked = 0
    for _ in range(256):
        base = CASES[sorted(TRAIN_IDS)[int(rng.integers(len(TRAIN_IDS)))]]
        fx = copy.deepcopy(base)
        dx, dy = float(rng.uniform(-.025,.025)), float(rng.uniform(-.12,.12))
        fx['start'][0] += dx; fx['start'][1] += dy
        fx['goal'][0] += dx; fx['goal'][1] += dy
        fx['boxes'] = [[x+dx,y+dy] for x,y in fx['boxes']]
        plan(WAREHOUSE/'scenes/base_map.npz', fx['start'][:2], fx['goal'])
        assert all(box_on_fixed_free(b) for b in fx['boxes']), fx['id']
        checked += 1
    print(f'PASS: train/eval split contains {len(TRAIN_IDS)}/{len(EVAL_IDS)} fixtures; {checked} jittered routes and box footprints remain on free fixed-map cells.')


if __name__ == '__main__': main()
