"""Replay captured map observations through an isolated planar store candidate."""
import argparse
import importlib.util
import json
from pathlib import Path

ap = argparse.ArgumentParser(description=__doc__)
ap.add_argument('--module', type=Path, required=True)
ap.add_argument('--observations', type=Path, required=True)
args = ap.parse_args()
spec = importlib.util.spec_from_file_location('candidate_planar_map', args.module)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
store = module.PlanarObjectStore()
packets = 0
for line in args.observations.open():
    row = json.loads(line)
    store.update(row, row['stamp'], row['stamp'])
    packets += 1
print(json.dumps(dict(packets=packets, rejected_spatial_jumps=store.rejected_spatial_jumps)))
