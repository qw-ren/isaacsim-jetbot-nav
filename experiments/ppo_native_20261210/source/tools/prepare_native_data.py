"""Verify handoff and prepare compact lossless scan/context fixtures. No ROS."""
import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path
import sys
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'rl/deployment'))
from native_scan_contract import sector_statistics, encode, CONTRACT_ID
from ppo_policy_core import scan_to_sectors as frozen_sectors, file_sha256


def restore_scan(source):
    data = source['data']
    kinds = source['invalid_encoding']
    if len(data['ranges']) != len(kinds):
        raise ValueError('Range/invalid encoding length mismatch')
    ranges = np.asarray([np.nan if k == 'nan' else np.inf if k == 'positive_inf' else
                         -np.inf if k == 'negative_inf' else v
                         for v, k in zip(data['ranges'], kinds)], dtype=float)
    valid = np.isfinite(ranges) & (ranges >= data['range_min']) & (ranges <= data['range_max'])
    if not np.array_equal(valid, source['valid_mask']) or not np.array_equal(np.isfinite(ranges), source['finite_mask']):
        raise ValueError('Lossless mask check failed')
    if len(ranges) != 1440 or data['header']['frame_id'] != 'chassis':
        raise ValueError('Not the actual native 1440-ray chassis scan')
    return data, ranges, valid


def seconds(stamp):
    return stamp['sec']+stamp['nanosec']*1e-9


def prepare(handoff, output):
    entries = json.loads((handoff/'MANIFEST.json').read_text(encoding='utf-8'))['files']
    for entry in entries:
        path = handoff/entry['path']
        if not path.is_file() or path.stat().st_size != entry['bytes'] or file_sha256(path) != entry['sha256']:
            raise ValueError('Handoff manifest mismatch: '+entry['path'])
    groups = json.loads((handoff/'RUN_GROUPS_AND_COVERAGE.json').read_text(encoding='utf-8'))
    if sorted(g['split'] for g in groups) != ['holdout', 'train_candidate']:
        raise ValueError('Expected disjoint whole-run train/holdout groups')
    output.mkdir(parents=True, exist_ok=False)
    summary = {'verified_manifest_files': len(entries), 'contract_id': CONTRACT_ID, 'runs': []}
    for group in groups:
        split = group['split']; run = handoff/'runs'/group['case_id']
        masks, stamps, ranges_all = [], [], []
        geometry = None
        counts = []
        with (run/'ppo_capture/raw.jsonl').open(encoding='utf-8') as stream:
            for line in stream:
                source = json.loads(line)
                if source['kind'] != 'scan':
                    continue
                scan, ranges, mask = restore_scan(source)
                geo = {k: scan[k] for k in ('angle_min','angle_increment','range_min','range_max')}
                if geometry is not None and geo != geometry:
                    raise ValueError('Scan geometry changed within run')
                geometry = geo
                # Mask augmentation uses canonical float64 -pi/1440 grid. Ensure
                # the float32 ROS metadata maps each ray to the same sector.
                raw_norm, raw_cov, *_ = sector_statistics(ranges, **geo)
                canonical = encode(ranges, (0., 0.), (0., 0.))
                np.testing.assert_array_equal(raw_norm, canonical[:72])
                np.testing.assert_array_equal(raw_cov, canonical[72:144])
                frozen_norm, frozen_cov = frozen_sectors(ranges, **geo)
                counts.append(dict(v1_known=int(np.count_nonzero(frozen_cov)),
                                   v2_observed=int(np.count_nonzero(raw_cov)),
                                   fraction=float(mask.mean()),
                                   partially_observed=int(np.count_nonzero((raw_cov > 0) & (raw_cov < 1))),
                                   partial_obstacle_lost_by_v1=bool(np.any((raw_cov > 0) & (frozen_cov == 0) & (raw_norm*5 <= .4)))))
                masks.append(mask); ranges_all.append(ranges); stamps.append(seconds(scan['header']['stamp']))
        metadata = dict(case_id=group['case_id'], split=split, geometry=geometry,
                        source_raw_sha256=file_sha256(run/'ppo_capture/raw.jsonl'),
                        source_aligned_sha256=file_sha256(run/'ppo_capture/aligned.jsonl'),
                        sensor_source=group['source'], navigation_succeeded=group['navigation_succeeded'],
                        native_status=group['native_status'])
        np.savez_compressed(output/(split+'_scans.npz'), valid_masks=np.stack(masks),
                            stamps=np.asarray(stamps), ranges=np.stack(ranges_all),
                            metadata=json.dumps(metadata))
        aligned_count = 0
        context_digest = hashlib.sha256()
        # Binary copy preserves the original newline bytes on Windows as well.
        with (run/'ppo_capture/aligned.jsonl').open('rb') as source, gzip.open(output/(split+'_aligned.jsonl.gz'),'wb') as out:
            for line in source:
                row = json.loads(line)
                if row['truth_input'] is not False:
                    raise ValueError('Truth must not enter captured PPO inputs')
                out.write(line); context_digest.update(line); aligned_count += 1
        if context_digest.hexdigest() != metadata['source_aligned_sha256']:
            raise ValueError('Aligned context bytes changed during compression')
        (output/(split+'_CASE.json')).write_bytes((run/'CASE.json').read_bytes())
        summary['runs'].append(dict(metadata, scans=len(masks), aligned=aligned_count,
            v1_known_min=min(c['v1_known'] for c in counts), v1_known_max=max(c['v1_known'] for c in counts),
            v2_observed_min=min(c['v2_observed'] for c in counts), v2_observed_max=max(c['v2_observed'] for c in counts),
            ray_fraction_min=min(c['fraction'] for c in counts), ray_fraction_max=max(c['fraction'] for c in counts),
            frames_with_partial_close_return=sum(c['partial_obstacle_lost_by_v1'] for c in counts),
            incomplete_frames=sum(c['v1_known'] < 72 for c in counts)))
    (output/'DATASET.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
    print(json.dumps(summary,ensure_ascii=False,indent=2))


if __name__ == '__main__':
    p=argparse.ArgumentParser(); p.add_argument('--handoff',type=Path,required=True); p.add_argument('--output',type=Path,required=True)
    a=p.parse_args(); prepare(a.handoff,a.output)
