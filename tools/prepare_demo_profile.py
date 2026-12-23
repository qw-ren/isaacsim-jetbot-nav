#!/usr/bin/env python3
"""Create an isolated override from recorded settings; never launches a simulator."""
import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scenario', choices=['static-ppo', 'static-dwb', 'dynamic-b-dwb', 'semantic-reload'])
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--region-map', type=Path)
    args = parser.parse_args()
    cfg = json.loads((ROOT/'experiments/release_20261223/profiles'/f'{args.scenario}.json').read_text())
    cfg['visualization'].update(headless=False, viewport_size=[640, 360], observer_capture_hz=2.5)
    if args.scenario == 'static-ppo':
        received = ROOT/'experiments/ppo_native_20261221/received'
        model = received/'model/V67_selected_20000.pt'
        if not model.is_file():
            parser.error('Restore the exact V67 checkpoint from the matching Release first')
        cfg['ppo_candidate'].update(entry=str(ROOT/'experiments/ppo_native_20261221/integration/candidate_entry.py'), checkpoint=str(model))
    if args.scenario == 'semantic-reload':
        if args.region_map is None or not args.region_map.is_dir():
            parser.error('--region-map must name the saved region map directory on this machine')
        cfg['semantic']['load_region_map'] = str(args.region_map.resolve())
        cfg['semantic']['mapping_updates_enabled'] = False
    cfg['scope'] = 'Relocated recorded 20261223 profile; unchanged gates/precision. '+cfg.get('scope', '')
    # Remaining cloud dependencies/priors are deliberately explicit, not guessed.
    with args.output.open('x') as stream:
        stream.write(json.dumps(cfg, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(dict(output=str(args.output), scenario=args.scenario, launches_simulator=False,
                         external_paths_require_review=True, motion_gate_unchanged=True)))

if __name__ == '__main__':
    main()
