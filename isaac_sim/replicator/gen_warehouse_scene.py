"""Render candidate labels from the deployed warehouse; require semantic review."""
import argparse
import json
import math
import re
from pathlib import Path

from isaacsim import SimulationApp

CLASSES = ['shelf', 'wall', 'box', 'pallet', 'barrier', 'cart', 'sign', 'person', 'forklift']
RULES = [('forklift', r'^Forklift(?:_\d+)?$'), ('box', r'^SM_CardBox'),
         ('pallet', r'^SM_Palette'), ('cart', r'^SM_Pushcart'),
         ('wall', r'^SM_WallA'), ('sign', r'^(SM_Sign|S_AisleSign)'),
         ('shelf', r'^SM_RackShelf')]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', required=True)
    parser.add_argument('--output', required=True)
    parser.add_argument('--frames', type=int, default=12)
    args = parser.parse_args()
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=False)
    app = SimulationApp({'headless': True})
    try:
        import omni.usd
        import omni.replicator.core as rep
        from pxr import Usd, UsdGeom, Gf
        from isaacsim.core.utils.semantics import remove_all_semantics, add_update_semantics
        from gen_dataset import _build_writer_class, _prim_from_item, _look_at_matrix
        if not omni.usd.get_context().open_stage(args.scene):
            raise RuntimeError('Cannot open scene')
        for _ in range(20):
            app.update()
        stage = omni.usd.get_context().get_stage()
        if UsdGeom.GetStageUpAxis(stage) != 'Z':
            raise RuntimeError('Expected Z-up deployed warehouse')
        meters = UsdGeom.GetStageMetersPerUnit(stage)
        # Nested asset labels can otherwise produce composite classes/part boxes.
        for root in stage.GetPseudoRoot().GetChildren():
            remove_all_semantics(root, recursive=True)
        mapped, ambiguous, forklift = [], [], []
        chosen = []
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ['default', 'render'])
        for prim in stage.Traverse():
            path = str(prim.GetPath())
            if any(path.startswith(p + '/') for p in chosen):
                continue
            label = next((c for c, pattern in RULES if re.match(pattern, prim.GetName(), re.I)), None)
            if label:
                add_update_semantics(prim, label)
                chosen.append(path)
                bounds = cache.ComputeWorldBound(prim).ComputeAlignedRange()
                mapped.append({'prim': path, 'class': label, 'min': list(bounds.GetMin()), 'max': list(bounds.GetMax())})
                if label == 'forklift':
                    forklift.append((bounds.GetMidpoint(), bounds.GetMin()[2]))
                if label == 'shelf':
                    ambiguous.append({'prim': path, 'reason': 'RackShelf component may not equal a complete rack instance'})
            elif re.search(r'RackFrame|CardBox|Forklift|Palette|Traffic|Person', prim.GetName(), re.I):
                ambiguous.append({'prim': path, 'reason': 'Unmapped candidate target; review required'})
        audit = {'scene': str(Path(args.scene).resolve()), 'classes': CLASSES, 'meters_per_unit': meters,
                 'mapped': mapped, 'review_required': ambiguous, 'status': 'candidate_only',
                 'training_ready': False, 'reason': 'Scene object boundaries and unknown targets require review'}
        (out / 'semantic_audit.json').write_text(json.dumps(audit, indent=2), encoding='utf8')
        print('MAPPED', len(mapped), 'FORKLIFTS', len(forklift), 'REVIEW', len(ambiguous), flush=True)
        if not forklift:
            raise RuntimeError('No whole forklift prim found; inspect semantic_audit.json')
        rep.create.light(light_type='Dome', intensity=1000.0)
        rep.create.light(light_type='Distant', intensity=1500.0, rotation=(45, 0, 45))
        camera = rep.create.camera(focal_length=6.687, name='QualityCamera')
        camera_prim = _prim_from_item(camera, 'QualityCamera')
        for child in Usd.PrimRange(camera_prim):
            if child.GetTypeName() == 'Camera':
                UsdGeom.Camera(child).GetHorizontalApertureAttr().Set(20.955)
        product = rep.create.render_product(camera, (320, 240))
        registry = getattr(rep, 'WriterRegistry', None) or rep.writers
        registry.register(_build_writer_class())
        writer = registry.get('YoloDatasetWriter')
        writer.initialize(output_dir=str(out), class_names=CLASSES, max_occlusion=1.0, image_format='png')
        writer.attach([product])
        for _ in range(8):
            app.update()
        for child in Usd.PrimRange(camera_prim):
            if child.GetTypeName() == 'Camera':
                UsdGeom.Xformable(child).ClearXformOpOrder()
        views = []
        for index in range(args.frames):
            center, ground_z = forklift[index % len(forklift)]
            # Candidate aisle viewpoints near the deployment start, not a circle
            # through shelf geometry. Each still requires image/visibility review.
            positions = [(0, 6), (1, 6), (2, 6), (0, 8), (1, 8), (2, 8)]
            x, y = positions[index % len(positions)]
            eye = Gf.Vec3d(x / meters, y / meters, ground_z + .2 / meters)
            target = Gf.Vec3d(center[0], center[1], ground_z + .7 / meters)
            UsdGeom.Xformable(camera_prim).MakeMatrixXform().Set(_look_at_matrix(eye, target))
            rep.orchestrator.step(rt_subframes=16)
            views.append({'image': f'{index:06d}.png', 'eye': list(eye), 'target': list(target)})
        writer.detach()
        product.destroy()
        (out / 'views.json').write_text(json.dumps(views, indent=2), encoding='utf8')
        print('WRITTEN', writer.written, 'OUTPUT', str(out), flush=True)
    finally:
        app.close()


if __name__ == '__main__':
    main()
