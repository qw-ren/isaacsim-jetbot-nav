import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from surface_object_map import SurfaceMap, depth_component


def patch(x=0., track=1, feature=(1.,0.), category='box'):
    points=np.array([[x+i*.03,j*.03,1.] for i in range(8)for j in range(8)])
    return dict(points=points,feature=np.array(feature),class_name=category,confidence=.9,
        camera_xyz=[0.,0.,0.],camera_forward=[0.,0.,1.],track_id=track,bbox=[0,0,8,8])


class SurfaceAssociationTests(unittest.TestCase):
    def test_revisit_with_new_image_track_preserves_map_identity_and_reload(self):
        store=SurfaceMap();first=store.update([patch()],1.)[0]['object_id']
        event=store.update([patch(.02,track=99)],20.)[0]
        self.assertEqual(event['object_id'],first)
        self.assertEqual(event['decision'],'geometry_and_appearance_match')
        with tempfile.TemporaryDirectory()as folder:
            path=Path(folder)/'map'
            store.save(path,dict(source_dataset='synthetic_fixture',uses_robot_truth=False,uses_usd_object_labels=False))
            restored=SurfaceMap.load(path)
            self.assertEqual(restored.update([patch(.01,track=71)],40.)[0]['object_id'],first)

    def test_region_navigation_requires_support_keeps_anchor_and_real_freshness(self):
        store=SurfaceMap();store.update([patch()],1.)
        self.assertEqual(store.navigation_rows(1.),[])
        store.update([patch(.02)],2.);store.update([patch(.04)],3.)
        first=store.navigation_rows(3.)[0]
        store.update([patch(.1,track=999)],4.)
        current=store.navigation_rows(4.)[0]
        self.assertEqual(first['position_xy'],current['position_xy'])
        self.assertEqual(current['identity_scope'],'semantic_region')
        self.assertEqual(current['last_seen'],4.)
        self.assertEqual(store.navigation_rows(50.),[])
        with tempfile.TemporaryDirectory()as folder:
            path=Path(folder)/'map'
            store.save(path,dict(source_dataset='fixture',uses_robot_truth=False,uses_usd_object_labels=False))
            self.assertEqual(SurfaceMap.load(path).navigation_rows(4.)[0],current)

    def test_persistent_map_retains_old_evidence_and_rejects_wrong_coordinate_binding(self):
        store=SurfaceMap();store.session_id='survey'
        for stamp in (100.,101.,102.):store.update([patch()],stamp)
        original=store.navigation_rows(200.,persistent=True)[0]
        self.assertEqual(original['last_seen'],102.)
        self.assertEqual(original['observation_session'],'survey')
        self.assertEqual(store.navigation_rows(200.),[])
        with tempfile.TemporaryDirectory()as folder:
            path=Path(folder)/'map';binding={'planning_map_sha256':'fixture','translation':[0,0,0]}
            store.save(path,dict(source_dataset='fixture',uses_robot_truth=False,uses_usd_object_labels=False,map_binding=binding))
            with self.assertRaises(ValueError):SurfaceMap.load_bound(path,{'planning_map_sha256':'other'},'reload')
            loaded=SurfaceMap.load_bound(path,binding,'reload')
            self.assertEqual(loaded.navigation_rows(1.,persistent=True)[0],original)
            loaded.update([patch(.01,track=88)],1.)
            updated=loaded.navigation_rows(1.,persistent=True)[0]
            self.assertEqual(updated['object_id'],original['object_id'])
            self.assertEqual(updated['position_xy'],original['position_xy'])
            self.assertEqual(updated['last_seen'],1.)
            self.assertEqual(updated['observation_session'],'reload')

    def test_same_track_or_color_cannot_merge_distant_objects(self):
        store=SurfaceMap();store.update([patch()],1.)
        store.update([patch(3.,track=1)],2.)
        self.assertEqual(len(store.objects),2)

    def test_geometry_without_appearance_agreement_does_not_merge(self):
        store=SurfaceMap();store.update([patch()],1.)
        store.update([patch(.01,feature=(0.,1.))],2.)
        self.assertEqual(len(store.objects),2)

    def test_ambiguous_match_is_deferred_not_forced(self):
        store=SurfaceMap();store.update([patch(),patch(.02)],1.)
        event=store.update([patch(.01)],2.)[0]
        self.assertEqual(event['decision'],'ambiguous_deferred')
        self.assertEqual(len(store.objects),2)

    def test_rgbd_uses_only_measured_foreground_and_estimated_transform(self):
        rgb=np.full((20,20,3),120,np.uint8);depth=np.full((20,20),5.,np.float32)
        depth[4:16,4:16]=2.
        k=np.array([[10.,0,10],[0,10,10],[0,0,1]])
        transform=np.eye(4);transform[0,3]=7.
        result=depth_component(rgb,depth,k,transform,dict(bbox=[1,1,19,19],class_name='box',confidence=.9))
        self.assertFalse(result['instance_mask'])
        np.testing.assert_allclose(result['points'][:,2],2.)
        self.assertGreater(result['points'][:,0].mean(),6.)
        with self.assertRaises(ValueError):depth_component(rgb,np.zeros_like(depth),k,transform,dict(bbox=[1,1,19,19]))

    def test_reject_time_reversal_truth_and_corrupt_arrays(self):
        store=SurfaceMap();store.update([patch()],1.)
        with self.assertRaises(ValueError):store.update([patch()],.5)
        with tempfile.TemporaryDirectory()as folder:
            path=Path(folder)/'map'
            with self.assertRaises(ValueError):store.save(path,dict(source_dataset='fixture',uses_robot_truth=True,uses_usd_object_labels=False))
            self.assertFalse(path.exists())
            store.save(path,dict(source_dataset='fixture',uses_robot_truth=False,uses_usd_object_labels=False))
            with(path/'arrays.npz').open('ab')as f:f.write(b'corrupt')
            with self.assertRaises(ValueError):SurfaceMap.load(path)


if __name__=='__main__':unittest.main()
