import importlib.util,unittest
from pathlib import Path
import numpy as np
spec=importlib.util.spec_from_file_location('exporter',Path(__file__).resolve().parents[1]/'export_semantic_rgbd.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
class PoseTests(unittest.TestCase):
    def pose(self,t,q=None):return dict(stamp=t,xyz=[t,0.,0.],xyzw=q or [0.,0.,0.,1.])
    def test_translation_and_camera_mount_composition(self):
        tr=m.interpolate(self.pose(1.),self.pose(1.2),1.1)
        mount=np.eye(4);mount[:3,3]=[.1,0,.2]
        np.testing.assert_allclose((tr@mount)[:3,3],[1.2,0,.2])
    def test_shortest_arc_and_quaternion_sign(self):
        q=[0,0,np.sin(np.pi/4),np.cos(np.pi/4)]
        a=m.interpolate(self.pose(1.),self.pose(1.2,q),1.1)
        b=m.interpolate(self.pose(1.),self.pose(1.2,[-v for v in q]),1.1)
        np.testing.assert_allclose(a,b)
        np.testing.assert_allclose(a[:3,:3]@[1,0,0],[2**-.5,2**-.5,0],atol=1e-8)
    def test_reject_extrapolation_duplicate_and_large_gap(self):
        for a,b,t in [(1.,1.2,.9),(1.,1.2,1.3),(1.,1.,1.),(1.,2.,1.5)]:
            with self.assertRaises(ValueError):m.interpolate(self.pose(a),self.pose(b),t)
    def test_optical_axes_round_trip(self):
        mount=np.eye(4);mount[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
        mount[:3,3]=[.14,0,.2];point=np.array([0.,0.,2.,1.])
        np.testing.assert_allclose(mount@point,[2.14,0,.2,1])
        np.testing.assert_allclose(np.linalg.inv(mount)@(mount@point),point)
    def test_exact_acquisition_pose_without_extrapolating_probe(self):
        import tempfile,json
        from PIL import Image
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);case=root/'case';frames=root/'frames';case.mkdir();frames.mkdir()
            contract=dict(width=2,height=2,k=[[1,0,1],[0,1,1],[0,0,1]],mounts={'jetbot/camera_optical':dict(R=np.eye(3).tolist(),T=[0,0,0])})
            (case/'camera_contract.json').write_text(json.dumps(contract))
            # Exact acquisition TF must work even with no sparse probe file.
            self.assertFalse((case/'localization_probe.jsonl').exists())
            Image.new('RGB',(2,2)).save(frames/'one.png');np.savez(frames/'one.npz',depth=np.ones((2,2),np.float32))
            evidence=dict(T_output_camera_optical=np.eye(4).tolist(),pose_frame_id='map',pose_stamp=2.,pose_source='acquisition_time_estimated_tf')
            row=dict(file='one',rgb_stamp=2.,depth_stamp=2.,depth_encoding='32FC1',packet=dict(stamp=2.,diagnostics=evidence))
            (frames/'frames.jsonl').write_text(json.dumps(row))
            result=m.export(case,frames,root/'out')
            self.assertEqual(len(result['frames']),1)
            self.assertFalse(result['frames'][0]['pose_interpolated'])
            self.assertFalse(result['uses_robot_truth'])
            evidence['pose_source']='truth';row['packet']['diagnostics']=evidence
            (frames/'frames.jsonl').write_text(json.dumps(row))
            result=m.export(case,frames,root/'rejected')
            self.assertFalse(result['frames'])
            self.assertIn('provenance',result['rejected'][0]['reason'])
if __name__=='__main__':unittest.main()
