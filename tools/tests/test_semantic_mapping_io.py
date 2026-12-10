import json
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from semantic_mapping_io import (rigid_transform, transform_points, masked_surface_points,
                                 save_object_archive,load_object_archive,checked_path,PosedRGBD,
                                 algorithm_pose_sequence)
from audit_target_visibility import visibility


class MappingIOTests(unittest.TestCase):
    def frame(self):
        return dict(depth=np.full((9,9),2.,np.float32),k=np.array([[4.,0,4],[0,4.,4],[0,0,1]]),
                    T_map_camera=np.eye(4))

    def test_optical_backprojection_and_map_composition(self):
        frame=self.frame();frame['T_map_camera'][:3,3]=[10,20,30]
        mask=np.zeros((9,9),bool);mask[4,4]=True
        np.testing.assert_allclose(masked_surface_points(frame,mask,min_points=1),[[10,20,32]])

    def test_no_unknown_depth_invention_or_numeric_mask(self):
        frame=self.frame();frame['depth'][:]=0
        with self.assertRaises(ValueError):masked_surface_points(frame,np.ones((9,9),bool))
        with self.assertRaises(ValueError):masked_surface_points(frame,np.ones((9,9),np.uint8))
        with self.assertRaises(ValueError):masked_surface_points(frame,np.ones((8,9),bool))

    def test_first_camera_relative_pose_keeps_map_origin(self):
        first=np.eye(4);first[:3,:3]=[[0,0,1],[-1,0,0],[0,-1,0]]
        first[:3,3]=[1,6,.2];second=first.copy();second[0,3]+=2
        class Dataset:
            def __len__(self):return 2
            def load(self,index):return dict(T_map_camera=[first,second][index])
        relative,origin=algorithm_pose_sequence(Dataset())
        np.testing.assert_allclose(relative[0],np.eye(4))
        np.testing.assert_allclose(origin[None,:,:]@relative,np.stack([first,second]))
        absolute,origin=algorithm_pose_sequence(Dataset(),relative_to_first=False)
        np.testing.assert_allclose(absolute,np.stack([first,second]))
        np.testing.assert_allclose(origin,np.eye(4))

    def test_reject_reflection_and_scaling(self):
        for value in (-1,2,float('nan')):
            t=np.eye(4);t[0,0]=value
            with self.assertRaises(ValueError):rigid_transform(t)

    def test_persistent_identity_and_relative_origin_restoration(self):
        obj=dict(object_id='fixture:object7',class_name='synthetic_fixture',
                 surface_points=[[0,0,2],[1,0,2]],visual_feature=[3,4],observation_stamps=[1.,2.])
        origin=np.eye(4);origin[:3,:3]=[[0,-1,0],[1,0,0],[0,0,1]];origin[:3,3]=[10,20,0]
        with tempfile.TemporaryDirectory()as temp:
            path=Path(temp)/'map'
            save_object_archive(path,[obj],origin,dict(algorithm='synthetic_test',source_dataset='fixture',feature_model='synthetic_fixture',
                uses_robot_truth=False,uses_usd_object_labels=False))
            meta,objects=load_object_archive(path)
            self.assertEqual(objects[0]['object_id'],'fixture:object7')
            self.assertFalse(meta['navigation_input']);self.assertFalse(meta['validated_physical_identity'])
            np.testing.assert_allclose(objects[0]['surface_points'],[[10,20,2],[10,21,2]])
            np.testing.assert_allclose(objects[0]['visual_feature'],[.6,.8])
            self.assertEqual(objects[0]['observation_stamps'],[1.,2.])
            with self.assertRaises(FileExistsError):save_object_archive(path,[obj],origin,meta['provenance'])
            with (path/'objects.npz').open('ab')as f:f.write(b'changed')
            with self.assertRaises(ValueError):load_object_archive(path)

    def test_truth_and_duplicate_ids_rejected_before_writing(self):
        obj=dict(object_id='x',class_name='fixture',surface_points=[[0,0,1]],visual_feature=[1],observation_stamps=[1.])
        provenance=dict(algorithm='fixture',source_dataset='fixture',feature_model='synthetic_fixture',uses_robot_truth=False,uses_usd_object_labels=False)
        with tempfile.TemporaryDirectory()as temp:
            path=Path(temp)/'map'
            with self.assertRaises(ValueError):save_object_archive(path,[obj,obj],np.eye(4),provenance)
            self.assertFalse(path.exists())
            with self.assertRaises(ValueError):save_object_archive(path,[obj],np.eye(4),dict(provenance,uses_robot_truth=True))
            self.assertFalse(path.exists())

    def test_dataset_hash_and_frame_contract(self):
        import hashlib
        from PIL import Image
        with tempfile.TemporaryDirectory()as temp:
            root=Path(temp);Image.new('RGB',(2,2)).save(root/'rgb.png')
            np.save(root/'depth.npy',np.ones((2,2),np.float32));np.save(root/'pose.npy',np.eye(4))
            meta=dict(schema='jetbot.posed_rgbd',version=1,mapping_frame='map',relative_pose=False,
                uses_robot_truth=False,uses_usd_object_labels=False,pose_convention='T_map_camera_optical, column vectors',
                width=2,height=2,intrinsics=np.eye(3).tolist(),
                frames=[dict(index=0,stamp=1.,rgb='rgb.png',depth='depth.npy',pose='pose.npy')])
            (root/'DATASET.json').write_text(json.dumps(meta))
            def checksum():
                (root/'files.sha256').write_text(''.join(hashlib.sha256(p.read_bytes()).hexdigest()+'  '+p.name+'\n'
                    for p in root.iterdir()if p.name!='files.sha256'))
            checksum();dataset=PosedRGBD(root);self.assertEqual(len(dataset),1)
            np.testing.assert_allclose(dataset.load(0)['T_map_camera'],np.eye(4))
            np.save(root/'pose.npy',np.eye(4)*2)
            with self.assertRaises(ValueError):PosedRGBD(root)
            checksum()
            with self.assertRaises(ValueError):PosedRGBD(root).load(0)
            meta['relative_pose']=True;(root/'DATASET.json').write_text(json.dumps(meta));checksum()
            with self.assertRaises(ValueError):PosedRGBD(root)

    def test_path_escape_rejected(self):
        with self.assertRaises(ValueError):checked_path(Path('/tmp/example'),'../elsewhere')
        with self.assertRaises(ValueError):checked_path(Path('/tmp/example'),'/tmp/example/same')

    def test_depth_visibility_states_are_not_identity(self):
        frame=self.frame()
        self.assertEqual(visibility(frame,[0,0,2])['state'],'surface_depth_consistent')
        self.assertEqual(visibility(frame,[0,0,3])['state'],'possible_foreground_occlusion')
        self.assertEqual(visibility(frame,[0,0,1])['state'],'depth_support_mismatch')
        self.assertEqual(visibility(frame,[0,0,-1])['state'],'behind_camera')
        self.assertEqual(visibility(frame,[10,0,1])['state'],'outside_image')
        frame['depth'][:]=0
        self.assertEqual(visibility(frame,[0,0,2])['state'],'insufficient_depth')

if __name__=='__main__':unittest.main()
