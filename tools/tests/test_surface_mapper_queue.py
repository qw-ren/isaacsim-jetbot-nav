"""Regression for DDS RGB-D arrival ordering; no ROS or publishers."""
import ast
from pathlib import Path
from types import SimpleNamespace as NS
import unittest

SOURCE=Path(__file__).resolve().parents[2]/'ros2_ws/src/jetbot_semantic_nav/jetbot_semantic_nav/surface_mapper.py'


class SurfaceQueueTests(unittest.TestCase):
    def tick(self):
        tree=ast.parse(SOURCE.read_text())
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef))
        method=next(n for n in cls.body if isinstance(n,ast.FunctionDef)and n.name=='tick')
        env={'time':NS(monotonic=lambda:.5)}
        exec(compile(ast.Module(body=[method],type_ignores=[]),str(SOURCE),'exec'),env)
        return env['tick']

    def test_later_complete_frame_cannot_overtake_earlier_pending_rgbd(self):
        node=NS(pending=[({'stamp':4.},.1),({'stamp':3.},0.)],last=0.,
                rgb={4.:object()},depth={4.:object()},errors=[])
        self.tick()(node)
        self.assertEqual([p['stamp']for p,_ in node.pending],[3.,4.])
        self.assertEqual(node.last,0.)
        self.assertEqual(node.errors,[])

    def test_expired_missing_frame_is_explicitly_recorded(self):
        node=NS(pending=[({'stamp':3.},-1.)],last=0.,rgb={},depth={},errors=[])
        self.tick()(node)
        self.assertEqual(node.errors,['Missing synchronized RGB-D'])
        self.assertEqual(node.pending,[])


if __name__=='__main__':unittest.main()
