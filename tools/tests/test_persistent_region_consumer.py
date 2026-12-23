"""Persistence is evidence memory, never permission to ignore transport loss."""
import ast
import copy
from pathlib import Path
import threading
import time
from types import SimpleNamespace as NS
import unittest

SOURCE=Path(__file__).resolve().parents[2]/'ros2_ws/src/jetbot_semantic_nav/jetbot_semantic_nav/manager.py'


def consumer():
    tree=ast.parse(SOURCE.read_text())
    manager=next(n for n in tree.body if isinstance(n,ast.ClassDef)and n.name=='Manager')
    method=next(n for n in manager.body if isinstance(n,ast.FunctionDef)and n.name=='active_objects')
    scope={'time':time,'copy':copy}
    exec(compile(ast.Module(body=[method],type_ignores=[]),str(SOURCE),'exec'),scope)
    return scope['active_objects']


class PersistentConsumerTests(unittest.TestCase):
    def node(self,persistent=True):
        return NS(cfg={'persistent_regions':persistent,'object_ttl_s':5.},
            get_clock=lambda:NS(now=lambda:NS(nanoseconds=100_000_000_000)),
            lock=threading.Lock(),rows_wall=time.monotonic(),rows_stamp=100.,
            rows=[{'object_id':'stored','last_seen':1.}])

    def test_saved_target_outside_view_survives_with_original_observation_time(self):
        row=consumer()(self.node())[0]
        self.assertEqual(row['last_seen'],1.)
        self.assertEqual(consumer()(self.node(False)),[])

    def test_missing_publisher_or_old_transport_stamp_still_invalidates(self):
        node=self.node();node.rows_wall=time.monotonic()-10
        self.assertEqual(consumer()(node),[])
        node=self.node();node.rows_stamp=90.
        self.assertEqual(consumer()(node),[])
        node=self.node();node.rows_stamp=101.
        self.assertEqual(consumer()(node),[])


if __name__=='__main__':unittest.main()
