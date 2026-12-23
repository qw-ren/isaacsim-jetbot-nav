import copy,unittest,math
from jetbot_semantic_nav.planar_objects import VisualMap,point_approaches,validate_point,observer_retreat_approaches
from jetbot_semantic_nav.core import distance_to_object


def packet(sequence,stamp,rows=None,session='test'):
    if rows is None:rows=[dict(track_id=1,class_name='pallet',confidence=.9,position_xy=[3.,0.],
        position_reference='visible_surface',range_m=3.,localization_method='depth')]
    rows=copy.deepcopy(rows)
    for r in rows:r['object_id']='vision:%s:%d'%(session,r['track_id'])
    return dict(schema='atongmu.planar_observations',version=1,source='vision',frame_id='map',
                session_id=session,sequence=sequence,stamp=stamp,objects=rows)


class VisualMapTests(unittest.TestCase):
    def confirmed(self):
        s=VisualMap()
        for n in range(3):r=s.update(packet(n,1.+n*.2),1.+n*.2,10.+n*.2,[0.,0.])
        return s,r

    def test_confirmation_surface_geometry_and_reassociation(self):
        s,r=self.confirmed();self.assertEqual(len(r['objects']),1);o=r['objects'][0]
        self.assertNotIn('dimensions',o);self.assertNotIn('position',o);validate_point(o)
        p=packet(3,1.6);p['objects'][0].update(track_id=9,object_id='vision:test:9')
        r=s.update(p,1.6,10.6,[0.,0.]);self.assertEqual(r['objects'][0]['object_id'],o['object_id'])
        self.assertFalse(r['geometry_complete'])

    def test_empty_frame_memory_then_both_clock_expirations(self):
        s,r=self.confirmed();self.assertEqual(len(s.update(packet(3,2.,[]),2.,11.,[0.,0.])['objects']),1)
        self.assertEqual(s.snapshot(8.,17.)['objects'][0]['status'],'memory')
        self.assertFalse(s.snapshot(47.,56.)['objects'])
        s,r=self.confirmed();self.assertFalse(s.snapshot(1.5,101.)['objects'])

    def test_history_retained_but_never_used_as_current_target(self):
        s,r=self.confirmed();key=r['objects'][0]['object_id']
        self.assertFalse(s.snapshot(47.,56.)['objects'])
        history=s.historical_map(47.,56.);self.assertFalse(history['navigation_input'])
        self.assertEqual(history['objects'][0]['object_id'],key)
        self.assertEqual(history['objects'][0]['status'],'stale')
        self.assertFalse(history['objects'][0]['current_observation_valid'])

    def test_session_reset_and_clock_rollback(self):
        s,r=self.confirmed();self.assertFalse(s.update(packet(0,2.,[],session='new'),2.,11.,[0.,0.])['objects'])
        with self.assertRaises(ValueError):s.update(packet(4,2.1),2.1,11.1,[0.,0.])
        with self.assertRaises(ValueError):s.snapshot(1.,12.)
        with self.assertRaises(ValueError):s.snapshot(3.,13.)

    def test_atomic_bad_batch_and_wrong_sources(self):
        s,r=self.confirmed();before=copy.deepcopy(s.rows)
        p=packet(3,1.6);p['objects'].append(dict(p['objects'][0],object_id='bad'))
        with self.assertRaises(ValueError):s.update(p,1.6,10.6,[0.,0.])
        self.assertEqual(before,s.rows)
        p=packet(3,1.6);p['frame_id']='chassis'
        with self.assertRaises(ValueError):s.update(p,1.6,10.6,[0.,0.])
        p=packet(3,1.6);p['source']='ground_truth'
        with self.assertRaises(ValueError):s.update(p,1.6,10.6,[0.,0.])

    def test_dynamic_ground_and_low_confidence_not_static(self):
        s=VisualMap();base=packet(0,1.)['objects'][0]
        rows=[dict(base,track_id=1,class_name='person'),dict(base,track_id=2,class_name='cart'),
              dict(base,track_id=3,confidence=.4),dict(base,track_id=4,localization_method='ground',position_reference='ground_contact_estimate')]
        for n in range(3):r=s.update(packet(n,1.+n*.2,rows),1.+n*.2,10.+n*.2,[0.,0.])
        self.assertFalse(r['objects'])

    def test_two_close_tracks_not_collapsed_in_same_frame(self):
        s=VisualMap();base=packet(0,1.)['objects'][0]
        rows=[base,dict(base,track_id=2,position_xy=[3.1,0.])]
        for n in range(3):r=s.update(packet(n,1.+n*.2,rows),1.+n*.2,10.+n*.2,[0.,0.])
        self.assertEqual(len(r['objects']),2)

    def test_point_approaches_keep_observed_side_and_uncertainty(self):
        _,r=self.confirmed();o=r['objects'][0]
        for goal in point_approaches(o,.4,.01,.8):
            self.assertLess(goal[0],3.)
            self.assertGreaterEqual(distance_to_object(goal,o),1.21)

    def test_retreat_candidates_clear_neighbor_without_reducing_margin(self):
        o=dict(position_xy=[4.,0.],observed_from_xy=[0.,0.],position_uncertainty_m=.25)
        neighbor=dict(o,geometry='measured_point',position_xy=[3.4,0.])
        goals=point_approaches(o,.4,.01,.8)
        self.assertEqual(len(goals),12)
        self.assertTrue(all(distance_to_object(g,neighbor)<1.209 for g in goals[:3]))
        self.assertTrue(any(distance_to_object(g,neighbor)>=1.209 for g in goals[3:]))
        self.assertTrue(all(distance_to_object(g,dict(o,geometry='measured_point'))>=1.21 for g in goals))
        self.assertEqual(point_approaches(o,.4,.01,.8,3),goals[:3])

    def test_retreat_never_extrapolates_past_observer(self):
        o=dict(position_xy=[2.,0.],observed_from_xy=[0.,0.],position_uncertainty_m=.25)
        self.assertTrue(all(math.dist(g[:2],o['position_xy'])<=1.98 for g in point_approaches(o,.4,.01,.8)))
        o['position_xy']=[1.,0.]
        self.assertEqual(point_approaches(o,.4,.01,.8),[])

    def test_small_budget_reaches_farther_safe_approach(self):
        o=dict(position_xy=[4.,0.],observed_from_xy=[0.,0.],position_uncertainty_m=.25)
        goals=point_approaches(o,.4,.01,.8,8)
        self.assertEqual(len(goals),8)
        # A nearby inflated obstacle can cover the entire first fixed-radius ring.
        self.assertTrue(any(math.dist(g[:2],o['position_xy'])>2.6 for g in goals))
        self.assertEqual(goals[:3],point_approaches(o,.4,.01,.8,3))

    def test_observer_fallback_keeps_ray_clearance_and_observer_bound(self):
        obj=dict(position_xy=[0.,0.],observed_from_xy=[-6.,-4.],position_uncertainty_m=.25)
        goals=observer_retreat_approaches(obj,.4,.01,.8)
        self.assertEqual(len(goals),4)
        for goal in goals:
            d=math.dist(goal[:2],obj['position_xy'])
            self.assertGreater(d,.4+.01+.8+.25+.02+1.2)
            self.assertLessEqual(d,math.hypot(6,4)-.02+1e-9)
            self.assertAlmostEqual(goal[0]*4,goal[1]*6)
    def test_observer_fallback_no_extra_retreat_space(self):
        obj=dict(position_xy=[0.,0.],observed_from_xy=[-2.,0.],position_uncertainty_m=.25)
        self.assertEqual(observer_retreat_approaches(obj,.4,.01,.8),[])
    def test_observer_fallback_faces_target(self):
        obj=dict(position_xy=[0.,0.],observed_from_xy=[-7.,0.],position_uncertainty_m=.25)
        for goal in observer_retreat_approaches(obj,.4,.01,.8):
            self.assertAlmostEqual(math.remainder(goal[2],2*math.pi),0.)

    def test_expired_raw_track_cannot_refresh_other_class_spatial_memory(self):
        s,r=self.confirmed();old=r['objects'][0]['object_id']
        # Raw cache expires after 5 wall seconds; map memory survives 90.
        s.update(packet(3,1.8,[]),1.8,17.,[0.,0.])
        p=packet(4,2.);p['objects'][0]['class_name']='box'
        s.update(p,2.,17.2,[0.,0.])
        self.assertEqual(s.rows[old]['last_seen'],1.4)
        self.assertNotEqual(s.aliases['vision:test:1'],old)
        self.assertFalse(s.association_events[0]['alias_class_matches'])
        self.assertEqual(s.association_events[0]['decision'],'new_hypothesis')

    def test_association_audit_distinguishes_switch_jump_and_filter(self):
        s,r=self.confirmed();old=r['objects'][0]['object_id']
        p=packet(3,1.6);p['objects'][0].update(track_id=9,object_id='vision:test:9')
        s.update(p,1.6,10.6,[0.,0.])
        self.assertEqual(s.association_events[0]['decision'],'spatial_match')
        self.assertEqual(s.association_events[0]['object_id'],old)
        p=packet(4,1.8);p['objects'][0].update(track_id=9,object_id='vision:test:9',position_xy=[5.,0.])
        s.update(p,1.8,10.8,[0.,0.])
        self.assertEqual(s.association_events[0]['decision'],'new_hypothesis')
        self.assertAlmostEqual(s.association_events[0]['alias_distance_m'],2.)
        self.assertNotEqual(s.association_events[0]['object_id'],old)
        p=packet(5,2.);p['objects'][0]['confidence']=.4
        s.update(p,2.,11.,[0.,0.])
        self.assertEqual(s.association_events[0]['decision'],'filtered')
