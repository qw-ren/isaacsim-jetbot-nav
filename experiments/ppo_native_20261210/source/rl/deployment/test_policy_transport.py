import sys,unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from policy_transport import PolicyHold
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'isaac_sim/jetbot_fastlivo'))
from extension_core import CommandLease


class TransportTests(unittest.TestCase):
    def test_slow_sim_renews_lease_without_faster_model_or_new_stamps(self):
        hold=PolicyHold();lease=CommandLease();computations=[];stamps=[]
        for i in range(401):
            wall=i*.05;sim=10.+wall*.24
            hold.observe_clock(sim,wall)
            if hold.due(sim):hold.store((.2,.1),sim,wall);computations.append(sim)
            value,stamp=hold.output(sim,wall);stamps.append(stamp)
            lease.accept(value,stamp,wall,sim)
            self.assertEqual(lease.output(wall,sim),[.2,.1]);self.assertIsNone(lease.fault)
        self.assertTrue(all(.2-1e-9<=b-a<.22 for a,b in zip(computations,computations[1:])))
        self.assertGreater(len(stamps),10*len(computations))
        self.assertEqual(len(set(stamps)),len(computations))

    def test_policy_disappearance_still_expires_original_lease(self):
        lease=CommandLease();lease.accept([.2,0.],10.,0.,10.)
        self.assertIsNone(lease.output(.251,10.06));self.assertEqual(lease.fault,'SELECTED_SOURCE_TIMEOUT')
        lease.accept([.2,0.],10.1,.3,10.1);self.assertIsNone(lease.output(.3,10.1))

    def test_pause_detected_despite_repeated_clock_packets(self):
        hold=PolicyHold();hold.observe_clock(10.,0.);hold.store((.2,0.),10.,0.)
        with self.assertRaisesRegex(ValueError,'stopped advancing'):hold.observe_clock(10.,.501)
        self.assertIsNone(hold.value)

    def test_reverse_clock_latches_until_new_instance(self):
        hold=PolicyHold();hold.observe_clock(10.,0.)
        with self.assertRaisesRegex(ValueError,'reversed'):hold.observe_clock(9.,.1)
        with self.assertRaisesRegex(ValueError,'reversed'):hold.observe_clock(11.,.2)

    def test_expired_command_cannot_be_retimestamped(self):
        hold=PolicyHold();hold.store((.2,0.),10.,0.)
        with self.assertRaisesRegex(ValueError,'simulation age'):hold.output(10.251,.2)
        self.assertIsNone(hold.value)

    def test_bounded_wall_hold_and_invalidation(self):
        hold=PolicyHold();hold.store((.2,0.),10.,0.)
        with self.assertRaisesRegex(ValueError,'wall age'):hold.output(10.1,2.01)
        hold.store((.2,0.),10.1,2.02);hold.invalidate()
        with self.assertRaisesRegex(ValueError,'waiting'):hold.output(10.1,2.03)

    def test_bad_clock_does_not_initialize_action(self):
        hold=PolicyHold()
        for v in (0.,-1.,float('nan'),float('inf')):
            with self.assertRaises(ValueError):hold.observe_clock(v,0.)
        self.assertIsNone(hold.value)


if __name__=='__main__':unittest.main()
