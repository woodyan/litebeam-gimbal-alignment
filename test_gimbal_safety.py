"""Offline fault injection; never opens a physical serial port."""
import unittest
from types import SimpleNamespace
from gimbal_control import Gimbal


class FakeGimbal(Gimbal):
    def __init__(self):
        self.active=set()
        self.events=[]
        self.writes=[]
        self.closed=False
        self.phase='initial'
        self.failure=None
        self.port=SimpleNamespace(closePort=lambda: setattr(self,'closed',True))
        self.servo=SimpleNamespace(write2ByteTxRx=self.write)

    def __enter__(self):
        return self

    def event(self, *args):
        self.events.append(args)

    def write(self,sid,address,value):
        self.writes.append((sid,address,value))
        self.phase='holding' if value==2000 else 'moving'
        return 0,0

    def config(self,sid):
        return dict(mode=0,enabled=1,minimum=1024,maximum=3072,phase=12)

    def word(self,sid,address):
        return 200

    def read(self,sid,address,length):
        return [10]

    def status(self,sid):
        if self.phase=='moving' and self.failure=='link':
            raise RuntimeError('Link lost')
        return dict(position=2000, moving=int(self.phase=='moving'),
                    speed_steps_s=200 if self.phase=='moving' else 0,
                    fault=4 if self.phase=='moving' and self.failure=='fault' else 0)


class SafetyTests(unittest.TestCase):
    def test_keyboard_interrupt_holds_fresh_position(self):
        g=FakeGimbal()
        def interrupt(s):
            raise KeyboardInterrupt()
        with self.assertRaises(KeyboardInterrupt):
            with g:
                g.move(1,2100,emit=interrupt)
        self.assertEqual(g.writes,[(1,42,2100),(1,42,2000)])
        self.assertTrue(g.closed)
        self.assertFalse(g.active)

    def test_timeout_requests_hold(self):
        g=FakeGimbal()
        with self.assertRaises(TimeoutError):
            with g:
                g.move(1,2100,timeout=.001)
        self.assertEqual(g.writes[-1],(1,42,2000))

    def test_link_loss_never_uses_stale_position(self):
        g=FakeGimbal();g.failure='link'
        with self.assertRaisesRegex(RuntimeError,'Link lost'):
            with g:
                g.move(1,2100)
        self.assertEqual(g.writes,[(1,42,2100)])
        self.assertTrue(g.closed)

    def test_fault_not_cleared_or_reenabled(self):
        g=FakeGimbal();g.failure='fault'
        with self.assertRaisesRegex(RuntimeError,'fault'):
            with g:
                g.move(1,2100)
        self.assertEqual(g.writes,[(1,42,2100)])

    def test_reject_outside_limits_without_write(self):
        g=FakeGimbal()
        with self.assertRaises(ValueError):
            g.move(1,3200)
        self.assertEqual(g.writes,[])

    def test_forbid_runtime_parameter_change(self):
        g=FakeGimbal()
        with self.assertRaisesRegex(ValueError,'approval'):
            g.move(1,2100,speed=300)
        self.assertEqual(g.writes,[])


if __name__=='__main__':
    unittest.main()
