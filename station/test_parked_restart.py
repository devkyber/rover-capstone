from types import SimpleNamespace as NS
import unittest
import restart_guard as guard


class TestPoweredRestart(unittest.TestCase):
    def test_parked_with_feedback(self):
        mission = dict(state="FAILED",goal=None)
        drive = dict(estop=True,ready=True,error="",bus_failures=0,
                     wheel_write=dict(moving=False,request_moving=False))
        self.assertTrue(guard.parked(drive, mission))
        for change in [dict(estop=False),dict(steering_aligning=True),dict(bus_failures=1),
                       dict(error="bus error"),dict(battery_critical=True)]:
            self.assertFalse(guard.parked({**drive,**change},mission))

    def test_four_distinct_still_wheels(self):
        msg = NS(wheels=[NS(name=x,steer_rate=0.,wheel_rate=0.) for x in ("FL","FR","RL","RR")])
        self.assertTrue(guard.still(msg))
        msg.wheels[0].steer_rate = .3
        self.assertFalse(guard.still(msg))
        msg.wheels[0].steer_rate = 0.
        msg.wheels[2].wheel_rate = .4
        self.assertFalse(guard.still(msg))
        msg.wheels.pop(2)
        self.assertFalse(guard.still(msg))
