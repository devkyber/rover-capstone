"""Hardware-free phase tests. Emulate batches of 416 Hz IMU observations."""
import json
import unittest

from v22_scout.state import PhaseEstimator

U32 = 0xffffffff
PERIOD_US = 2404


class Stream:
    def __init__(self, start=1_000_000, jump=0):
        self.estimator = PhaseEstimator()
        self.t = start
        self.frame = dict(ready=True, reason="IDLE", enc_ok=True, imu_ok=True,
                          wheel_on=False, load_on=False, servo_deg=0,
                          load_seen=False, load_total=None, jump_id=jump,
                          jump_ms=self.ms if jump else 0, ms=self.ms, imu_ms=self.ms)

    @property
    def ms(self):
        return (self.t // 1000) & U32

    def feed(self, n=20, g=1., rate=0., idle=True, gap=False, **kw):
        rows = []
        for _ in range(n):
            self.t += PERIOD_US
            rows.append((self.t & U32, idle, 0., g, 0., 0., 0., rate))
        self.frame.update(ms=self.ms, imu_ms=self.ms)
        self.frame.update(kw)
        self.state = self.estimator.update(self.frame, rows, gap=gap)
        json.dumps(self.state, allow_nan=False)
        return self.state["phase"]

    def release(self, **kw):
        return self.feed(jump_id=((self.frame["jump_id"]+1) & U32) or 1,
                         jump_ms=self.ms, servo_deg=110, load_on=False,
                         load_seen=False, idle=False, **kw)


class TestPhase(unittest.TestCase):
    def test_lock_loader_motion_and_fault(self):
        s = Stream()
        self.assertEqual(s.feed(), "AWAITING_LOCK")
        self.assertFalse(s.state["reference_set"])
        self.assertEqual(s.feed(servo_deg=80), "LOCKING")
        self.assertEqual(s.feed(servo_deg=0, reason="STOP"), "AWAITING_LOCK")
        self.assertEqual(s.feed(servo_deg=80), "LOCKING")
        self.assertEqual(s.feed(servo_deg=0, reason="DONE", load_total=0), "REFERENCED")
        self.assertTrue(s.state["reference_set"])
        self.assertEqual(s.feed(load_on=True, load_seen=True, load_total=-42), "LOADING")
        self.assertEqual(s.feed(load_on=False), "LOAD_SEEN")
        self.assertEqual(s.feed(wheel_on=True), "WHEEL_ACTIVE")
        self.assertEqual(s.feed(wheel_on=False, rate=-14.), "MOVING")
        self.assertEqual(s.state["gyro_dps"], 14.)
        self.assertEqual(s.feed(servo_deg=90), "CENTERING")
        self.assertEqual(s.feed(servo_deg=170), "PULLING")
        self.assertEqual(s.feed(servo_deg=0, ready=False, reason="DRIVER"), "FAULT")
        self.assertEqual(s.feed(ready=True, enc_ok=False, load_total=None), "AWAITING_LOCK")

    def test_release_flight_bounce_settle_next_jump(self):
        s = Stream()
        s.feed(load_total=100, load_seen=True)
        for jump in (1, 2):
            self.assertEqual(s.release(), "RELEASE_COMMAND")
            self.assertEqual(s.state["jump_id"], jump)
            self.assertEqual(s.feed(n=13, g=.2, idle=False), "RELEASE_COMMAND")
            self.assertEqual(s.feed(n=5, g=.1, idle=False), "AIRBORNE")
            self.assertEqual(s.feed(n=1, g=2.1, idle=False), "LANDING_CANDIDATE")
            self.assertEqual(s.feed(g=.2, idle=False), "AIRBORNE")
            self.assertEqual(s.feed(n=8, g=1., rate=45.), "AIRBORNE")
            self.assertEqual(s.feed(n=8, g=1., rate=45.), "LANDING_CANDIDATE")
            for _ in range(16):
                self.assertEqual(s.feed(idle=False), "LANDING_CANDIDATE")
            for _ in range(7):
                self.assertEqual(s.feed(servo_deg=0), "LANDING_CANDIDATE")
            self.assertEqual(s.feed(), "SETTLED")
            self.assertEqual(s.state["motion"], "STILL")
            self.assertEqual(s.feed(), "SETTLED")
            self.assertEqual(s.feed(servo_deg=80), "LOCKING")
            self.assertEqual(s.feed(servo_deg=0, load_total=0), "REFERENCED")
            self.assertEqual(s.feed(load_seen=True, load_total=110), "LOAD_SEEN")

    def test_startup_and_reset_never_replay_an_event(self):
        s = Stream(jump=7)
        self.assertEqual(s.feed(g=.05, load_total=1), "MOVING")
        self.assertEqual(s.feed(g=2.), "MOVING")
        self.assertEqual(s.feed(), "REFERENCED")
        s.release()
        self.assertEqual(s.feed(g=.1), "AIRBORNE")
        s.estimator.reset()
        for _ in range(12):
            self.assertNotIn(s.feed(servo_deg=0), ("AIRBORNE", "LANDING_CANDIDATE", "SETTLED"))

    def test_release_pwm_without_jump_edge_never_infers_flight(self):
        s = Stream()
        s.feed()
        self.assertEqual(s.feed(servo_deg=110), "RELEASE_COMMAND")
        self.assertEqual(s.feed(g=.04), "RELEASE_COMMAND")
        self.assertEqual(s.feed(servo_deg=0, g=3.), "MOVING")

    def test_impact_or_short_low_force_alone_cannot_land(self):
        s = Stream()
        s.feed()
        s.release()
        for _ in range(5):
            self.assertEqual(s.feed(n=10, g=.1), "RELEASE_COMMAND")
            self.assertEqual(s.feed(n=1, g=3.), "RELEASE_COMMAND")
        for _ in range(19):
            phase = s.feed(servo_deg=0)
            if phase == "UNKNOWN":
                break
            self.assertEqual(phase, "RELEASE_COMMAND")
        self.assertEqual(phase, "UNKNOWN")

    def test_ignore_pre_command_batch(self):
        s = Stream()
        s.feed()
        # jump_ms is at the end of this batch. The earlier low g is unrelated.
        when = (s.t + 20*PERIOD_US)//1000
        self.assertEqual(s.feed(g=.1, jump_id=1, jump_ms=when), "RELEASE_COMMAND")
        self.assertEqual(s.feed(n=5, g=.1), "RELEASE_COMMAND")
        self.assertEqual(s.feed(n=8, g=2.), "RELEASE_COMMAND")

    def test_gaps_abort_flight(self):
        for change in (dict(gap=True), dict(imu_ok=False), dict(imu_ms=0),
                       dict(g=float("nan")), dict(rate=float("inf"))):
            s = Stream()
            s.feed()
            s.release()
            self.assertEqual(s.feed(g=.1), "AIRBORNE")
            self.assertEqual(s.feed(**change), "UNKNOWN")
            self.assertEqual(s.feed(g=3., servo_deg=0, imu_ok=True), "MOVING")
        for dt in (-PERIOD_US, -20_000, 25_000, 200_000):
            s = Stream()
            s.feed()
            s.release()
            s.t += dt
            self.assertEqual(s.feed(g=.1), "UNKNOWN")

    def test_empty_batch_does_not_advance_timers(self):
        s = Stream()
        self.assertEqual(s.feed(n=0), "UNKNOWN")
        s.feed()
        s.release()
        s.feed(n=12, g=.05)
        for _ in range(40):
            self.assertEqual(s.feed(n=0), "RELEASE_COMMAND")
        self.assertEqual(s.feed(n=0, imu_ms=s.ms-1), "UNKNOWN")

    def test_bad_transitions_and_bad_samples(self):
        for change in (dict(jump_id=9, jump_ms=1021), dict(jump_id=0, jump_ms=123),
                       dict(jump_id=1, jump_ms=3), dict(jump_id=1, jump_ms=55555),
                       dict(load_on=True, servo_deg=80), dict(load_total=True),
                       dict(servo_deg=42), dict(ms=1)):
            s = Stream()
            s.feed()
            self.assertEqual(s.feed(**change), "UNKNOWN")
        s = Stream()
        s.feed()
        s.release()
        s.feed(g=.1)
        self.assertEqual(s.release(), "UNKNOWN")
        for invalid in (None, [()], [(5, 0, 1, 0, 0, 0, 0, 0)], [(1, True)]):
            self.assertEqual(s.estimator.update(s.frame, invalid)["phase"], "UNKNOWN")

    def test_batch_straddles_liftoff_timeout(self):
        s = Stream()
        s.feed()
        s.release()
        for _ in range(19):
            self.assertEqual(s.feed(servo_deg=0), "RELEASE_COMMAND")
        # 961.6 ms after release. Low force starts too late to qualify.
        self.assertEqual(s.feed(n=8), "RELEASE_COMMAND")
        self.assertEqual(s.feed(g=.01), "UNKNOWN")

    def test_no_false_rest_on_rocking_or_active_actuator(self):
        s = Stream()
        s.feed()
        s.release()
        s.feed(g=.1)
        s.feed(g=2.)
        for i in range(20):
            self.assertEqual(s.feed(g=1 if i%2 else -1, servo_deg=0), "LANDING_CANDIDATE")
        for _ in range(10):
            self.assertEqual(s.feed(idle=False), "LANDING_CANDIDATE")
        for _ in range(10):
            phase = s.feed()
        self.assertEqual(phase, "SETTLED")
        self.assertEqual(s.feed(rate=20.), "MOVING")

    def test_flight_and_landing_timeouts(self):
        for force in (.05, 1.):
            s = Stream()
            s.feed()
            s.release()
            self.assertEqual(s.feed(g=.2), "AIRBORNE")
            for i in range(130):
                phase = s.feed(g=force, rate=20., servo_deg=0)
                if phase == "UNKNOWN":
                    break
            self.assertEqual(phase, "UNKNOWN")

    def test_time_and_id_wrap(self):
        for start in (U32 - 120_000, U32*1000 - 60_000):
            s = Stream(start, U32)
            s.feed()
            self.assertEqual(s.release(), "RELEASE_COMMAND")
            self.assertEqual(s.state["jump_id"], 1)
            self.assertEqual(s.feed(g=0), "AIRBORNE")
            self.assertEqual(s.feed(g=2), "LANDING_CANDIDATE")


if __name__ == "__main__":
    unittest.main()
