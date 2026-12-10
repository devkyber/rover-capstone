"""Rigid-body study of when the capstone chassis tips or flips (MuJoCo).

The ROS simulator (rover_sim) moves a 2-D pose and turns the chassis over only
when told to (/sim/flip). This script answers the physical questions it cannot:
on which slope does the rover slide or tip, what does a bump do, and what face
does it land on when it drives off a ledge.

Model (sources in the comments; PLACEHOLDER = not measured on the vehicle):
  * steering axes 279.5 x 242 mm, tyre contact 107 mm outboard  (rover.yaml)
  * wheel radius 0.055 m (rover.yaml, PLACEHOLDER), width 0.04 m (PLACEHOLDER)
  * symmetric chassis: body plate centred on the wheel axles, 0.07 m thick,
    0.34 x 0.30 m (PLACEHOLDER), inside the wheel envelope so the wheels
    touch first on either face
  * mass 3.04 kg total (weighed 2026-12-09, 100 mm wheels; swept 3-6 kg), centre of mass on the
    mid-plane, offset swept +-15 mm
  * drive: XH430-V350-R, 31 rpm no load and 3.3 N m stall at 24 V
    (ROBOTIS e-manual); linear torque-speed line per wheel
  * rubber on concrete mu = 0.8 (PLACEHOLDER; swept 0.5-1.0)

Run:  python sim/physics/flip_study.py [--out logs/sim_results/flip_study.json]
Needs: pip install mujoco numpy   (tested with mujoco 4.1.0)
"""
import argparse
import json
import math
from multiprocessing import Pool

import mujoco
import numpy as np

WB, TRACK, OFFSET = 0.2795, 0.242, 0.107
R, WIDTH = 0.055, 0.04
BODY = (0.34, 0.30, 0.07)          # inside the wheel envelope (axle 0.14 + r)
RPM0, TAU_STALL = 31.0, 3.3
W0 = RPM0 * 2 * math.pi / 60.0              # rad/s no load
G = 9.81


def model_xml(mass=3.04, com=(0.0, 0.0, 0.0), mu=0.8, terrain=""):
    wheel_m = 0.082 + 0.06                   # drive servo + wheel/hub
    body_m = mass - 4 * wheel_m
    xs, ys = WB / 2, TRACK / 2 + OFFSET
    wheels = ""
    for name, x, y in (("FL", xs, ys), ("FR", xs, -ys), ("RL", -xs, ys), ("RR", -xs, -ys)):
        wheels += f"""
      <body name="{name}" pos="{x} {y} 0">
        <joint name="{name}" type="hinge" axis="0 1 0" damping="0.01"/>
        <geom type="cylinder" size="{R} {WIDTH/2}" euler="90 0 0" mass="{wheel_m}"
              friction="{mu} 0.01 0.001" condim="4"/>
      </body>"""
    return f"""
<mujoco>
  <option timestep="0.001" gravity="0 0 -{G}" integrator="implicitfast"/>
  <default><geom solref="0.004 1" solimp="0.95 0.99 0.001"/></default>
  <worldbody>
    <geom name="floor" type="plane" size="20 20 0.1" friction="{mu} 0.01 0.001"/>
    {terrain}
    <body name="chassis" pos="0 0 {R + 0.002}">
      <freejoint/>
      <geom type="box" size="{BODY[0]/2} {BODY[1]/2} {BODY[2]/2}" mass="0.001" friction="0.5 0.01 0.001"/>
      <inertial pos="{com[0]} {com[1]} {com[2]}" mass="{body_m}"
                diaginertia="{body_m*(BODY[1]**2+BODY[2]**2)/12} {body_m*(BODY[0]**2+BODY[2]**2)/12} {body_m*(BODY[0]**2+BODY[1]**2)/12}"/>
      {wheels}
    </body>
  </worldbody>
  <actuator>{"".join(f'<velocity joint="{n}" kv="2.0" forcelimited="true" forcerange="-{TAU_STALL} {TAU_STALL}"/>' for n in ("FL", "FR", "RL", "RR"))}</actuator>
</mujoco>"""


class Rover:
    def __init__(self, **kw):
        self.m = mujoco.MjModel.from_xml_string(model_xml(**kw))
        self.d = mujoco.MjData(self.m)
        self.cmd = 0.0                      # wheel speed, rad/s
        self.brake = False

    def place(self, x=0.0, y=0.0, z=None, yaw=0.0):
        q = self.d.qpos
        q[0:3] = (x, y, R + 0.002 if z is None else z)
        q[3:7] = (math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))
        mujoco.mj_forward(self.m, self.d)

    def step(self, n=1):
        """Servo velocity mode: ctrl = target speed, torque limited by the
        motor's torque-speed line (full stall torque when braking)."""
        for _ in range(n):
            for j in range(4):
                w = self.d.qvel[6 + j]
                target = 0.0 if self.brake else self.cmd
                lim = TAU_STALL
                if not self.brake and target * w > 0:
                    lim = TAU_STALL * max(0.05, 1 - abs(w) / W0)
                kv = 50.0 if self.brake else 2.0  # holding: the servo's integral term
                self.m.actuator_gainprm[j, 0] = kv
                self.m.actuator_biasprm[j, 2] = -kv
                self.m.actuator_forcerange[j] = (-lim, lim)
                self.d.ctrl[j] = target
            mujoco.mj_step(self.m, self.d)

    def up_z(self):
        """z of the chassis normal in the world: +1 upright, -1 inverted."""
        return float(self.d.xmat[1][8])

    def tilt_deg(self):
        return math.degrees(math.acos(max(-1.0, min(1.0, abs(self.up_z())))))

    def face(self):
        uz = self.up_z()
        return "UPRIGHT" if uz > 0.77 else "INVERTED" if uz < -0.77 else "ON_SIDE"


def slope_test(axis, mu, mass=3.04, com=(0, 0, 0)):
    """Tilt gravity slowly (= a slope under a parked rover) until it slides or tips."""
    rv = Rover(mass=mass, mu=mu, com=com)
    rv.place()
    rv.brake = True
    rv.step(500)
    x0 = rv.d.qpos[0:3].copy()
    for deg10 in range(0, 900, 5):
        th = math.radians(deg10 / 10)
        g = np.array([0.0, 0.0, -G])
        if axis == "side":
            g = np.array([0.0, G * math.sin(th), -G * math.cos(th)])
        else:
            g = np.array([G * math.sin(th), 0.0, -G * math.cos(th)])
        rv.m.opt.gravity[:] = g
        rv.step(200)
        moved = np.linalg.norm(rv.d.qpos[0:3] - x0)
        if rv.tilt_deg() > 10:
            return {"result": "tips", "angle_deg": deg10 / 10}
        if moved > 0.05:
            return {"result": "slides", "angle_deg": deg10 / 10}
    return {"result": "neither", "angle_deg": 90}


def climb_test(slope_deg, mu, mass=3.04):
    """Drive straight up a slope at full command; report steady speed."""
    rv = Rover(mass=mass, mu=mu)
    th = math.radians(slope_deg)
    rv.m.opt.gravity[:] = (-G * math.sin(th), 0.0, -G * math.cos(th))
    rv.place()
    rv.cmd = W0
    rv.step(3000)
    x0, t0 = rv.d.qpos[0], rv.d.time
    rv.step(2000)
    v = (rv.d.qpos[0] - x0) / (rv.d.time - t0)
    return {"slope_deg": slope_deg, "speed_mps": round(float(v), 3), "flat_tilt_deg": round(rv.tilt_deg(), 1)}


def ledge_test(h, speed, approach_deg=0.0, mass=3.04, mu=0.8, com=(0, 0, 0)):
    """Drive off a ledge of height h at `speed` (m/s), approach angle to the edge normal."""
    if h <= 0:
        return None
    plat = f'<geom type="box" pos="-5 0 {h/2}" size="5 10 {h/2}" friction="{mu} 0.01 0.001"/>'
    rv = Rover(mass=mass, mu=mu, com=com, terrain=plat)
    a = math.radians(approach_deg)
    rv.place(x=-0.6, y=0.0, z=h + R + 0.002, yaw=a)
    rv.cmd = min(speed / R, W0)
    rv.step(200)
    # give the body the commanded speed to skip the spin-up
    rv.d.qvel[0:2] = (speed * math.cos(a), speed * math.sin(a))
    max_tilt, t_end = 0.0, rv.d.time + 1.2 / speed + 30.0  # reach the edge, drag, settle
    while rv.d.time < t_end:
        rv.step(10)
        max_tilt = max(max_tilt, rv.tilt_deg())
        if rv.d.qpos[0] > 0.5 + 0.6:        # well clear of the edge
            rv.cmd = 0.0
    # still on the platform (belly on the edge, wheels spinning): "HUNG"
    crossed = rv.d.qpos[2] < h * 0.5 + R
    return {"height_m": h, "speed_mps": speed, "approach_deg": approach_deg,
            "face": rv.face() if crossed else "HUNG", "max_tilt_deg": round(max_tilt, 1)}


def bump_test(h, speed, mu=0.8, mass=3.04):
    """Left wheels only drive over a bar of height h (a kerb stone, a cable)."""
    bar = f'<geom type="box" pos="0.6 0.4 {h/2}" size="0.15 0.4 {h/2}" friction="{mu} 0.01 0.001"/>'
    rv = Rover(mass=mass, mu=mu, terrain=bar)
    rv.place(x=0.0, y=0.0)
    rv.cmd = min(speed / R, W0)
    max_tilt, x_max = 0.0, 0.0
    while rv.d.time < 10.0:
        rv.step(10)
        max_tilt = max(max_tilt, rv.tilt_deg())
        x_max = max(x_max, rv.d.qpos[0])
    return {"height_m": h, "speed_mps": speed, "crossed": bool(x_max > 1.0),
            "face": rv.face(), "max_tilt_deg": round(max_tilt, 1)}


def ledge_replay(h, speed, approach_deg=0.0, hz=30.0):
    """One ledge drive-off recorded for the 3-D viewer (sim/replay)."""
    plat = f'<geom type="box" pos="-5 0 {h/2}" size="5 10 {h/2}"/>'
    rv = Rover(terrain=plat)
    a = math.radians(approach_deg)
    rv.place(x=-0.6, y=0.0, z=h + R + 0.002, yaw=a)
    rv.cmd = min(speed / R, W0)
    rv.step(200)
    rv.d.qvel[0:2] = (speed * math.cos(a), speed * math.sin(a))
    fr = {"t": [], "pos": [], "quat": [], "wheel": [], "up_z": []}
    t0, n = rv.d.time, int(round(1.0 / (hz * rv.m.opt.timestep)))
    while rv.d.time - t0 < 1.2 / speed + 6.0:
        rv.step(n)
        if rv.d.qpos[0] > 1.1:
            rv.cmd = 0.0
        fr["t"].append(round(rv.d.time - t0, 3))
        fr["pos"].append([round(v, 4) for v in rv.d.qpos[0:3]])
        fr["quat"].append([round(v, 4) for v in rv.d.qpos[3:7]])     # w x y z
        fr["wheel"].append([round(v, 3) for v in rv.d.qpos[7:11]])
        fr["up_z"].append(round(rv.up_z(), 3))
    return {"height_m": h, "speed_mps": speed, "approach_deg": approach_deg,
            "face": rv.face(), "body": BODY, "wheel_radius": R, "wheel_width": WIDTH,
            "wheel_xy": [[WB / 2, TRACK / 2 + OFFSET], [WB / 2, -(TRACK / 2 + OFFSET)],
                         [-WB / 2, TRACK / 2 + OFFSET], [-WB / 2, -(TRACK / 2 + OFFSET)]],
            "frames": fr}


def _ledge_case(c):
    h, sp, ang, mass, com = c
    r = ledge_test(h, sp, ang, mass=mass, com=com)
    r.update(mass_kg=mass, com_x_m=com[0])
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="logs/sim_results/flip_study.json")
    ap.add_argument("--replay", help="write ledge drive-offs for the 3-D viewer to this file and stop")
    args = ap.parse_args()
    if args.replay:
        cases = [(0.10, 0.15, 0), (0.30, 0.15, 0), (0.30, 0.15, 45), (0.50, 0.15, 45)]
        with Pool() as pool:
            runs = pool.starmap(ledge_replay, cases)
        with open(args.replay, "w") as f:
            json.dump({"kind": "physics", "mujoco": mujoco.__version__, "runs": runs}, f, separators=(",", ":"))
        for r in runs:
            print(r["height_m"], r["approach_deg"], r["face"], len(r["frames"]["t"]))
        return
    out = {"model": {"wheelbase_m": WB, "track_m": TRACK, "contact_offset_m": OFFSET,
                     "wheel_radius_m": R, "body_m": BODY, "no_load_rpm": RPM0,
                     "stall_Nm": TAU_STALL, "mujoco": mujoco.__version__}}
    # Static stability, analytic: tip when tan(theta) > half support / CoM height.
    half_side, half_long = TRACK / 2 + OFFSET, WB / 2
    out["analytic_tip_deg"] = {"side": round(math.degrees(math.atan(half_side / R)), 1),
                               "fore_aft": round(math.degrees(math.atan(half_long / R)), 1)}
    out["slope"] = [{"axis": ax, "mu": mu, **slope_test(ax, mu)}
                    for ax in ("side", "fore_aft") for mu in (0.5, 0.8, 1.0)]
    out["climb"] = [climb_test(s, 0.8) for s in (0, 10, 20, 30)]
    out["climb_mass6"] = [climb_test(s, 0.8, mass=6.0) for s in (0, 20, 30)]
    out["bump"] = [bump_test(h, 0.15) for h in (0.01, 0.02, 0.03, 0.04, 0.06)]
    cases = [(h, sp, ang, mass, com)
             for h in (0.03, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30, 0.50, 0.80, 1.00)
             for sp in (0.05, 0.15) for ang in (0, 45)
             for mass, com in ((3.04, (0, 0, 0)), (3.04, (0.015, 0, 0)), (3.04, (-0.015, 0, 0)),
                               (4.5, (0, 0, 0)), (6.0, (0, 0, 0)))]
    with Pool() as pool:                   # one case per core
        out["ledge"] = pool.map(_ledge_case, cases)
    with open(args.out, "w") as f:
        json.dump(out, f, indent=1)
    print(json.dumps({k: v for k, v in out.items() if k != "ledge"}, indent=1))
    for r in out["ledge"]:
        print(r)


if __name__ == "__main__":
    main()
