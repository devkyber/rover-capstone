"""Install the measured CAD meshes on the articulation and run PhysX terrain trials.

Run with the Isaac Sim Python interpreter. The visual CAD, existing articulated
USD and geometry JSON are inputs so the repository need not duplicate CAD data.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import traceback

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
CORNERS = ("FL", "FR", "RL", "RR")


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build_rover(base_usd, cad_usd, measures, config, target):
    from pxr import Gf, Usd, UsdGeom, UsdPhysics

    cad = Usd.Stage.Open(str(cad_usd))
    stage = Usd.Stage.Open(str(base_usd))
    if cad is None or stage is None:
        raise ValueError("Both CAD and articulated USD stages must be readable")
    stage.SetEditTarget(stage.GetSessionLayer())
    dims = measures["placement_and_sweep"]
    limits = dims["one_corner_wheel_sweep"]["radii_and_width_mm"]
    radius, width = [v / 1000.0 for v in limits]
    wheel_part = next(item for item in measures["step_measurements"] if item["file"] == "wheel_l_4.STEP")
    axial_center = sum(wheel_part["axial_extent_on_axis_mm"]) / 2000
    axle_shift = radius - config["wheel_radius"]
    chassis = stage.GetPrimAtPath("/Rover/Chassis")
    shell_low, shell_high = np.asarray(dims["chassis_shell_bounds_xyz_mm"]) / 1000
    assert len([prim for prim in cad.Traverse() if prim.IsA(UsdGeom.Mesh)]) == 6

    def translate(prim, shift):
        op = next(x for x in UsdGeom.Xformable(prim).GetOrderedXformOps()
                  if x.GetOpType() == UsdGeom.XformOp.TypeTranslate)
        op.Set(Gf.Vec3d(*(np.asarray(op.Get()) + np.asarray(shift))))

    def copy_mesh(source, destination, mapper, color):
        src = UsdGeom.Mesh(cad.GetPrimAtPath(source))
        if not src:
            raise ValueError(f"Missing CAD mesh {source}")
        mesh = UsdGeom.Mesh.Define(stage, destination)
        points = mapper(np.asarray(src.GetPointsAttr().Get(), dtype=float))
        mesh.CreatePointsAttr([tuple(x) for x in points])
        mesh.CreateFaceVertexCountsAttr(src.GetFaceVertexCountsAttr().Get())
        mesh.CreateFaceVertexIndicesAttr(src.GetFaceVertexIndicesAttr().Get())
        mesh.CreateSubdivisionSchemeAttr("none")
        mesh.CreateExtentAttr([tuple(points.min(axis=0)), tuple(points.max(axis=0))])
        mesh.CreateDisplayColorAttr([Gf.Vec3f(*color)])
        return mesh

    def hide(prim):
        UsdGeom.Imageable(prim).CreateVisibilityAttr().Set(UsdGeom.Tokens.invisible)

    for prim in chassis.GetChildren():
        if prim.GetName() not in ("D455", "D800", "CameraSupport"):
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
            hide(prim)
    for name in ("BodyPrint1", "BodyPrint2", "Cover"):
        copy_mesh("/RoverCAD/Chassis/" + name, "/Rover/Chassis/CAD_" + name, lambda x:x, (.12,.35,.39))
    hull = UsdGeom.Cube.Define(stage, "/Rover/Chassis/CADHullCollider")
    hull.CreateSizeAttr(1)
    hull.AddTranslateOp().Set(Gf.Vec3d(*((shell_low + shell_high) / 2)))
    hull.AddScaleOp().Set(Gf.Vec3f(*(shell_high - shell_low)))
    hide(hull.GetPrim())
    UsdPhysics.CollisionAPI.Apply(hull.GetPrim())
    translate(chassis, (0, 0, axle_shift))

    # The only authored corner of the mechanical assembly is mirrored at the
    # four measured vehicle mounts. Motor/sensor placeholders keep their own
    # geometry, dimensions and physical calibration provenance.
    for name in CORNERS:
        wheel = config["wheels"][name]
        sign = 1 if wheel["y"] > 0 else -1
        wheel_path = "/Rover/" + name + "_Wheel"
        steer_path = "/Rover/" + name + "_Steer"
        prim = stage.GetPrimAtPath(wheel_path)
        for child in prim.GetChildren():
            hide(child)
        for path in (wheel_path, steer_path):
            translate(stage.GetPrimAtPath(path), (0, 0, axle_shift))
        contact = UsdGeom.Cylinder(stage.GetPrimAtPath(wheel_path + "/Contact"))
        contact.GetRadiusAttr().Set(radius)
        contact.GetHeightAttr().Set(width)
        copy_mesh("/RoverCAD/SteeringCorner/Wheel/HubAndTread", wheel_path + "/CADTire",
                  lambda p: np.c_[p[:,0], sign*(p[:,2]-axial_center), -sign*p[:,1]], (.08,.10,.12))
        sj = UsdPhysics.RevoluteJoint(stage.GetPrimAtPath("/Rover/Joints/" + name + "_Steer"))
        if (wheel["x"] > 0) == (wheel["offset"] > 0):
            lo, hi = -wheel["steer_limit_deg"], wheel["steer_inward_limit_deg"]
        else:
            lo, hi = -wheel["steer_inward_limit_deg"], wheel["steer_limit_deg"]
        sj.GetLowerLimitAttr().Set(lo)
        sj.GetUpperLimitAttr().Set(hi)
    stage.GetDefaultPrim().SetCustomDataByKey(
        "CADSource", "Chassis and tyre meshes from modeling.zip; wheel envelope R=103.1mm and width=35mm")
    stage.GetDefaultPrim().SetCustomDataByKey(
        "CalibrationLimit", "Mounted sensor X/Y, motor shells, mass, inertia, traction and compliance are approximate.")
    layer = stage.Flatten()
    layer.defaultPrim = "Rover"
    layer.Export(str(target))
    assert Usd.Stage.Open(str(target)).GetDefaultPrim().GetPath().pathString == "/Rover"


def cube(stage, path, at, size, material):
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade
    obj = UsdGeom.Cube.Define(stage, path)
    obj.CreateSizeAttr(1)
    obj.AddTranslateOp().Set(Gf.Vec3d(*at))
    obj.AddScaleOp().Set(Gf.Vec3f(*size))
    obj.CreateDisplayColorAttr([Gf.Vec3f(.31,.38,.44)])
    UsdPhysics.CollisionAPI.Apply(obj.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(material, materialPurpose="physics")
    return obj


def ramp(stage, path, x, rise, material, landing):
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade
    run, half_width = 0.85, 0.66
    points = [(x, -half_width, 0), (x+run, -half_width, 0), (x+run, half_width, 0),
              (x, half_width, 0), (x+run, -half_width, rise), (x+run, half_width, rise)]
    faces = [[0,3,2,1], [0,1,4], [1,2,5,4], [2,3,5], [0,4,5,3]]
    obj = UsdGeom.Mesh.Define(stage, path)
    obj.CreatePointsAttr(points)
    obj.CreateFaceVertexCountsAttr([len(face) for face in faces])
    obj.CreateFaceVertexIndicesAttr([i for face in faces for i in face])
    obj.CreateSubdivisionSchemeAttr("none")
    obj.CreateDisplayColorAttr([Gf.Vec3f(.44,.51,.54)])
    UsdPhysics.CollisionAPI.Apply(obj.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(obj.GetPrim()).CreateApproximationAttr("none")
    UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(material, materialPurpose="physics")
    cube(stage, path+"_Landing", (x + run + landing / 2, 0, rise / 2), (landing, 1.32, rise), material)


def surface(stage, path, height, x0, x1, half_width, material, n=48):
    """Static triangle-mesh ground z = height(x, y) over x0..x1, |y| <= half_width."""
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade
    xs, ys = np.linspace(x0, x1, n), np.linspace(-half_width, half_width, n)
    points = [(float(x), float(y), float(height(x, y))) for x in xs for y in ys]
    faces = []
    for a in range(n - 1):
        for b in range(n - 1):
            k = a * n + b
            faces += [[k, k + n, k + n + 1], [k, k + n + 1, k + 1]]
    obj = UsdGeom.Mesh.Define(stage, path)
    obj.CreatePointsAttr(points)
    obj.CreateFaceVertexCountsAttr([3] * len(faces))
    obj.CreateFaceVertexIndicesAttr([i for f in faces for i in f])
    obj.CreateSubdivisionSchemeAttr("none")
    obj.CreateDisplayColorAttr([Gf.Vec3f(.46,.44,.40)])
    UsdPhysics.CollisionAPI.Apply(obj.GetPrim())
    UsdPhysics.MeshCollisionAPI.Apply(obj.GetPrim()).CreateApproximationAttr("none")
    UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(material, materialPurpose="physics")


def rock(stage, path, at, size, yaw_deg, material):
    """A box rock: translate, then yaw, then scale (so the yaw does not shear it)."""
    from pxr import Gf, UsdGeom, UsdPhysics, UsdShade
    obj = UsdGeom.Cube.Define(stage, path)
    obj.CreateSizeAttr(1)
    obj.AddTranslateOp().Set(Gf.Vec3d(*at))
    obj.AddRotateZOp().Set(float(yaw_deg))
    obj.AddScaleOp().Set(Gf.Vec3f(*size))
    obj.CreateDisplayColorAttr([Gf.Vec3f(.52,.47,.41)])
    UsdPhysics.CollisionAPI.Apply(obj.GetPrim())
    UsdShade.MaterialBindingAPI.Apply(obj.GetPrim()).Bind(material, materialPurpose="physics")
    return obj


def make_course(asset, course, trials):
    from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade
    stage = Usd.Stage.CreateNew(str(course))
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetStartTimeCode(0)
    stage.SetEndTimeCode(3600)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, "/World").GetPrim())
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0,0,-1))
    scene.CreateGravityMagnitudeAttr(9.81)
    UsdLux.DomeLight.Define(stage, "/World/Ambient").CreateIntensityAttr(650)
    for i, case in enumerate(trials):
        lane = f"/World/Lane{i:02d}"
        group = UsdGeom.Xform.Define(stage,lane)
        group.AddTranslateOp().Set(Gf.Vec3d(0,i*3.2,0))
        rover = UsdGeom.Xform.Define(stage, lane+"/Rover")
        rover.GetPrim().GetReferences().AddReference("./" + asset.name)
        m = UsdShade.Material.Define(stage, lane+"/Traction")
        mu = case["friction"]
        physics = UsdPhysics.MaterialAPI.Apply(m.GetPrim())
        physics.CreateStaticFrictionAttr(mu)
        physics.CreateDynamicFrictionAttr(mu)
        cube(stage, lane+"/Floor", (1,0,-.06), (4.4,2.8,.12), m)
        if case["terrain"] == "step":
            h = case["height_m"]
            cube(stage, lane+"/Step", (1.22,0,h/2), (.94,1.32,h), m)
        elif case["terrain"] == "shoe_proxy":
            h = case["height_m"]
            cube(stage, lane+"/ShoeProxy", (.87,.228,h/2), (.25,.115,h), m)
        elif case["terrain"] == "slope":
            rise = .85 * math.tan(math.radians(case["grade_deg"]))
            ramp(stage, lane + "/Ramp", .66, rise, m, case.get("landing_m", 1.95))
            if case.get("landing_shoe"):
                cube(stage, lane + "/ShoeProxy", (1.90, .228, rise + .065 / 2), (.24, .115, .065), m)
        elif case["terrain"] == "side_step":
            # A rock or kerb under the left wheels only (contact at y ~ +0.22 m).
            h = case["height_m"]
            cube(stage, lane+"/SideStep", (1.22,.23,h/2), (.94,.18,h), m)
        elif case["terrain"] == "cross_slope":
            # Flat start, then a twisted transition into a slope across the
            # direction of travel: z = tan(a) * y * s(x).
            stage.RemovePrim(lane+"/Floor")
            cube(stage, lane+"/NearFloor", (-.35,0,-.06), (1.7,2.8,.12), m)
            k = math.tan(math.radians(case["grade_deg"]))
            def z(x, y, k=k):
                s = min(1., max(0., (x - .5) / .6))
                return k * y * (3*s*s - 2*s*s*s)
            surface(stage, lane+"/CrossSlope", z, .5, 3.2, 1.0, m)
        elif case["terrain"] == "rocks":
            rng = np.random.default_rng(case["seed"])
            lo, hi = case["rock_height_m"]
            for r in range(case.get("count", 26)):
                h = float(rng.uniform(lo, hi))
                size = (float(rng.uniform(.04,.12)), float(rng.uniform(.04,.12)), h)
                at = (float(rng.uniform(.55,1.55)), float(rng.uniform(-.38,.38)), h/2)
                rock(stage, f"{lane}/Rock{r:02d}", at, size, float(rng.uniform(0,90)), m)
        elif case["terrain"] == "drop":
            stage.RemovePrim(lane+"/Floor")
            cube(stage,lane+"/NearFloor",(0,0,-.06),(1.90,2.8,.12),m)
            cube(stage,lane+"/LowerFloor",(1.70,0,-.42),(1.50,2.8,.12),m)
            cube(stage,lane+"/FarFloor",(2.92,0,-.06),(.94,2.8,.12),m)
    stage.GetRootLayer().Save()


def attitude(transform):
    x, y, z, w = transform[3:7]
    return (math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
            math.asin(float(np.clip(2*(w*y-z*x), -1, 1))),
            math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


class RangeCamera:
    """Synthetic stereo ranges from the geometry used by the PhysX course."""
    def __init__(self, case, depth_params, radius, footprint, seed):
        from rover_autonomy.depth_filter import DepthConfig, deproject
        from rover_autonomy.depth_pipeline import DepthPipeline
        from rover_autonomy.terrain import TerrainConfig
        from rover_sim.depth_noise import StereoNoise
        from rover_sim.world import World

        depth = DepthConfig(**{k:v for k,v in depth_params.items() if k in vars(DepthConfig())})
        depth.decimation, depth.base_height = 1, radius
        self.depth = depth
        self.braking = TerrainConfig()
        self.footprint = footprint
        depth.corridor_half_width = footprint[1]
        self.pipeline = DepthPipeline(depth)
        sim = yaml.safe_load((ROOT/"ros2_ws/src/rover_sim/config/sim.yaml").read_text(encoding="utf8"))
        sensor = sim["sim_world"]["ros__parameters"]
        self.noise = StereoNoise(sensor["depth_fill_dropout"], sensor["depth_subpixel"] /
                                 (sensor["depth_focal_full_px"] * sensor["depth_baseline"]),
                                 sensor["depth_grazing_dropout"], sensor["depth_grazing_mirror"],
                                 sensor["depth_grazing_deg"], sensor["depth_mirror_depth"])
        self.mount = np.array(depth_params["mount_xyz"])
        width = case.get("depth_width", 160)
        height = width * 3 // 4
        self.shape = (height, width)
        self.intrinsics = (.60 * width, .60 * width, (width - 1) / 2, (height - 1) / 2)
        optical,_ = deproject(np.zeros(self.shape,np.float32),*self.intrinsics,1)
        self.norm=np.linalg.norm(optical,axis=1)
        upright = np.array([[0,0,1],[-1,0,0],[0,-1,0]])
        self.optical=self._rotation(np.deg2rad(depth_params["mount_rpy_deg"])) @ upright
        self.rays=optical @ self.optical.T / self.norm[:,None]
        self.rng=np.random.default_rng(seed)
        self.last=-math.inf
        self.frame=None
        self.fixed_marks=np.empty((0,2))
        self.log=[]
        self.case=case
        geometry={"walls":[[3.7,-1.4,3.7,1.4]]}
        if case["terrain"]=="shoe_proxy":
            geometry["low"]=[[.87,.228,.25,.115,0,.065]]
        elif case["terrain"]=="slope":
            rise = .85 * math.tan(math.radians(case["grade_deg"]))
            landing = case.get("landing_m", 1.95)
            geometry["ramps"] = [[.66 + .85 / 2, 0, .85, 1.32, 0, 0, rise]]
            geometry["low"] = [[.66 + .85 + landing / 2, 0, landing, 1.32, 0, rise]]
            if case.get("landing_shoe"):
                geometry["low"].append([1.90, .228, .24, .115, 0, rise + .065])
        elif case["terrain"]=="drop":
            geometry["drops"]=[[1.70,0,1.50,2.8,0,.36]]
        self.world=World(geometry)

    @staticmethod
    def _rotation(tilt):
        r,p,y=tilt
        cr,sr,cp,sp,cy,sy=math.cos(r),math.sin(r),math.cos(p),math.sin(p),math.cos(y),math.sin(y)
        return np.array([[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
                         [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],
                         [-sp,cp*sr,cp*cr]])

    def _capture(self, t, body, tilt):
        world_R=self._rotation(tilt)
        position = np.asarray(body[:3], float).copy()
        position[1] -= self.case["lane_y"]
        origin = position + world_R @ self.mount
        directions = self.rays @ world_R.T
        ranges = self.world.cast3d(origin, directions, self.depth.max_range)
        depth = self.noise.sample(origin[2], directions, ranges, self.norm, self.depth.min_range,
                                  self.depth.max_range, self.rng)
        return self.pipeline.update(t, depth.reshape(self.shape), 1., self.intrinsics,
                                    self.optical, self.mount, world_R, position)

    def limit(self, t, body, tilt, vx):
        from rover_autonomy.floor_support import motion_policy
        from rover_autonomy.terrain import swept_limit

        xy = np.array([body[0], body[1]-self.case["lane_y"]])
        c, s = math.cos(tilt[2]), math.sin(tilt[2])
        yaw = np.array([[c, -s], [s, c]])
        lost = self.case.get("loss") and t >= 2.5
        interrupted = self.case.get("interrupt") and 2.5 <= t < 3.25
        if t - self.last >= .099 and not (lost or interrupted):
            self.frame = self._capture(t, body, tilt)
            self.last = t
            self.fixed_marks = self.frame.guard @ yaw.T + xy
        age=t-self.last
        fresh = self.frame is not None and age < .35
        scale, state = motion_policy(self.frame.patch if fresh else None, vx, 0., 0., *self.footprint)
        if fresh:
            local = (self.fixed_marks-xy) @ yaw
            scale *= swept_limit(local, vx*scale, 0., 0., *self.footprint, self.braking, age)
        if age == 0:
            self.log.append([round(t, 3), round(float(body[0]), 4), {
                "kind": state, "obstacle_cells": len(self.frame.obstacles), "drop_cells": len(self.frame.drops),
                "guard_cells": len(self.frame.guard), "permitted_mps": round(vx*scale,4)}])
        return vx*scale


def simulate(app, course, trials, config):
    import omni.timeline
    import omni.usd
    from isaacsim.core.simulation_manager import SimulationManager as Manager
    from pxr import PhysxSchema

    sys.path.insert(0, str(ROOT / "ros2_ws/src/rover_core"))
    sys.path.insert(0, str(ROOT / "ros2_ws/src/rover_drive"))
    sys.path.insert(0, str(ROOT / "ros2_ws/src/rover_autonomy"))
    sys.path.insert(0, str(ROOT / "ros2_ws/src/rover_sim"))
    from rover_core.swerve import Twist2D
    from rover_drive.controller import POS_TO_RAD, VEL_TO_RADS, SwerveDrive, WheelConfig

    wheels = [WheelConfig(c, **config["wheels"][c]) for c in CORNERS]
    depth_path=ROOT/"ros2_ws/src/rover_autonomy/config/depth.yaml"
    depth_params=yaml.safe_load(depth_path.read_text(encoding="utf8"))["depth_obstacles"]["ros__parameters"]
    dt = 1.0 / config["rate_hz"]
    ctx = omni.usd.get_context()
    if not ctx.open_stage(str(course)):
        raise RuntimeError("Isaac Sim could not load the terrain course")
    for _ in range(6):
        app.update()
    stage = ctx.get_stage()
    stage.SetEditTarget(stage.GetSessionLayer())
    for i in range(len(trials)):
        for name in CORNERS:
            joint = stage.GetPrimAtPath(f"/World/Lane{i:02d}/Rover/Joints/{name}_Steer")
            PhysxSchema.PhysxJointAPI.Apply(joint).CreateMaxJointVelocityAttr(
                math.degrees(config["steer_profile_velocity"]*VEL_TO_RADS))
    timeline = omni.timeline.get_timeline_interface()
    Manager.set_device("cpu")
    Manager.set_physics_dt(dt/2, physics_scene="/World/PhysicsScene")
    timeline.play()
    app.update()
    Manager.initialize_physics()
    sim = Manager.get_physics_sim_view()
    Manager.step(steps=100)

    states = []
    for i, case in enumerate(trials):
        path = f"/World/Lane{i:02d}/Rover"
        art = sim.create_articulation_view(path)
        if not art.count:
            art = sim.create_articulation_view(path+"/Chassis")
        chassis = sim.create_rigid_body_view(path+"/Chassis")
        assert art.count == chassis.count == 1
        names = list(art.shared_metatype.dof_names)
        steer = [names.index(c+"_Steer") for c in CORNERS]
        drive = [names.index(c+"_Drive") for c in CORNERS]
        logic = SwerveDrive(wheels,config["wheel_radius"],config["max_drive_raw"],
                            config["steer_hold_speed"],config["steer_deadband_deg"],
                            steer_asymmetric_limits=config["steer_asymmetric_limits"])
        initial = np.asarray(art.get_dof_positions())[0]
        logic.set_startup_positions({w.name: round(w.steer_zero+w.steer_sign*initial[j]/POS_TO_RAD)
                                     for w,j in zip(wheels,steer)})
        camera=RangeCamera(dict(case,lane_y=3.2*i),depth_params,config["wheel_radius"],
                           config["footprint_half"],201+i) if case.get("depth_guard") else None
        states.append((case, art, chassis, logic, steer, drive, [], camera))

    instance=np.array([0],dtype=np.uint32)
    seconds = 25.0 if any(case.get("depth_guard") for case in trials) else 17.0
    seconds = max([seconds] + [case.get("target_x", 1.8) / case.get("speed", .16) + 4. for case in trials
                               if "speed" in case or "target_x" in case])
    for tick in range(int(seconds/dt)):
        t=tick*dt
        for case, art, chassis, logic, steer, drive, trace, camera in states:
            body=np.asarray(chassis.get_transforms())[0]
            tilt=attitude(body)
            target_x=case.get("target_x", 1.77 if case["terrain"]=="slope" else 1.60)
            vx=min(case.get("speed", .16), .30*t) if body[0]<target_x and abs(tilt[0])<.60 else 0.0
            if camera:
                vx = camera.limit(t, body, tilt, vx)
            trace.append([t,*map(float,body[:3]),*tilt,vx])
            logic.command(Twist2D(vx,0,0),now=t)
            pos = np.asarray(art.get_dof_positions())[0]
            vel = np.asarray(art.get_dof_velocities())[0]
            raw={w.name:round(w.steer_zero+w.steer_sign*pos[j]/POS_TO_RAD) for w,j in zip(wheels,steer)}
            rates={w.name:float(vel[j]) for w,j in zip(wheels,steer)}
            sg,dg=logic.step(raw,inverted=False,axis=config["flip_axis"],steer_rate=rates)
            pt=np.zeros((1,len(pos)),np.float32)
            vt=np.zeros_like(pt)
            for wheel, a, b in zip(wheels, steer, drive):
                pt[0,a]=logic.steer_angle(wheel,sg[wheel.name])
                vt[0,b]=wheel.drive_sign*dg[wheel.name]*VEL_TO_RADS
            art.set_dof_position_targets(pt,instance)
            art.set_dof_velocity_targets(vt,instance)
        Manager.step(steps=2)
    results=[]
    traces = {}
    observations = {}
    for case, _, _, _, _, _, trace, camera in states:
        values=np.asarray(trace)
        distance=float(values[:,1].max()-values[0,1])
        pitch=float(np.max(np.abs(np.rad2deg(values[:,5]))))
        roll=float(np.max(np.abs(np.rad2deg(values[:,4]))))
        threshold=case.get("target_x", 1.78 if case["terrain"]=="slope" else 1.60) - .04
        passing=distance>=threshold and roll<14 and pitch<20
        extra={}
        drift=float(np.max(np.abs(values[:,2]-values[0,2])))
        extra["lateral_drift_m"]=round(drift,3)
        if case["terrain"]=="cross_slope":
            # The body is meant to roll with the slope: judge tipping by roll
            # beyond the ground angle, and sliding by sideways drift.
            passing=distance>=threshold and roll<case["grade_deg"]+8 and drift<.20
        elif case["terrain"] in ("side_step","rocks"):
            passing=distance>=threshold and roll<20 and pitch<20 and drift<.20
        if camera:
            observations[case["name"]] = camera.log
            kinds={}
            for _, _, frame in camera.log:
                kinds[frame["kind"]]=kinds.get(frame["kind"],0)+1
            extra["decisions"]=kinds
            extra["max_command_mps"]=round(float(values[:,7].max()),3)
            if case["terrain"] in ("drop","shoe_proxy") or case.get("landing_drop") or case.get("landing_shoe"):
                edge = .95 if case["terrain"] == "drop" else .745
                if case.get("landing_drop"):
                    edge = .66 + .85 + case["landing_m"]
                if case.get("landing_shoe"):
                    edge = 1.78
                gap=edge-float(values[:,1].max())-config["footprint_half"][0]
                settled = values[values[:, 0] >= seconds - 1., 1]
                passing = gap > .04 and np.ptp(settled) < .012 and float(values[-10:, 7].max()) < .025
                extra["minimum_front_to_hazard_m"]=round(gap,3)
                extra["travel_over_final_second_m"] = round(float(np.ptp(settled)), 4)
            if case.get("loss"):
                after_expiry = values[values[:, 0] >= 2.95, 1]
                extra["travel_after_timeout_m"] = round(float(np.ptp(after_expiry)), 4)
                # On flat ground, loss of depth alone leaves the requested forward speed available.
                passing = passing and extra["travel_after_timeout_m"] > .035
            if case.get("interrupt"):
                gap = values[(values[:, 0] >= 2.95) & (values[:, 0] < 3.25), 7]
                extra["min_command_during_camera_gap_mps"] = round(float(gap.min()), 3)
                passing = passing and bool(np.all(gap > 0))
        results.append({**case,"distance_m":round(distance,3),"max_pitch_deg":round(pitch,2),
                        "max_roll_deg":round(roll,2),"passed":bool(passing),**extra})
        traces[case["name"]]=values
    timeline.stop()
    app.update()
    return results, traces, observations


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base",type=Path,required=True)
    parser.add_argument("--cad",type=Path,required=True)
    parser.add_argument("--geometry",type=Path,required=True)
    parser.add_argument("--out",type=Path,required=True)
    parser.add_argument("--asset-only",action="store_true")
    parser.add_argument("--include-depth",action="store_true",help="Also close the production terrain brake rule around physical motion.")
    parser.add_argument("--sweep",choices=("legacy","tolerance"),default="legacy",
                        help="tolerance: finer steps, steeper ramps, side slopes, one-sided and scattered rocks, two speeds")
    args, kit=parser.parse_known_args()
    args.out.mkdir(parents=True,exist_ok=True)
    cfg_path=ROOT/"ros2_ws/src/rover_drive/config/rover.yaml"
    cfg=yaml.safe_load(cfg_path.read_text(encoding="utf8"))["drive"]["ros__parameters"]
    model=args.out/"rover-cad-articulated.usdc"
    course=args.out/"cad-terrain-course.usda"
    geometry=json.loads(args.geometry.read_text(encoding="utf8"))
    trials=[{"name":"flat", "terrain":"flat", "friction":.70}]
    for h in (.012,.025,.040,.055,.075,.110):
        for mu in (.45,.80):
            trials.append({"name":f"step_{round(1000*h)}mm_mu{mu}", "terrain":"step", "height_m":h, "friction":mu})
    for grade in (6,10,14):
        for mu in (.45,.80):
            trials.append({"name":f"ramp_{grade}deg_mu{mu}", "terrain":"slope", "grade_deg":grade, "friction":mu})
    trials.append({"name":"shoe_proxy_65mm","terrain":"shoe_proxy","height_m":.065,"friction":.65})
    if args.sweep == "tolerance":
        trials=[{"name":"flat", "terrain":"flat", "friction":.70}]
        for h in (.025,.030,.035,.040,.045,.050,.055):
            for mu in (.45,.80):
                trials.append({"name":f"step_{round(1000*h)}mm_mu{mu}", "terrain":"step", "height_m":h, "friction":mu})
        for h in (.030,.040,.050):
            trials.append({"name":f"step_{round(1000*h)}mm_mu0.45_slow", "terrain":"step", "height_m":h,
                           "friction":.45, "speed":.08})
        for grade in (14,18,22,26,30):
            for mu in (.45,.80):
                trials.append({"name":f"ramp_{grade}deg_mu{mu}", "terrain":"slope", "grade_deg":grade, "friction":mu})
        for grade in (8,12,16,20,25):
            for mu in (.45,.80):
                trials.append({"name":f"cross_{grade}deg_mu{mu}", "terrain":"cross_slope", "grade_deg":grade,
                               "friction":mu, "target_x":2.5})
        for h in (.025,.040,.055,.070):
            trials.append({"name":f"side_step_{round(1000*h)}mm_mu0.6", "terrain":"side_step", "height_m":h, "friction":.6})
        for lo, hi in ((.01,.025),(.02,.04),(.03,.055)):
            for seed in (1,2):
                trials.append({"name":f"rocks_{round(1000*hi)}mm_s{seed}", "terrain":"rocks",
                               "rock_height_m":[lo,hi], "seed":seed, "friction":.6})
    if args.include_depth:
        trials.extend([
            {"name":"depth_flat","terrain":"flat","friction":.7,"depth_guard":True},
            {"name":"depth_shoe","terrain":"shoe_proxy","height_m":.065,"friction":.65,"depth_guard":True},
            {"name":"depth_drop","terrain":"drop","friction":.7,"depth_guard":True},
            {"name":"depth_gentle_ramp","terrain":"slope","grade_deg":8,"friction":.65,"depth_guard":True},
            {"name":"depth_loss","terrain":"flat","friction":.7,"depth_guard":True,"loss":True},
            {"name":"depth_ramp_to_lip","terrain":"slope","grade_deg":8,"friction":.65,
             "depth_guard":True,"landing_m":.64,"landing_drop":True},
            {"name":"depth_interrupt","terrain":"flat","friction":.7,"depth_guard":True,"interrupt":True},
            {"name":"depth_landing_shoe","terrain":"slope","grade_deg":8,"friction":.65,
             "depth_guard":True,"landing_shoe":True},
            {"name":"depth_ramp_sparse","terrain":"slope","grade_deg":8,"friction":.65,
             "depth_guard":True,"depth_width":96},
        ])
    if args.asset_only:
        build_rover(args.base,args.cad,geometry,cfg,model)
        make_course(model.resolve(),course,trials)
        return
    sys.argv[1:]=kit
    from isaacsim import SimulationApp
    app=SimulationApp({"headless":True,"hide_ui":True,"disable_viewport_updates":True,"multi_gpu":False,
                       "limit_cpu_threads":3,"width":64,"height":64,
                       "extra_args":["--/app/extensions/fsWatcherEnabled=false"]})
    try:
        build_rover(args.base,args.cad,geometry,cfg,model)
        make_course(model.resolve(),course,trials)
        print(f"Prepared {len(trials)} PhysX lanes",flush=True)
        results, traces, observations = simulate(app, course, trials, cfg)
        np.savez_compressed(args.out/"physx-traces.npz",**traces)
        (args.out/"terrain-observations.json").write_text(json.dumps(observations) + "\n", encoding="utf8")
        report={"engine":"Isaac Sim PhysX", "control":"production SwerveDrive at 50 Hz with physical servo feedback",
                "caveats":"Rigid contact models; approximate mass, tyre friction, compliance and motor effort. Passes do not qualify the real vehicle.",
                "trace_columns":["t","x_m","y_m","z_m","roll_rad","pitch_rad","yaw_rad","requested_vx_mps"],
                "sha256":{p.name:sha(p) for p in (args.base,args.cad,args.geometry,cfg_path,model,course,
                          Path(__file__),*(ROOT/"ros2_ws/src/rover_autonomy/rover_autonomy"/source for source in
                          ("depth_pipeline.py","depth_filter.py","elevation.py","drop_tracker.py",
                           "floor_support.py","retained_objects.py","terrain.py")))},
                "results":results}
        (args.out/"physx-terrain.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf8")
        print(json.dumps(results),flush=True)
    except Exception:
        (args.out/"physx-error.txt").write_text(traceback.format_exc(),encoding="utf8")
        traceback.print_exc()
        raise
    finally:
        app.close()


if __name__=="__main__":
    main()
