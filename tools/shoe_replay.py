#!/usr/bin/env python3
"""Score a stationary, independently located obstacle in an archived rover run.

python tools/shoe_replay.py RUN --event event.json --output result.json

Event JSON fields: run (exact directory name), target, provenance, frame (odom
or sim_start), center_xy_m, size_xy_m, yaw_rad, z_bounds_m, start_ns, end_ns,
and optional impact_ns. The oriented 3-D box must bound the observed stationary
object in the named frame and on the same sensor clock, independently of the
detector. sim_start requires recorded independent simulator ground truth.
Use --inventory instead of --event to check availability without a label.

Needs numpy, scipy, PyYAML and mcap-ros2-support or a sourced Humble workspace.
An odometry-based speed and sampled time/distance to the next sustained stop
describe the RECORDED vehicle. A counterfactual detector cannot prove that it
caused that stop. The modelled braking distance uses the configured deceleration.
"""
import argparse
from bisect import bisect_left, bisect_right
from collections import Counter
from dataclasses import fields
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/"ros2_ws/src/rover_autonomy"))
from rover_autonomy.depth_filter import DepthConfig
from rover_autonomy.depth_pipeline import DepthPipeline
from rover_autonomy.native_depth import native_depth
from rover_autonomy.terrain import TerrainConfig
if __package__:
    from . import shoe_replay_io as io
    from .score_run import score
else:
    import shoe_replay_io as io
    from score_run import score

NATIVE = ("/camera/camera/depth/image_rect_raw", "/camera/camera/depth/camera_info")
SAMPLE = ("/rover/depth_sample/image", "/rover/depth_sample/camera_info")
DEPTH_CONFIG = ROOT/"ros2_ws/src/rover_autonomy/config/depth.yaml"


def sha(path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024*1024), b""):
            h.update(chunk)
    return h.hexdigest()


def validate(event, run):
    if event["run"] != run.name or event["frame"] not in ("sim_start","odom"):
        raise ValueError("ROI run/frame does not match input run or a supported measured frame")
    if not all(isinstance(event.get(k),str) and event[k].strip() for k in ("target","provenance")):
        raise ValueError("a target and independent annotation provenance are required")
    for field in ("center_xy_m", "size_xy_m", "z_bounds_m"):
        v = event[field]
        if not isinstance(v,list) or len(v)!=2 or not all(type(x) in (int,float) and math.isfinite(x) for x in v):
            raise ValueError(f"invalid finite pair: {field}")
    t0, t1 = event["start_ns"], event["end_ns"]
    impact = event.get("impact_ns")
    if (type(t0) is not int or type(t1) is not int or not 0<t0<t1 or min(event["size_xy_m"])<=0
            or not event["z_bounds_m"][0]<event["z_bounds_m"][1]
            or type(event.get("yaw_rad")) not in (int,float) or not math.isfinite(event["yaw_rad"])
            or (impact is not None and (type(impact) is not int or not t0<=impact<=t1))):
        raise ValueError("invalid annotation geometry or sensor-clock window")


def known_reports(run, odom_span=None, sources=None):
    if not run.name.startswith("20261210-140950"):
        return []
    out=[]
    for t in ("14:31:03","14:31:29"):
        local=f"2026-12-10T{t}+09:00"
        ns=int(datetime.fromisoformat(local).timestamp())*10**9
        begin,end=ns-10*10**9,ns+2*10**9
        overlap = (odom_span[0]<=ns<=odom_span[1]) if odom_span and odom_span[0] is not None else None
        counts=None
        if sources is not None:
            counts={}
            for folder,topic in sources:
                n=sum(begin<=io.stamp(r.ros_msg.header)<=end for r in io.records(Path(folder),[topic]))
                counts[str(Path(folder).name)+":"+topic]=n
        out.append({"reported_kst":local,"precision":"operator field note to one second",
                    "candidate_unix_ns":ns,"candidate_review_window_ns":[begin,end],
                    "impact_in_odom_stamp_span":overlap,"matching_exposures_by_stream":counts,
                    "clock_status":"epochs overlap; independently verify Jetson/operator clock alignment" if overlap
                        else "outside recorded sensor epoch" if overlap is False else "no sensor clock evidence",
                    "event_template":{"run":run.name,"target":"stationary shoe","frame":"odom",
                        "start_ns":begin,"end_ns":end,"impact_ns":ns,"center_xy_m":None,"size_xy_m":None,
                        "yaw_rad":None,"z_bounds_m":None,"provenance":None}})
    return out


def in_region(xyz, event):
    angle = event["yaw_rad"]
    c,s = math.cos(angle),math.sin(angle)
    delta = xyz[:,:2] - event["center_xy_m"]
    local = delta @ np.array([[c,-s],[s,c]])
    zlo,zhi = event["z_bounds_m"]
    return np.all(np.abs(local) <= np.asarray(event["size_xy_m"])/2, axis=1) & (xyz[:,2]>=zlo) & (xyz[:,2]<=zhi)


def path_clearance(xy, half, velocity):
    """Straight motion to first footprint/witness intersection; rotation needs its own sweep."""
    v = np.linalg.norm(velocity[:2])
    if v < .02 or abs(velocity[2]) >= .1 or not len(xy):
        return None
    direction = velocity[:2]/v
    near, far = np.zeros(len(xy)), np.full(len(xy), np.inf)
    for axis in range(2):
        component = direction[axis]
        if abs(component) < 1e-8:
            far[np.abs(xy[:,axis])>half[axis]] = -np.inf
        else:
            a, b = (xy[:,axis]-half[axis])/component, (xy[:,axis]+half[axis])/component
            near = np.maximum(near,np.minimum(a,b))
            far = np.minimum(far,np.maximum(a,b))
    values = near[near<=far]
    return float(values.min()) if len(values) else None


def measured_stop(velocities, start, end):
    """Trapezoidal twist integration to first <.02 m/s sustained for 200 ms."""
    times, vecs = velocities
    start_v = io.interpolate(start,times,vecs)
    if start_v is None:
        return {"distance_m":None,"reason":"no speed bracket at decision"}
    speed = float(np.linalg.norm(start_v[:2]))
    prev, distance, slow = start, 0., (start,0.) if speed < .02 else None
    for i in range(bisect_right(times,start),bisect_right(times,end)):
        now = times[i]
        if now-prev > 100_000_000:
            return {"distance_m":None,"observed_travel_m":distance,"observed_until_ns":prev,
                    "elapsed_observed_s":(prev-start)/1e9,"reason":"odometry gap before sustained stop"}
        value = float(np.linalg.norm(vecs[i][:2]))
        distance += (speed+value)*.5*(now-prev)/1e9
        if value >= .02:
            slow = None
        elif slow is None:
            slow = now,distance
        elif now-slow[0] >= 200_000_000:
            return {"distance_m":slow[1],"stop_onset_ns":slow[0],"time_to_stop_s":(slow[0]-start)/1e9}
        prev, speed = now, value
    reason = "record ended before measurement boundary" if end-prev>100_000_000 else "no sustained stop before measurement boundary"
    return {"distance_m":None,"observed_travel_m":distance,"observed_until_ns":prev,
            "end_speed_mps":speed,"elapsed_observed_s":(prev-start)/1e9,"reason":reason}


def first_mark(event, ts, image_receipt, ready, target_base, seen, reg, half):
    """Speed and footprint comparison at the time the exposure was available."""
    fixed = seen @ target_base[:3,:3].T + target_base[:3,3]
    receipt_pose = io.vehicle_pose(ready, reg.odom if event["frame"]=="odom" else reg.truth)
    velocity = io.interpolate(ready,*reg.velocities)
    out = {"capture_ns":ts,"image_recorded_ns":image_receipt,"registered_inputs_ready_ns":ready,
           "measured_publication_ns":None,"measured_actuation_ns":None,"input_age_s":(ready-ts)/1e9,
           "first_mark_base_range_m":float(np.linalg.norm(seen[:,:2],axis=1).min()),
           "matched_witnesses":len(seen),"available_path_m":None,"speed_mps":None,
           "model_stopping_distance_m":None,"model_margin_m":None,
           "input_lead_to_reported_impact_s":(event["impact_ns"]-ready)/1e9 if event.get("impact_ns") else None}
    if receipt_pose is not None and velocity is not None:
        local = (fixed-receipt_pose[:3,3]) @ receipt_pose[:3,:3]
        available = path_clearance(local[:,:2],half,velocity)
        speed = float(np.linalg.norm(velocity[:2]))
        cfg = TerrainConfig()
        # Decision time uses receipt-time geometry/speed, so sensor age is
        # already accounted for in the geometric re-projection.
        required = speed*cfg.terrain_latency_s + speed**2/(2*cfg.terrain_brake_mps2)
        out.update(speed_mps=speed, yaw_rate_radps=float(velocity[2]), available_path_m=available,
                   footprint_clearance_m=float(np.linalg.norm(np.maximum(np.abs(local[:,:2])-half,0.),axis=1).min()),
                   model_stopping_distance_m=required, model_margin_m=None if available is None else available-required)
    out["recorded_stop"] = measured_stop(reg.velocities,ready,event.get("impact_ns") or event["end_ns"])
    return out


def calibrations(folder, topic):
    infos = {}
    for rec in io.records(folder,[topic]):
        m = rec.ros_msg
        k = tuple(m.k[i] for i in (0,4,2,5))
        if not all(map(math.isfinite,k)) or min(k[:2])<=0:
            continue
        infos[io.stamp(m.header)] = (m.header.frame_id,m.width,m.height,k,rec.log_time_ns)
    return infos


def lidar_hits(scans, reg, event):
    """Count locally measured laser endpoints within the same 3-D target box."""
    seen = hits = with_pose = 0
    first = None
    for available,s in zip(*scans):
        ts = round(s[0]*1e9)
        end = event.get("impact_ns") or event["end_ns"]
        if not (event["start_ns"]<=ts<=end and available<=end):
            continue
        seen += 1
        r=np.asarray(s[1])
        keep=np.flatnonzero(np.isfinite(r)&(r>=s[4])&(r<=s[5])&(r>0))
        angle=s[2]+keep*s[3]
        xy=np.column_stack((np.cos(angle)*r[keep],np.sin(angle)*r[keep],np.zeros(len(keep))))
        xyz=xy @ s[6].T + s[7]
        if event["frame"]=="sim_start":
            truth,body=io.vehicle_pose(ts,reg.truth),io.vehicle_pose(ts,reg.odom)
            if truth is None or body is None:
                continue
            fixed=truth @ np.linalg.inv(body)
            xyz=xyz @ fixed[:3,:3].T + fixed[:3,3]
        with_pose+=1
        n=int(in_region(xyz,event).sum())
        if n:
            hits+=1
            if first is None:
                first={"scan_stamp_ns":ts,"registered_scan_receipt_ns":available,"endpoints_in_roi":n}
    return {"registered_scans_in_window":seen,"scans_with_target_frame":with_pose,
            "scans_with_positive_3d_roi_return":hits if with_pose else None,"first_positive_roi_return":first,
            "measurement":"beam endpoint inside registered 3-D box; separate from retained-memory scan clearing"}


def score_stream(run, folder, topics, reg, scans, params, vehicle, event):
    image, info = topics
    sampled = topics == SAMPLE
    infos = calibrations(folder, info)
    if not sampled and folder != run/"bag":
        infos.update(calibrations(run/"bag",info))
    # The physical aligned launch admits an exact aligned CameraInfo with
    # native depth. Historic clips may predate that topic or omit it.
    certified = {}
    if not reg.truth[0]:
        for p in dict.fromkeys((run/"bag",folder)):
            for r in io.records(p,["/camera/camera/aligned_depth_to_color/camera_info"]):
                certified[io.stamp(r.ros_msg.header)]=r.log_time_ns
    kwargs = {f.name:params[f.name] for f in fields(DepthConfig) if f.name in params}
    kwargs["base_height"] = vehicle["wheel_radius"]
    half = vehicle.get("footprint_half")
    if half is not None:
        kwargs["corridor_half_width"] = half[1]
    if sampled:
        kwargs["decimation"] = 1  # recorded intrinsics already describe sampled pixels
    cfg = DepthConfig(**kwargs)
    pipeline = DepthPipeline(cfg, params["obstacle_confirm_frames"], params["drop_confirm_frames"])
    counts = Counter()
    first = first_moving = first_raw = first_retained = prior = previous_ready = first_ts = end_ts = None
    next_frame = 0.
    seen_mark_frame = False
    active_begin = event["start_ns"]
    active_end = event.get("impact_ns") or event["end_ns"]
    for rec in io.records(folder,[image]):
        ts = io.stamp(rec.ros_msg.header)
        receipt = rec.log_time_ns
        if ts>active_end and receipt>active_end:
            break
        m = rec.ros_msg
        counts["read_images"] += 1
        if ts < active_begin:
            counts["images_before_window"] += 1
        in_window = active_begin <= ts <= active_end and receipt <= active_end
        if in_window:
            counts["images_in_window"] += 1
            first_ts = ts if first_ts is None else min(first_ts,ts)
            end_ts = ts if end_ts is None else max(end_ts,ts)
        if receipt/1e9 < next_frame:
            continue
        period = 1/params["process_hz"]
        next_frame = max(next_frame+period, receipt/1e9+.2*period)
        if not -50_000_000 <= receipt-ts < 350_000_000 or (prior is not None and ts<=prior):
            pipeline.reset_confirmation()
            counts["bad_stamp"] += int(in_window)
            continue
        if prior is not None and ts-prior>350_000_000:
            pipeline.reset_confirmation()
            counts["confirmation_gaps"] += int(in_window)
        prior = ts
        cal = infos.get(ts)
        if not reg.truth[0] and ts not in certified:
            counts["uncertified_physical_rgbd_pair"] += int(in_window)
            pipeline.reset_confirmation()
            continue
        transforms = reg.transforms(ts,m.header.frame_id,event["frame"])
        pose_ready=reg.pose_ready_ns(ts)
        if cal is None or cal[:3] != (m.header.frame_id,m.width,m.height) or transforms is None or pose_ready is None:
            counts["missing_calibration_or_stamped_pose"] += int(in_window)
            pipeline.reset_confirmation()
            continue
        ready=max(receipt,cal[4],certified.get(ts,0),pose_ready,previous_ready or 0)
        if ready-ts >= 350_000_000 or ready > active_end:
            pipeline.reset_confirmation()
            counts["registration_expired_or_after_window"] += int(in_window)
            continue
        if previous_ready is not None:
            left,right=bisect_right(scans[0],previous_ready),bisect_right(scans[0],ready)
            for scan in scans[1][left:right]:
                pipeline.memory.clear_scan(*scan[:8])
            if in_window:
                counts["registered_scans_applied"]+=right-left
        previous_ready=ready
        body, camera, target_base = transforms
        data,scale = native_depth(m.data,m.width,m.height,m.step,m.encoding,m.is_bigendian,params["depth_scale"])
        result = pipeline.update(ts/1e9,data,scale,cal[3],camera[:3,:3],camera[:3,3],body[:3,:3],body[:3,3])
        pipeline.memory.expire(ready/1e9)
        if not in_window:
            continue
        counts["evaluated_images"] += 1
        counts["frames_with_any_confirmed_marks"] += int(bool(len(result.obstacles)))
        for key, label in (("obstacle_points_base","raw"),("confirmed_obstacle_points_base","confirmed")):
            witnesses = result.extra[key]
            located = witnesses @ target_base[:3,:3].T + target_base[:3,3]
            matched = witnesses[in_region(located,event)]
            if not len(matched):
                continue
            counts[label+"_roi_frames"] += 1
            if label=="raw" and first_raw is None:
                first_raw={"capture_ns":ts,"image_recorded_ns":receipt,"registered_inputs_ready_ns":ready}
            if label=="confirmed":
                seen_mark_frame = True
                if first is None or first_moving is None:
                    mark = first_mark(event,ts,receipt,ready,target_base,matched,reg,half) if half is not None else {
                        "capture_ns":ts,"registered_inputs_ready_ns":ready,"reason":"no recorded footprint","speed_mps":None}
                    if first is None:
                        first = mark
                    if first_moving is None and mark.get("available_path_m") is not None:
                        first_moving = mark
        # /depth/objects exports 2-D cell centres. Require a retained 3-D
        # surface witness inside the independent target box to assign identity.
        if pipeline.memory.cells:
            witnesses=np.concatenate([cell.witnesses for cell in pipeline.memory.cells.values()])
            roll_to_target = target_base @ np.linalg.inv(body)
            xyz=witnesses @ roll_to_target[:3,:3].T+roll_to_target[:3,3]
            n=int(in_region(xyz,event).sum())
            if n:
                counts["retained_roi_frames"]+=1
                if first_retained is None:
                    first_retained={"capture_ns":ts,"registered_inputs_ready_ns":ready,"matched_3d_witnesses":n,
                                    "measured_objects_publication_ns":None}
    gaps=[]
    if not counts["images_in_window"]:
        gaps.append("no depth exposures overlap event window")
    if not counts["registered_scans_applied"]:
        gaps.append("no registered LiDAR clearance in this stream/window")
    if counts["missing_calibration_or_stamped_pose"]:
        gaps.append("missing exposure-time TF, truth or intrinsics")
    if counts["bad_stamp"] or counts["confirmation_gaps"]:
        gaps.append("temporal confirmation reset at acquisition gaps")
    if counts["uncertified_physical_rgbd_pair"]:
        gaps.append("no exact aligned RGBD camera-info stamp; uncertified frames supplied no marks or clearing")
    if sampled:
        gaps.append("decimated samples omit intervening native exposures; native-rate outcome cannot be reconstructed")
    if first_ts is not None and (first_ts-active_begin>350_000_000 or active_end-end_ts>350_000_000):
        gaps.append("partial event window")
    return {"source":str(folder),"image_topic":image,"input_resolution":"reduced" if sampled else "native",
            "counts":dict(counts),"first_raw_roi_candidate":first_raw,"first_roi_mark":first,
            "first_retained_roi_witness":first_retained,"first_moving_straight_in_path_mark":first_moving,
            "observed_mark":seen_mark_frame if counts["evaluated_images"] else None,
            "first_image_ns":first_ts,"last_image_ns":end_ts,"evidence_gaps":gaps,
            "verdict":"confirmed_in_recorded_frames" if seen_mark_frame else
                      "no_confirmation_in_evaluated_frames" if counts["evaluated_images"] else "unobservable",
            "physical_rgbd_admission":"exact aligned info stamp required on physical runs; simulation uses exact native info",
            "timing":"recorded image/calibration/odometry/chassis receive times bound the replay inputs; transport, callback duration and actuator latency were not measured",
            "onset":"first observed confirmed ROI witness in this capture segment; earlier or unrecorded marks are possible"}


def analyze(run, event=None):
    if run.is_file() and run.suffix==".mcap" and run.parent.name=="bag":
        run=run.parent.parent  # score segmented boot and locate its snapshots/clips
    folder = run/"bag"
    result = {"run":str(run),"scorecard":None,"streams":[],"event":event,"evidence_gaps":[],
              "reader_backend":io.reader_backend(),
              "reported_incidents":known_reports(run)}
    if event is not None:
        validate(event,run)
    if not io.segments(folder):
        result["evidence_gaps"].append("run boot MCAP unavailable")
        return result
    result["scorecard"] = score(run)
    captures = [folder, *(p for p in sorted((run/"clips").glob("*")) if io.segments(p))]
    result["input_sha256"] = {str(f):sha(f) for p in captures for f in io.segments(p)}
    reg = io.Registration(folder)
    result["odometry_span_ns"] = [reg.first_odom_ns,reg.last_odom_ns]
    result["capture_sources"] = []
    for p in captures:
        for topics in (NATIVE,SAMPLE):
            if next(io.records(p, [topics[0]]),None) is not None:
                result["capture_sources"].append([str(p),topics[0]])
    result["reported_incidents"]=known_reports(run,result["odometry_span_ns"],result["capture_sources"])
    if event is None:
        result["evidence_gaps"].append("independent target annotation and event window not supplied")
        return result
    params = yaml.safe_load(DEPTH_CONFIG.read_text(encoding="utf8"))["depth_obstacles"]["ros__parameters"]
    vp = run/"config/rover.yaml"
    if not vp.exists():
        result["evidence_gaps"].append("no vehicle geometry snapshot")
        return result
    vehicle = yaml.safe_load(vp.read_text(encoding="utf8"))["drive"]["ros__parameters"]
    if not reg.odom[0] or event["end_ns"]<reg.first_odom_ns or event["start_ns"]>reg.last_odom_ns:
        result["evidence_gaps"].append("no odometry in event window")
        return result
    scans = io.lidar(run,reg)
    result["registered_lidar_samples_in_boot"] = dict(Counter(s[9] for s in scans[1]))
    result["lidar_target_returns"]=lidar_hits(scans,reg,event)
    package=ROOT/"ros2_ws/src/rover_autonomy/rover_autonomy"
    sources=[package/(name+".py") for name in ("depth_pipeline","depth_filter","native_depth","depth_obstacles",
             "floor_support","elevation","drop_tracker","retained_objects","terrain")]
    sources.extend((DEPTH_CONFIG, ROOT/"ros2_ws/src/rover_lidar/rover_lidar/wheel_returns.py",
                    ROOT/"ros2_ws/src/rover_lidar/config/lidar.yaml", ROOT/"tools/replay_d455.py",
                    Path(__file__).resolve(), Path(io.__file__).resolve()))
    result["source_sha256"] = {str(p.relative_to(ROOT)):sha(p) for p in sources}
    result["vehicle_config_sha256"] = sha(vp)
    cfg = TerrainConfig()
    result["braking_model"] = {"deceleration_mps2":cfg.terrain_brake_mps2,"latency_s":cfg.terrain_latency_s,
          "footprint_half_m":vehicle.get("footprint_half"),
          "parameter_source":"merged Escape declares its braking defaults from rover_autonomy.terrain.TerrainConfig; no recorded dynamic overrides applied",
          "measurement":"straight-line kinematic distance at registered input availability; available_path_m is null outside measured translation corridor or when rotating; does not include policy stand-off or estimate measured wheel deceleration"}
    for path,topic in result["capture_sources"]:
        result["streams"].append(score_stream(run,Path(path),SAMPLE if topic==SAMPLE[0] else NATIVE,
                                             reg,scans,params,vehicle,event))
    if not any(s["counts"].get("evaluated_images") for s in result["streams"]):
        result["evidence_gaps"].append("no registered depth images in event window")
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__,formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("run",type=Path)
    group=p.add_mutually_exclusive_group(required=True)
    group.add_argument("--event",type=Path)
    group.add_argument("--inventory",action="store_true")
    p.add_argument("--output",type=Path)
    args=p.parse_args()
    try:
        event=json.loads(args.event.read_text(encoding="utf-8-sig")) if args.event else None
        out=analyze(args.run,event)
        if args.event:
            out["annotation_sha256"]=sha(args.event)
        text=json.dumps(out,indent=2,allow_nan=False)
        if args.output:
            args.output.write_text(text+"\n",encoding="utf8")
        else:
            print(text)
    except (ValueError, OSError, KeyError, ImportError) as exc:
        p.exit(2, f"{p.prog}: {exc}\n")


if __name__=="__main__":
    main()
