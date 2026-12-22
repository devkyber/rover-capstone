"""Replay native depth memory from boot, including sampled-image gaps between raw clips.

No ROS or vehicle access. Missing full-resolution captures and truncated tails
are reported, never interpolated into vacancy. This is an observation replay,
not a closed-loop navigation or consumer-delivery qualification.
"""
import argparse
from bisect import bisect_right
from dataclasses import asdict, fields
import json
from pathlib import Path
import subprocess
import sys
import math
from tempfile import TemporaryDirectory
from types import SimpleNamespace

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[2]

errors = set()
FLOOR_VIEWS = ['clear','range','upper_blocked','outside_image','occluded','missing_returns',
               'raised_return','insufficient_floor','unobserved_plane','native_support','lidar_support','drop']


def select_steering(steering, names, stamp, received, max_age):
    """Use only healthy feedback already received, dated at/before exposure."""
    at = bisect_right(steering,received,key=lambda row:row[0])-1
    reason = 'absent'
    for receipt,status in reversed(steering[:at+1]):
        write=status.get('wheel_write') or {}; angles=status.get('steer_deg') or {}
        t=write.get('stamp_ns',0)
        if status.get('ready') is not True or status.get('bus_failures') != 0:
            reason='not_ready_or_faulted'; break
        if (type(t) is not int or t<=0 or
            not all(type(angles.get(n)) in (int,float) and math.isfinite(angles[n]) for n in names)):
            reason='invalid_feedback'; break
        if t > stamp:
            reason='future_only'; continue
        if stamp-t <= max_age*1e9:
            maximum=max(abs(angles[n]) for n in names)
            return dict(state='straight' if maximum<=5 else 'outward' if maximum>=60 else 'turned',
                        angles_deg=[angles[n] for n in names],age_s=(stamp-t)/1e9,
                        stamp_ns=t,received_ns=receipt,reason='healthy')
        reason='stale'; break
    return dict(state='missing',angles_deg=None,age_s=None,reason=reason)


def select_held_steering(steering, feedback, names, stamp, received, max_age, lag):
    """Receipt-causal WheelStates with a bounded held-target lag trajectory.

    Drive status owns readiness/faults. Feedback timestamps own the measured
    angle/rate; a successful write timestamp is not a newer steering read.
    """
    at = bisect_right(steering,received,key=lambda row:row[0])-1
    if at < 0 or steering[at][1].get('ready') is not True or steering[at][1].get('bus_failures') != 0:
        return dict(state='missing',angles_deg=None,age_s=None,reason='not_ready_or_faulted')
    candidates = [row for row in feedback if row[0] <= received and row[1] <= stamp]
    if candidates:
        receipt,t,angles,rates,healthy = max(candidates,key=lambda row:row[1])
        if not healthy:
            return dict(state='missing',angles_deg=None,age_s=None,reason='invalid_feedback')
        age=(stamp-t)/1e9
        if age <= max_age+4*lag:
            maximum=max(abs(a) for a in angles)
            return dict(state='straight' if maximum<=5 else 'outward' if maximum>=60 else 'turned',
                        angles_deg=angles,rates_deg_s=rates,age_s=age,stamp_ns=t,received_ns=receipt,
                        reason='healthy' if age<=max_age else 'held_lag')
    # Legacy archives can lack WheelStates. Healthy status feedback is a held
    # angle, with zero measured angular rate; never substitute future feedback.
    result=select_steering(steering,names,stamp,received,max_age+4*lag)
    if result['state']!='missing':
        result['rates_deg_s']=[0.]*len(names)
        if result['age_s']>max_age: result['reason']='held_lag'
    return result


def records(file, topics=None):
    from mcap.reader import NonSeekingReader
    from mcap_ros2.decoder import DecoderFactory

    with open(file, 'rb') as stream:
        reader = NonSeekingReader(stream, decoder_factories=[DecoderFactory()])
        try:
            for _, channel, message, decoded in reader.iter_decoded_messages(topics=topics, log_time_order=False):
                yield SimpleNamespace(ros_msg=decoded, log_time_ns=message.log_time, channel=channel)
        except Exception as error:
            # All complete records before an unfinished MCAP tail remain evidence.
            errors.add(f'{Path(file).name}: {type(error).__name__}: {error}')


def pose_values(pose):
    return [*pose[:3,:3].ravel(), *pose[:3,3]]


def frame_laser(static, face):
    """Same capture-time base_link <- laser transform as the depth node."""
    mount = static.get(('chassis_link', 'laser'))
    return [] if mount is None else pose_values(face @ mount)


def yaw_events(twists, index, receipt, events):
    """Feed received yaw samples. Native yaw_at needs a bracket around capture."""
    while index < len(twists):
        arrived, ts, rate = twists[index]
        if arrived > receipt:
            break
        events.append(f"yaw {ts} {'nan' if rate is None else rate}")
        index += 1
    return index


def analyze(executable, run, target, output, unoccluded_control=False):
    # Steering selection is also tested without the optional bag/replay stack.
    import numpy as np
    import yaml
    from scipy.spatial.transform import Rotation, Slerp

    sys.path[:0] = [str(ROOT/'tools'), str(PACKAGE), str(ROOT/'ros2_ws/src/rover_lidar')]
    import replay_d455 as replay
    from rover_autonomy.depth_filter import DepthConfig
    sys.path[:0] = [str(PACKAGE.parent/p) for p in ('rover_drive', 'rover_core')]
    from rover_drive.controller import configured_steering_limits

    replay.read_ros2_messages = records
    errors.clear()
    params = yaml.safe_load((PACKAGE/'config/depth.yaml').read_text(encoding='utf8'))['depth_obstacles']['ros__parameters']
    geometry = yaml.safe_load((PACKAGE.parent/'rover_drive/config/rover.yaml').read_text(encoding='utf8'))['drive']['ros__parameters']
    geometry.update(yaml.safe_load((run/'config/rover.yaml').read_text(encoding='utf8'))['drive']['ros__parameters'])
    params['base_height'] = geometry['wheel_radius']
    params['corridor_half_width'] = geometry['footprint_half'][1]
    cfg = DepthConfig(**{f.name: params[f.name] for f in fields(DepthConfig) if f.name in params})
    twists = []
    trajectory, chassis = replay.odometry(run, twists=twists), replay.chassis_poses(run)
    twists.sort(key=lambda item: item[0])
    mount, _, _ = replay.calibration(run)
    assert mount is not None, 'missing recorded optical mount'
    main = next((run/'bag').glob('*.mcap'))
    static = {}
    correction = []
    steering, scans, feedback = [], [], []
    infos, captures = {}, []
    raw_intervals = []
    topics = ['/tf_static','/tf','/rover/drive_status','/rover/wheel_states','/scan_upright',
              '/rover/depth_sample/image','/rover/depth_sample/camera_info']
    for rec in records(main, topics):
        msg, topic = rec.ros_msg, rec.channel.topic
        if topic == '/tf_static':
            for tf in msg.transforms: static[tf.header.frame_id,tf.child_frame_id] = replay.transform(tf.transform)
        elif topic == '/tf':
            for tf in msg.transforms:
                if (tf.header.frame_id,tf.child_frame_id) == ('map','odom'):
                    correction.append((replay.stamp(tf.header),replay.transform(tf.transform)))
        elif topic == '/rover/drive_status':
            try: status = json.loads(msg.data)
            except ValueError: status = {}
            steering.append((rec.log_time_ns,status))
        elif topic == '/rover/wheel_states':
            wheels={w.name:w for w in msg.wheels}
            names=list(geometry['wheels'])
            healthy=all(n in wheels and not wheels[n].hardware_error and
                        math.isfinite(wheels[n].steer) and math.isfinite(wheels[n].steer_rate) for n in names)
            feedback.append((rec.log_time_ns,replay.stamp(msg.header),
                [math.degrees(wheels[n].steer) for n in names] if healthy else [],
                [math.degrees(wheels[n].steer_rate) for n in names] if healthy else [],healthy))
        elif topic == '/scan_upright': scans.append(rec)
        elif topic.endswith('camera_info'): infos['sample',replay.stamp(msg.header)] = msg
        else: captures.append((rec,True))
    for file in sorted((run/'clips').glob('*/*.mcap')):
        stamps = []
        for rec in records(file,[replay.DEPTH,replay.DINFO]):
            if rec.channel.topic == replay.DINFO: infos['raw',replay.stamp(rec.ros_msg.header)] = rec.ros_msg
            else:
                captures.append((rec,False)); stamps.append(replay.stamp(rec.ros_msg.header))
        if stamps: raw_intervals.append((min(stamps),max(stamps)))
    captures = [(rec,sampled) for rec,sampled in captures if not sampled or not any(
        a <= replay.stamp(rec.ros_msg.header) <= b for a,b in raw_intervals)]
    captures.sort(key=lambda item: replay.stamp(item[0].ros_msg.header))
    correction.sort(key=lambda item:item[0]); steering.sort(key=lambda item:item[0])
    scans.sort(key=lambda rec:replay.stamp(rec.ros_msg.header))
    correction_times = [t for t,_ in correction]
    assert correction, 'target cannot be evaluated without recorded map -> odom'
    names = list(geometry['wheels'])
    lag = geometry['steer_profile_velocity']*.229*6/(geometry['steer_profile_accel']*214.577/10)
    wheel_values = [value for w in configured_steering_limits(geometry)
                    for value in (*w[:4],math.degrees(w[4]),math.degrees(w[5]))]
    counts = dict(raw=0,sampled=0,missing_pose=0,missing_info=0,scans=0,scan_pose_gaps=0,
                  full_sweep_frames=0,measured_steering_frames=0,interpolated_recording_gaps=0,
                  max_interpolated_gap_s=0.)
    def matched_pose(stamp, stream):
        p = replay.vehicle_pose(stamp,stream)
        if p is not None: return p
        times, poses = stream
        i = int(np.searchsorted(times,stamp))
        if i == 0 or i == len(times): return None
        # Offline diagnostic only: quantify interpolation of missing recorder TF.
        gap = (int(times[i])-int(times[i-1]))/1e9
        counts['interpolated_recording_gaps']+=1
        counts['max_interpolated_gap_s']=max(counts['max_interpolated_gap_s'],gap)
        a,qa=poses[i-1]; b,qb=poses[i]; weight=(stamp-times[i-1])/(times[i]-times[i-1])
        p=np.eye(4); p[:3,3]=(1-weight)*a+weight*b
        p[:3,:3]=Slerp([0.,1.],Rotation.from_quat([qa,qb]))([weight])[0].as_matrix()
        return p
    def steering_event(stamp, received):
        selected=select_held_steering(steering,feedback,names,stamp,received,params['self_steering_max_age_s'],lag)
        if selected['state']!='missing':
            events.append(' '.join(map(str,['steering_rates',selected['stamp_ns'],
                *selected['angles_deg'],*selected['rates_deg_s']])))
        return selected
    metadata = []
    with TemporaryDirectory() as folder:
        folder = Path(folder)
        events = [f"{params['obstacle_confirm_frames']} {' '.join(map(str,geometry['footprint_half']))}"]
        events += [f'{name} {int(v) if isinstance(v,bool) else v}' for name,v in asdict(cfg).items()]
        events.extend(['audit_vacancy', 'compact'])
        events.append(f'steering_lag {lag}')
        events.append(' '.join(map(str,['self_geometry_limits',0 if unoccluded_control else 4,geometry['tyre_outer_radius'],
            geometry['tyre_width']/2,params['self_module_radius'],int(params['self_steering_max_age_s']*1e9),
            *([] if unoccluded_control else wheel_values)])))
        scan_index = yaw_index = 0
        for index,(rec,sampled) in enumerate(captures):
            msg = rec.ros_msg; stamp = replay.stamp(msg.header)
            body, face = matched_pose(stamp,trajectory), matched_pose(stamp,chassis)
            info = infos.get(('sample' if sampled else 'raw',stamp))
            if body is None or face is None: counts['missing_pose']+=1; continue
            if info is None: counts['missing_info']+=1; continue
            while (scan_index < len(scans) and scans[scan_index].log_time_ns <= rec.log_time_ns
                   and replay.stamp(scans[scan_index].ros_msg.header) <= stamp):
                scan = scans[scan_index].ros_msg; scan_index+=1
                ts = replay.stamp(scan.header)
                bs, fs = matched_pose(ts,trajectory), matched_pose(ts,chassis)
                if bs is None or fs is None: counts['scan_pose_gaps']+=1; continue
                if scan.header.frame_id == 'laser_upright':
                    laser = np.eye(4); laser[:3,3] = (fs@static['chassis_link','laser'])[:3,3]
                else: laser = fs@static['chassis_link','laser']
                yaw_index = yaw_events(twists, yaw_index, scans[scan_index-1].log_time_ns, events)
                events.append('steering_missing')
                steering_event(ts,scans[scan_index-1].log_time_ns)
                events.append('scan_self '+' '.join(map(str,pose_values(np.linalg.inv(fs)@laser))))
                events.append(f'source_ns {ts}')
                events.append(' '.join(map(str,['scan',ts/1e9,scan.angle_min,scan.angle_increment,
                    scan.range_min,scan.range_max,len(scan.ranges),*pose_values(bs@laser),*scan.ranges])))
                counts['scans']+=1
            # Only feedback received by this image's receipt can explain it.
            yaw_index = yaw_events(twists, yaw_index, rec.log_time_ns, events)
            events.append('steering_missing')
            selected=steering_event(stamp,rec.log_time_ns)
            counts['full_sweep_frames' if selected['state']=='missing' else 'measured_steering_frames']+=1
            events.append('self_pose '+' '.join(map(str,pose_values(mount))))
            path = folder/f'{index}.raw'; path.write_bytes(bytes(msg.data))
            frame_mount = frame_laser(static, face)
            events.append(f'source_ns {stamp}')
            events.append(' '.join(map(str,['frame',stamp/1e9,msg.width,msg.height,msg.step,
                int(msg.encoding=='32FC1'),int(msg.is_bigendian),1. if msg.encoding=='32FC1' else params['depth_scale'],
                *replay.intrinsics(info),int(bool(frame_mount)),json.dumps(str(path)),
                *pose_values(face@mount),*pose_values(body),*frame_mount])))
            c = max(0,bisect_right(correction_times,stamp)-1)
            metadata.append((stamp,sampled,correction[c][1] if correction else np.eye(4),selected))
            counts['sampled' if sampled else 'raw']+=1
        event_file = folder/'events.txt'; event_file.write_text('\n'.join(events),encoding='utf8')
        result_file = folder/'result.txt'
        with result_file.open('w') as stream:
            subprocess.run([str(executable),str(event_file),'cpu'],stdout=stream,check=True)
        rows, data, i, vacancies, tracked, tracked_vacancies = [], {}, 0, [], set(), []
        for line in result_file.read_text().splitlines():
            key,*values = line.split()
            if key != 'end': data[key]=values; continue
            stamp,sampled,correction_at,selected = metadata[i]; i+=1
            objects = np.asarray(data['objects'],float).reshape(-1,2)
            world = np.column_stack((objects,np.zeros(len(objects))))@correction_at[:3,:3].T+correction_at[:3,3]
            distance = np.linalg.norm(world[:,:2]-target,axis=1)
            keys=[tuple(np.floor(p/cfg.voxel).astype(int)) for p in objects]
            if not tracked and (distance<=.08).any():
                tracked.update(k for k,near in zip(keys,distance<=.08) if near)
            candidates=np.asarray(data['candidates'],float).reshape(-1,2)
            candidates=(candidates+.5)*cfg.voxel
            candidates_world=np.column_stack((candidates,np.zeros(len(candidates))))@correction_at[:3,:3].T+correction_at[:3,3]
            for x,y,t,source in np.asarray(data['vacancy'],float).reshape(-1,4):
                ci=max(0,bisect_right(correction_times,int(round(t*1e9)))-1)
                transform=correction[ci][1] if correction else np.eye(4)
                p=transform@np.array([x,y,0.,1.])
                if np.linalg.norm(p[:2]-target)<=.08:
                    vacancies.append(dict(stamp_ns=int(round(t*1e9)),source='floor' if source==1 else 'lidar',
                                          odom_xy=[x,y],map_xy=p[:2].tolist()))
                if tuple(np.floor(np.array([x,y])/cfg.voxel).astype(int)) in tracked:
                    tracked_vacancies.append(dict(stamp_ns=int(round(t*1e9)),source='floor' if source==1 else 'lidar'))
            mask=list(map(int,data['mask_counts']))
            inspections=[]
            for x,y,why,requires_floor in np.asarray(data['floor_views'],float).reshape(-1,4):
                if tuple(np.floor(np.array([x,y])/cfg.voxel).astype(int)) in tracked:
                    inspections.append(dict(odom_xy=[x,y],reason=FLOOR_VIEWS[int(why)],requires_floor=bool(requires_floor)))
            rows.append(dict(stamp_ns=stamp,sampled=sampled,steering=selected,
                             memory_trace=json.loads(data['memory_trace'][0]),
                             masked_rays=mask[0],analysis_rays=mask[1],masked_valid_rays=mask[2],valid_rays=mask[3],
                             original_cell_floor_views=inspections,
                             near_target=int((distance<=.08).sum()),
                             objects=len(objects),candidates=len(candidates),
                             original_odom_cells_present=len(tracked.intersection(keys)),
                             original_odom_cells_reobservation_candidates=len(tracked.intersection(
                                 tuple(np.floor(p/cfg.voxel).astype(int)) for p in candidates)),
                             target_reobservation_candidates=int((np.linalg.norm(candidates_world[:,:2]-target,axis=1)<=.08).sum())))
            data={}
        assert len(rows)==len(metadata)>0, 'no complete native replay exposures'
    coverage = {}
    for state in ('straight','turned','outward','missing'):
        subset=[r for r in rows if r['steering']['state']==state]
        total=sum(r['analysis_rays'] for r in subset)
        valid=sum(r['valid_rays'] for r in subset)
        coverage[state]=dict(frames=len(subset),masked_fraction=sum(r['masked_rays'] for r in subset)/max(1,total),
                            masked_valid_fraction=sum(r['masked_valid_rays'] for r in subset)/max(1,valid),
                            empty_snapshots=sum(r['objects']==0 for r in subset),
                            max_feedback_age_s=max((r['steering']['age_s'] for r in subset if r['steering']['age_s'] is not None),default=None))
    from collections import Counter
    floor_reasons=Counter(view['reason'] for r in rows for view in r['original_cell_floor_views'])
    fallback_reasons=Counter(r['steering']['reason'] for r in rows if r['steering']['state']=='missing')
    report = dict(run=run.name,target_map_m=target,unoccluded_control=unoccluded_control,counts=counts,raw_intervals_ns=raw_intervals,
                  steering_coverage=coverage, yaw_samples=yaw_index, laser_mount=('chassis_link','laser') in static,
                  fallback_reasons=fallback_reasons,original_cell_floor_view_counts=floor_reasons,
                  complete_native_frames=len(rows),target_frames_occupied=sum(r['near_target']>0 for r in rows),
                  first_target_hit_ns=next((r['stamp_ns'] for r in rows if r['near_target']),None),
                  last_target_hit_ns=next((r['stamp_ns'] for r in reversed(rows) if r['near_target']),None),
                  target_vacancies=vacancies,
                  original_odom_keys=[list(map(int,k)) for k in sorted(tracked)],original_odom_vacancies=tracked_vacancies,
                  recording_errors=sorted(errors),
                  limitations=['Between raw clips, sparse recorder previews are replayed with their own intrinsics; full native exposures are absent.',
                              'Pose brackets longer than 100 ms are interpolated only for this offline diagnostic and counted; they cannot qualify live clearing.',
                              'Capture order and recorded poses test geometry; DDS/consumer delivery and changed trajectories are untested.'],rows=rows)
    output.write_text(json.dumps(report,indent=2),encoding='utf8')
    print(json.dumps({k:v for k,v in report.items() if k!='rows'},indent=2))


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cpp',type=Path,required=True)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--target',nargs=2,type=float,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--unoccluded-control',action='store_true',help='test-only comparison with unfiltered rays')
    args=parser.parse_args()
    analyze(args.cpp.resolve(),args.run,args.target,args.output,args.unoccluded_control)
