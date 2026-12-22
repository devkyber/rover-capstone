"""Receipt-paired native depth regression, following Astra 10 paired.json.

The native event file includes raw clips and recorder previews from boot.
Only previews whose image and recorded collision cloud both arrived before
the command qualify as consumer pairs. Both revisions use identical poses,
images and scans. This is a depth-only recorded-trajectory check.
"""
import argparse
from bisect import bisect_right
from collections import Counter
import json
from pathlib import Path
import subprocess
import sys


def causal_capture(received, now, max_age=350000000):
    """Newest capture already received; a later stale receipt cannot hide it."""
    end = bisect_right(received, (now, 2**63))
    eligible = [(receipt, stamp) for receipt, stamp in received[:end]
                if 0 <= now-stamp < max_age]
    return max(eligible, key=lambda row: row[1]) if eligible else None


def stream(executable, event_file, cached=None):
    import numpy as np
    if cached and cached.with_suffix('.events').read_bytes() != event_file.read_bytes():
        raise ValueError('baseline cache does not match these replay events')
    result={}; row={}; stamp=None
    proc = None if cached else subprocess.Popen(
        [str(executable.resolve()),str(event_file.resolve()),'cpu'], stdout=subprocess.PIPE,text=True)
    transcript = None if cached else event_file.with_suffix('.out').open('w',encoding='utf8')
    source = cached.open() if cached else proc.stdout
    for line in source:
        if transcript: transcript.write(line)
        key,*values=line.split()
        if key=='frame': stamp=round(float(values[0])*1e9)
        elif key in ('collision','collision_keys','candidates','objects','guard','drop_lips'):
            row[key]=np.asarray(values,float).reshape(-1,2)
        elif key=='patch':
            w,h,x,y,*data=map(float,values)
            row[key]=(np.asarray(data,int).reshape(int(h),int(w)),x,y,.1)
        elif key=='mask_counts': row[key]=list(map(int,values))
        elif key=='end':
            result[stamp]=row; row={}
    source.close()
    if transcript: transcript.close()
    if proc and proc.wait(): raise RuntimeError(f'native replay failed: {executable}')
    return result


def run(args):
    import numpy as np
    sys.path[:0]=[str(Path(__file__).resolve().parent),str(Path(__file__).resolve().parents[4]/'tools')]
    import replay_depth_vacancy as vacancy
    import replay_d455 as replay
    replay.read_ros2_messages=vacancy.records
    trajectory=replay.odometry(args.run)
    metadata=json.loads(args.metadata.read_text())
    exact={round(row['stamp_ns']/1e9*1e9):row['stamp_ns'] for row in metadata}
    guard_cfg=replay.command_guard_config()
    cfg=guard_cfg[2]
    import yaml
    from types import SimpleNamespace
    from rover_autonomy.terrain import wheel_swept_limit
    from rover_autonomy.floor_support import motion_policy
    geometry=yaml.safe_load((args.run/'config/rover.yaml').read_text())['drive']['ros__parameters']
    wheels=[SimpleNamespace(**{k:w.get(k,0.) for k in ('x','y','offset')}) for w in geometry['wheels'].values()]
    physical=np.asarray(geometry['footprint_half'])
    half=np.asarray([.32,.30])
    images={}; clouds={}; commands=[]; monitored=[]; image_sources=Counter()
    topics=['/rover/depth_sample/image','/depth/collision','/cmd_vel/autonomy_selected','/cmd_vel/nav',
            '/rover/collision_footprint','/odometry/local']
    odometry=[]
    for rec in vacancy.records(next((args.run/'bag').glob('*.mcap')),topics):
        msg=rec.ros_msg; topic=rec.channel.topic
        if topic.startswith('/cmd_vel/'):
            (monitored if topic.endswith('/nav') else commands).append(
                (rec.log_time_ns,[msg.linear.x,msg.linear.y,msg.angular.z]))
        elif topic=='/rover/collision_footprint':
            half=np.max(np.abs([[p.x,p.y] for p in msg.polygon.points]),axis=0)
        elif topic=='/odometry/local':
            odometry.append((replay.stamp(msg.header),float(np.hypot(msg.twist.twist.linear.x,msg.twist.twist.linear.y))))
        else:
            ts=replay.stamp(msg.header)
            if topic=='/depth/collision': clouds[ts]=rec.log_time_ns
            elif round(ts/1e9*1e9) in exact:
                images[ts]=rec.log_time_ns; image_sources['preview']+=1
    for clip in sorted((args.run/'clips').glob('*/*.mcap')):
        for rec in vacancy.records(clip,[replay.DEPTH]):
            ts=replay.stamp(rec.ros_msg.header)
            if round(ts/1e9*1e9) in exact:
                images[ts]=min(images.get(ts,rec.log_time_ns),rec.log_time_ns)
                image_sources['raw_clip']+=1
    commands.sort(); monitored.sort()
    source=args.events.read_text().splitlines()
    outputs={}
    for strict in (False,True):
        for baseline in (True,False):
            label=('base' if baseline else 'candidate')+('_strict' if strict else '')
            controls=[]
            for line in source:
                kind=line.split(' ',1)[0]
                if baseline and kind in ('self_geometry_limits','self_geometry','steering','steering_rates',
                        'steering_lag','steering_missing','self_pose','scan_self','audit_vacancy','compact'): continue
                if strict and kind in ('frame','scan'):
                    ns=round(float(line.split(' ',2)[1])*1e9)
                    if replay.vehicle_pose(ns,trajectory) is None: continue
                controls.append(line)
            events=args.output.parent/(label+'.events')
            events.write_text('\n'.join(controls))
            cached = args.cached_baseline/(label+'.out') if baseline and args.cached_baseline else None
            outputs[label]=stream(args.baseline if baseline else args.cpp,events,cached)
            print(label,len(outputs[label]),flush=True)
    common=sorted(set.intersection(*(set(rows) for rows in outputs.values())))
    # Recover integer capture stamps after the native file's double seconds.
    nearest=lambda ns:min(common,key=lambda t:abs(t-ns))
    pairs=[]; geometry_pairs=[]; excluded=dict(no_preview=0,pose_gap=0)
    exclusions=[]
    received=sorted((max(receipt,clouds[ts]),ts) for ts,receipt in images.items() if ts in clouds)
    image_received=sorted((receipt,ts) for ts,receipt in images.items())

    def pose_reason(capture, command_ns):
        key=nearest(capture)
        if abs(key-capture)>1024: return 'capture_missing_bounded_native_history'
        if replay.vehicle_pose(capture,trajectory) is None: return 'capture_pose_gap'
        if replay.vehicle_pose(command_ns,trajectory) is None: return 'command_pose_gap'
        return None

    def evaluate(capture,command_ns,command):
        key=nearest(capture)
        if abs(key-capture)>1024: return None
        at=replay.vehicle_pose(capture,trajectory); now=replay.vehicle_pose(command_ns,trajectory)
        if at is None or now is None: return None
        info={}
        for label,rows in outputs.items():
            points=rows[key]['collision']
            xyz=np.column_stack([points,np.full(len(points),.1)])@at[:3,:3].T+at[:3,3]
            cloud,_,_=replay.monitor_points(xyz,now,command_ns,([],[]),cfg)
            guard=rows[key]['guard'] @ replay.planar_axes(at).T + at[:2,3]
            local_guard=(guard-now[:2,3]) @ replay.planar_axes(now)
            drops=rows[key]['drop_lips']
            selector=replay.guard_scale(guard,capture,command_ns,now,command,half,guard_cfg,drops)
            selector=min(selector,wheel_swept_limit(local_guard,*command,wheels,guard_cfg[0],(command_ns-capture)/1e9))
            floor_scale,_=motion_policy(rows[key]['patch'],*command,*physical,observation_age=(command_ns-capture)/1e9,braking=guard_cfg[0],wheels=wheels)
            selector=min(selector,floor_scale)
            info[label]=dict(selector_scale=float(selector),inside=int(np.all(np.abs(cloud)<half,axis=1).sum()),
                             scale=float(replay.monitor_scale(cloud,command,cfg)))
        return dict(capture=capture,cmd_ns=command_ns,cmd=command,info=info)

    for ns,command in commands:
        if np.hypot(*command[:2])<=.03 and abs(command[2])<=.03: continue
        delivered=causal_capture(received,ns)
        available=causal_capture(image_received,ns)
        if delivered:
            capture=delivered[1]
            reason=pose_reason(capture,ns)
            if reason is None:
                pair=evaluate(capture,ns,command)
                pairs.append(pair)
                continue
            excluded['pose_gap']+=1
        else:
            excluded['no_preview']+=1
            if available:
                capture=available[1]
                reason=('cloud_receipt_missing' if capture not in clouds else 'cloud_received_after_command')
                missing_pose=pose_reason(capture,ns)
                if missing_pose:
                    reason+=':'+missing_pose
                else:
                    pair=evaluate(capture,ns,command)
                    pair['qualification']='image-receipt geometry only; cloud delivery unproven'
                    geometry_pairs.append(pair)
            else:
                earlier=[row for row in image_received if row[0]<=ns and row[1]<=ns]
                reason='stale_or_unsampled_capture' if earlier else 'before_first_accepted_capture'
        exclusions.append(dict(cmd_ns=ns,cmd=command,reason=reason,
                               image_capture=available[1] if available else None))
    astra=[]
    if args.astra:
        for row in json.loads(args.astra.read_text()):
            result=evaluate(row['capture'],row['cmd_ns'],row['cmd'])
            if result is None: raise RuntimeError('Astra pair missing')
            astra.append(result)
    summary={}
    for suffix in ('','_strict'):
        deltas=[(p['info']['base'+suffix]['scale'],p['info']['candidate'+suffix]['scale']) for p in pairs]
        summary['strict' if suffix else 'all_history']=dict(pairs=len(deltas),
            added_stops=sum(a>0 and b==0 for a,b in deltas),
            added_slows=sum(0<b<a-1.e-9 for a,b in deltas))
        select=[(p['info']['base'+suffix]['selector_scale'],p['info']['candidate'+suffix]['selector_scale']) for p in pairs]
        summary['strict' if suffix else 'all_history']['selector']=dict(added_stops=sum(a>0 and b==0 for a,b in select),added_slows=sum(0<b<a-1.e-9 for a,b in select))
    # Assess the original 31 sparse-status exposures using the new source.
    old=args.metadata.with_name('metadata_original.json')
    stale=[]
    if old.exists():
        odometry.sort()
        for row in json.loads(old.read_text()):
            if row['steering'].get('reason')!='stale': continue
            t=row['stamp_ns']; o=min(odometry,key=lambda r:abs(r[0]-t))
            if abs(o[0]-t)>50000000 or o[1]<=.03: continue
            current=next(r for r in metadata if r['stamp_ns']==t)
            key=min(outputs['candidate'],key=lambda ns:abs(ns-t))
            counts=outputs['candidate'][key].get('mask_counts')
            stale.append(dict(capture=t,steering=current['steering'],
                              masked_fraction=counts[0]/counts[1] if counts else None))
    geometry_summary={}
    for suffix in ('','_strict'):
        geometry_summary['strict' if suffix else 'all_history']={
            key:dict(added_stops=sum(p['info']['base'+suffix][key]>0 and p['info']['candidate'+suffix][key]==0 for p in geometry_pairs),
                     added_slows=sum(0<p['info']['candidate'+suffix][key]<p['info']['base'+suffix][key]-1.e-9 for p in geometry_pairs))
            for key in ('scale','selector_scale')}
    report=dict(run=args.run.name,summary=summary,excluded=excluded,astra_pairs=astra,
                exclusion_classes=dict(Counter(row['reason'] for row in exclusions)),exclusions=exclusions,
                image_sources=dict(image_sources),geometry_only_summary=geometry_summary,geometry_only_pairs=geometry_pairs,
                moving_stale_status_exposures=stale,pairs=pairs,
                target_snapshot=dict(exposures=len(outputs['candidate']),occupied=sum(bool(np.any(np.linalg.norm((np.column_stack((row['objects'],np.zeros(len(row['objects'])))) @ np.asarray(meta['correction'])[:3,:3].T + np.asarray(meta['correction'])[:3,3])[:,:2]-[.698,.332],axis=1)<.08)) for (ts,row),meta in zip(sorted(outputs['candidate'].items()),metadata))) if args.run.name.startswith('20261212-045547') else None,
                limitations=['Primary pairs require recorded image AND collision receipts; raw clip images are included where matched. Geometry-only pairs do not prove collision delivery.',
                    'Strict history removes >100 ms pose brackets in BOTH revisions; no camera data are invented.',
                    'Depth-only on the recorded trajectory; new inspection routes and ROS delivery are unqualified.'])
    args.output.write_text(json.dumps(report,indent=2))
    print(json.dumps(dict(summary=summary,excluded=excluded,astra_pairs=astra,
        stale_motion=len(stale),stale_still_missing=sum(r['steering']['state']=='missing' for r in stale)),indent=2))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for key in ('cpp','baseline','run','events','metadata','output'):
        parser.add_argument('--'+key,type=Path,required=True)
    parser.add_argument('--astra',type=Path)
    parser.add_argument('--cached-baseline',type=Path,help='Unchanged baseline transcripts from this exact event fixture')
    run(parser.parse_args())
