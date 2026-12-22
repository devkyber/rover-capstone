"""Audit D455 obstacle cells against surveyed free space along a fixed lab.yaml route.

This exercises the production depth pipeline on ray-cast views. The route is
scripted, so no planner/controller goal success or coverage follows from it.
"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import subprocess
import sys
import time
import types

import numpy as np
import yaml

from d455_trials import SRC, optical_to_body
from rover_autonomy.depth_filter import DepthConfig
from rover_autonomy.depth_pipeline import DepthPipeline
from rover_sim.depth_noise import StereoNoise
from rover_sim.world import World, _segments_hit_box


def rot_z(yaw):
    c,s=np.cos(yaw),np.sin(yaw)
    return np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])


def route(world, dims, alternate=False):
    way = np.array([[1.5,1.0],[1.5,3.93],[4.35,4.04],[5.7,4.04],
                    [6.85,3.5],[8.56,3.58],[8.56,5.72],[8.55,6.43]])
    if alternate:
        way = np.array([[1.5,1.0],[2.3,1.55],[2.2,3.4],[2.6,4.10],[4.3,4.10],
                        [5.55,4.08],[7.1,3.15],[8.30,3.45],[8.58,5.60],[8.9,6.3]])
    way = np.vstack((way,way[-2::-1]))
    dt = .1
    pos=np.array(world.start)
    path=[]
    waits=0
    for target in way[1:]:
        direction=target-pos[:2]
        yaw=math.atan2(direction[1],direction[0])
        turn=(yaw-pos[2]+math.pi)%(2*math.pi)-math.pi
        tsteps=max(1,math.ceil(abs(turn)/(.9*dt)))
        steps=max(1,math.ceil(np.linalg.norm(direction)/(.42*dt)))
        turns=np.column_stack((np.tile(pos[:2],(tsteps,1)),np.linspace(pos[2],pos[2]+turn,tsteps+1)[1:]))
        straight=np.column_stack((np.linspace(pos[:2],target,steps+1)[1:],np.full(steps,yaw)))
        for candidate in np.vstack((turns,straight)):
            for _ in range(301):
                world.step(dt,(pos,*dims))
                hit=world.footprint_hits(candidate,*dims)
                if hit is None:
                    pos=candidate.copy()
                elif hit != "person":
                    raise RuntimeError(f"route intersects static geometry at {candidate}")
                if world.footprint_hits(pos,*dims) is not None:
                    raise RuntimeError(f"invalid occupied sample pose {pos}")
                path.append((pos.copy(),np.array([p.pos.copy() for p in world.people])))
                if hit is None: break
                waits+=1
            else:
                raise RuntimeError(f"person blocked route at {pos} -> {candidate}")
    return path,waits


class Truth:
    def __init__(self,spec,world,voxel,dims,path):
        self.voxel=voxel
        self.shape=tuple(np.ceil(np.array(spec["size"])/voxel).astype(int))
        ij=np.indices(self.shape).reshape(2,-1).T
        centres=(ij+.5)*voxel
        self.static=np.zeros(len(centres),bool)
        # Exact line-segment / grid-square intersection, including rotated boxes.
        for x,y,xx,yy in world.segments:
            self.static |= _segments_hit_box(np.array([x,y])-centres,np.array([xx,yy])-centres,voxel/2,voxel/2)
        for x,y,w,h,deg in spec["boxes"]:
            local=(centres-[x,y]) @ rot_z(np.deg2rad(deg))[:2,:2]
            self.static |= np.all(np.abs(local)<=np.array([w,h])/2,axis=1)
        for x,y,r in spec["posts"]:
            offset=np.maximum(np.abs(centres-[x,y])-voxel/2,0)
            self.static |= np.sum(offset**2,axis=1)<=r*r
        self.static=self.static.reshape(self.shape)
        self.near=self.static.copy()
        cells=int(np.ceil(.15/voxel))
        padded=np.pad(self.static,cells)
        for i in range(-cells,cells+1):
            for j in range(-cells,cells+1):
                if np.hypot(i,j)*voxel<=.15+1.e-6:
                    self.near |= padded[cells+i:cells+i+self.shape[0],cells+j:cells+j+self.shape[1]]
        self.route=np.zeros(self.shape,bool)
        self.footprints=[]
        # Buffered cell squares touching the physically validated body envelope.
        # These sets also permit a lookahead along the actual upcoming trajectory.
        for pose,_ in path:
            radius=np.hypot(*dims)+voxel
            lo=np.maximum(0,np.floor((pose[:2]-radius)/voxel).astype(int))
            hi=np.minimum(self.shape,np.ceil((pose[:2]+radius)/voxel).astype(int))
            keys=np.indices(hi-lo).reshape(2,-1).T+lo
            local=((keys+.5)*voxel-pose[:2]) @ rot_z(pose[2])[:2,:2]
            use=keys[np.all(np.abs(local)<=np.asarray(dims)+voxel/np.sqrt(2),axis=1)]
            self.route[use[:,0],use[:,1]]=True
            self.footprints.append(use[:,0]*self.shape[1]+use[:,1])
        self.people_radius=np.array([p.radius for p in world.people])

    def classify(self,xy,people):
        keys=np.floor(xy/self.voxel).astype(int)
        inside=np.all((keys>=0)&(keys<self.shape),axis=1)
        keys=np.unique(keys[inside],axis=0)
        xy=(keys+.5)*self.voxel
        i,j=keys.T
        distance=np.linalg.norm(np.maximum(np.abs(xy[:,None]-people)-self.voxel/2,0.),axis=2)-self.people_radius
        hit=self.static[i,j]|np.any(distance<=0,axis=1)
        near=self.near[i,j]|np.any(distance<=.15,axis=1)
        return i*self.shape[1]+j,hit,near,self.route[i,j],int(np.count_nonzero(~inside))


class Score:
    def __init__(self):
        self.sums=Counter()
        self.unique={k:set() for k in ("marked","free","clearance15","route_clearance15")}
        self.false_since={}
        self.max_age=0.
        self.max_route=0
        self.source_exposures=Counter()
        self.source_intersections=Counter()
        self.source_distinct={}
        self.route_memory_state=Counter()
        self.route_last_seen=Counter()

    def add(self,xy,t,people,truth,lookahead,sources=None,memory=None):
        keys,hits,near,route,outside=truth.classify(xy,people)
        false=set(keys[~hits].tolist())
        far=set(keys[~near].tolist())
        pathfar=set(keys[~near & route].tolist())
        self.unique["marked"].update(keys.tolist())
        self.unique["free"].update(false)
        self.unique["clearance15"].update(far)
        self.unique["route_clearance15"].update(pathfar)
        self.sums.update(cells=len(keys),occupied=int(hits.sum()),free=len(false),clearance15=len(far),
                         outside=outside,frames_with_false_clearance15=int(bool(far)),
                         surveyed_route_frames=int(bool(pathfar)),
                         impending_route_frames=int(bool(pathfar & lookahead)))
        self.false_since={k:self.false_since.get(k,t) for k in far}
        if far:
            self.max_age=max(self.max_age,t-min(self.false_since.values()))
        self.max_route=max(self.max_route,len(pathfar))
        if sources is not None:
            for k in far:
                source=sources.get(divmod(k,truth.shape[1]),"drop")
                self.source_exposures[source]+=1
                self.source_distinct.setdefault(source,set()).add(k)
            self.source_intersections.update({sources.get(divmod(k,truth.shape[1]),"drop")
                                              for k in pathfar & lookahead})
            for k in pathfar & lookahead:
                key=divmod(k,truth.shape[1])
                if key in memory.cells:
                    self.route_memory_state["provisional" if key in memory.single_view else "multi_view"]+=1
                    age=t-memory.cells[key].seen
                    self.route_last_seen["<1.5 s" if age<1.5 else "1.5-5 s" if age<5 else ">=5 s"]+=1

    def report(self):
        return dict(cell_exposures=self.sums,distinct_cells={k:len(v) for k,v in self.unique.items()},
                    max_consecutive_free_s=round(self.max_age,2),peak_false_route_cells=self.max_route,
                    original_source_false_cell_exposures=self.source_exposures,
                    original_source_false_distinct={k:len(s) for k,s in self.source_distinct.items()},
                    original_source_future_route_frames=self.source_intersections,
                    future_route_false_cell_views=self.route_memory_state,
                    future_route_false_cell_age=self.route_last_seen)


def load_prior(revision):
    path="ros2_ws/src/rover_autonomy/rover_autonomy/depth_filter.py"
    code=subprocess.check_output(["git","show",f"{revision}:{path}"],encoding="utf8")
    name="rover_autonomy._archived_depth_filter"
    mod=types.ModuleType(name)
    sys.modules[name]=mod
    exec(compile(code,f"{revision}:{path}","exec"),mod.__dict__)
    return mod


def run(seed, imu_bias=0., revision="dfec08d", scan_hz=2, alternate=False):
    spec=yaml.safe_load((SRC/"rover_sim/worlds/lab.yaml").read_text(encoding="utf8"))
    sim=yaml.safe_load((SRC/"rover_sim/config/sim.yaml").read_text(encoding="utf8"))["sim_world"]["ros__parameters"]
    geo=yaml.safe_load((SRC/"rover_sim/config/d200_geometry.yaml").read_text(encoding="utf8"))
    dep=yaml.safe_load((SRC/"rover_autonomy/config/depth.yaml").read_text(encoding="utf8"))["depth_obstacles"]["ros__parameters"]
    world=World(spec)
    dims=geo["footprint_half"]
    path,waits=route(world,dims,alternate)
    cfg=DepthConfig(**{k:v for k,v in dep.items() if k in DepthConfig.__dataclass_fields__})
    cfg.decimation=1
    pipeline=DepthPipeline(cfg)
    prev=load_prior(revision)
    oldparams=yaml.safe_load(subprocess.check_output(["git","show",revision+":ros2_ws/src/rover_autonomy/config/depth.yaml"],encoding="utf8"))["depth_obstacles"]["ros__parameters"]
    oldcfg=prev.DepthConfig(**{k:v for k,v in oldparams.items() if k in prev.DepthConfig.__dataclass_fields__})
    oldcfg.decimation=1
    oldhist=prev.Persistence(oldparams["persist_frames"],oldparams["persist_need"],oldcfg.voxel)
    truth=Truth(spec,world,cfg.voxel,dims,path)
    scores={k:Score() for k in ("current","retained","previous_current")}
    rng=np.random.default_rng(seed)
    w,h=sim["depth_size"]; f=sim["depth_focal_px"]; intr=f,f,(w-1)/2,(h-1)/2
    v,u=np.mgrid[:h,:w]
    rays=np.stack(((u-intr[2])/f,(v-intr[3])/f,np.ones_like(v)),axis=-1).reshape(-1,3)
    norm=np.linalg.norm(rays,axis=1); rays/=norm[:,None]
    opt=optical_to_body(dep["mount_rpy_deg"][1]); origin=np.array(dep["mount_xyz"])
    coeff=sim["depth_subpixel"]/(sim["depth_baseline"]*sim["depth_focal_full_px"])
    noise=StereoNoise(sim["depth_fill_dropout"],coeff,sim["depth_grazing_dropout"],sim["depth_grazing_mirror"],
                      sim["depth_grazing_deg"],sim["depth_mirror_depth"])
    c,s=np.cos(np.deg2rad(imu_bias)),np.sin(np.deg2rad(imu_bias))
    attitude=np.array([[c,0,s],[0,1,0],[-s,0,c]])
    costs=[];patches=Counter()
    sources={}
    laser=yaml.safe_load((SRC/"rover_lidar/config/lidar.yaml").read_text(encoding="utf8"))["lidar"]["ros__parameters"]
    inc=np.deg2rad(laser["angle_resolution_deg"])
    bearings=-math.pi+inc*np.arange(round(2*math.pi/inc))
    scan_dirs=np.column_stack((np.cos(bearings),np.sin(bearings),np.zeros(len(bearings))))
    scan_rng=np.random.default_rng(seed+401)
    scan_count=0
    for k,(pose,people) in enumerate(path):
        for mover,pos in zip(world.people,people): mover.pos=pos
        R=rot_z(pose[2]); base=np.r_[pose[:2],geo["wheel_radius"]]; eye=R@origin+base
        directions=rays@(R@opt).T
        ranges=world.cast3d(eye,directions,sim["depth_range"][1])
        hit=np.flatnonzero(np.isfinite(ranges))
        xyz=eye+ranges[hit,None]*directions[hit]
        surface=np.full(len(ranges),"static",dtype="<U6")
        surface[hit[abs(xyz[:,2])<1.e-5]]="floor"
        on_actor=np.abs(np.linalg.norm(xyz[:,:2,None]-people.T[None,:,:],axis=1)-truth.people_radius)<1.e-4
        surface[hit[on_actor.any(axis=1)]]="actor"
        tile=hit[(abs(xyz[:,2])<1.e-5)&(xyz[:,0]>2.3)&(xyz[:,0]<4.4)&(xyz[:,1]>3.66)&(xyz[:,1]<4.28)]
        # A geographically fixed glazed strip with coherent virtual returns
        # or missing pixels as the rover's view changes.
        if len(tile):
            mode=(k//9)%3
            if mode==1: ranges[tile]+=.10/-directions[tile,2]
            if mode==2: ranges[tile]=np.inf
            patches[("matte","mirror","missing")[mode]]+=len(tile)
        raw=noise.sample(eye[2],directions,ranges,norm,*sim["depth_range"],rng)
        z=np.rint(raw.reshape(h,w)*1000).astype(np.uint16)
        estimated_R=R@attitude
        if scan_hz and k%(10//scan_hz)==0:
            laser_t=np.array(laser["mount_xyz"])
            distance=world.cast3d(base+R@laser_t,scan_dirs@R.T,laser["range_max"])
            valid=np.isfinite(distance)
            distance[valid]+=scan_rng.normal(size=valid.sum())*(sim["lidar_sigma"]+.004*distance[valid])
            distance[scan_rng.random(len(distance))<sim["lidar_dropout"]]=np.inf
            pipeline.memory.clear_scan(k*.1-.001,distance,-math.pi,inc,laser["range_min"],laser["range_max"],
                                       estimated_R,base+estimated_R@laser_t)
            scan_count+=1
        start=time.perf_counter()
        result=pipeline.update(k*.1,z,.001,intr,opt,origin,estimated_R,base)
        retained=pipeline.memory.snapshot()
        costs.append((time.perf_counter()-start)*1000)
        # Label the original native rays of each new key by their ideal
        # first return. Reclassification by today's actor position alone
        # would make an old human trail look like phantom floor at creation.
        cells=pipeline.memory.cells
        sources={key:kind for key,kind in sources.items() if key in cells}
        new=list(cells.keys()-sources.keys())
        if new:
            witnesses=np.stack([cells[key].witnesses for key in new])
            optical=((witnesses-base)@estimated_R-origin)@opt
            uv=np.rint(optical[:,:,:2]/optical[:,:,2:]*f+[intr[2],intr[3]]).astype(int)
            cols=np.clip(uv[:,:,0],0,w-1); rows=np.clip(uv[:,:,1],0,h-1)
            pair=surface[rows*w+cols]
            for key,(low,high) in zip(new,pair):
                sources[key]=str(low) if low==high else "mixed"
        native=np.concatenate((result.obstacles,result.drops))
        old,drops,_,_=prev.process(z,intr,opt,origin,oldcfg,{},depth_scale=.001)
        old=np.concatenate((oldhist.update(old),drops))
        lookahead=set(np.concatenate(truth.footprints[k:k+30]).tolist())
        for label,marks in (("current",native),("previous_current",old)):
            xy=marks @ R[:2,:2].T+base[:2]
            scores[label].add(xy,k*.1,people,truth,lookahead)
        scores["retained"].add(retained,k*.1,people,truth,lookahead,sources,pipeline.memory)
    return dict(seed=seed,reference=revision,imu_bias_deg=imu_bias,scan_hz=scan_hz,scan_count=scan_count,
                alternate=alternate,frames=len(path),person_wait_ticks=waits,
                route_length_m=round(float(np.linalg.norm(np.diff(np.array([p[:2] for p,_ in path]),axis=0),axis=1).sum()),2),
                contacts=0,registered_surface_patch_rays=patches,
                host_ms_median_p95=np.round(np.percentile(costs,[50,95]),2).tolist(),
                scores={k:s.report() for k,s in scores.items()})


if __name__=="__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--seed",type=int,default=21)
    cli.add_argument("--imu-bias-deg",type=float,default=0.)
    cli.add_argument("--reference",default="dfec08d")
    cli.add_argument("--scan-hz",type=int,choices=(0,2,5,10),default=2)
    cli.add_argument("--alternate",action="store_true")
    cli.add_argument("--output",type=Path)
    a=cli.parse_args()
    report=json.dumps(run(a.seed,a.imu_bias_deg,a.reference,a.scan_hz,a.alternate),indent=2)
    if a.output: a.output.write_text(report+"\n",encoding="utf8")
    print(report)
