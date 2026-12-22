import sys,math,numpy as np, yaml,ast,time
from pathlib import Path
from types import SimpleNamespace as NS
from xml.etree import ElementTree as ET
from unittest.mock import Mock
from rover_autonomy.mission_recovery import NavigationRecovery, AutoResume
from rover_autonomy.flip_recovery import FlipGoalWait
from rover_autonomy.breadcrumbs import Breadcrumbs,InvertedReturn
from rover_autonomy.frontier_costmap import FrontierCostmap
from rover_autonomy.frontier_progress import FrontierProgress
from rover_autonomy.exploration_localization import ExplorationLocalization
from rover_drive.controller import configured_steering_limits
from rover_core.swerve import Wheel
root=Path('ros2_ws/src/rover_autonomy')
sys.path.insert(0,str(root/'test'))
import test_s3_regressions as t
nav2=yaml.safe_load((root/'config/nav2.yaml').read_text(encoding='utf-8'))
drv=yaml.safe_load((root.parent/'rover_drive/config/rover.yaml').read_text(encoding='utf-8'))['drive']['ros__parameters']
vs=nav2['velocity_smoother']['ros__parameters']
dt=min(.05,1/nav2['controller_server']['ros__parameters']['controller_frequency'])
class Tree:
    def __init__(self,xml,lib,conditions,actions,leaf):
        self.root=ET.parse(xml).find('BehaviorTree')[0]
        self.leaf=leaf
    def tick(self):
        def walk(x):
            if x.tag=='Sequence':return all(walk(y) for y in x)
            if x.tag=='Fallback':return any(walk(y) for y in x)
            if x.tag=='Inverter':return not walk(x[0])
            if x.tag=='ForceSuccess':walk(x[0]);return True
            if x.tag=='IfThenElse':return walk(x[1 if walk(x[0]) else 2])
            if x.tag=='AlwaysSuccess':return True
            return self.leaf(x.tag,x.get('name',x.tag))
        return walk(self.root)
def case(state='GOTO',target=(5.5,0.,0.),start=(0.,0.,0.),original=False):
    n,c=t.probe.__wrapped__()
    sc=type(n)._tick.__globals__
    pc=type(n)._run_tree.__globals__
    filename=root/'rover_autonomy/mission_policy.py'
    raw=filename.read_text(encoding='utf8')
    setup=raw[:raw.index('class MissionPolicy')].replace('import time\n','').replace('from action_msgs.msg import GoalStatus','').replace('from .','from rover_autonomy.')
    exec(setup,pc)
    pc['MissionTree']=Tree
    if original:
        for name,scope in [('mission_policy.py',pc),('mission_node.py',sc)]:
            body=ast.parse(Path('../base',filename.parent,name).read_text(encoding='utf8')).body
            cls=next(x for x in body if isinstance(x,ast.ClassDef))
            for fn in cls.body:
                if isinstance(fn,ast.FunctionDef):
                    exec(compile(ast.Module([fn],type_ignores=[]),'base','exec'),scope)
                    setattr(type(n),fn.name,scope[fn.name])
    sc.update(np=np,NavigationRecovery=NavigationRecovery,FrontierProgress=FrontierProgress,FollowPath=NS(Goal=lambda:NS(path=NS(header=NS(),poses=[])),Impl=sc['FollowPath'].Impl))
    del n._fresh_final_pose
    n.stall_s=40.
    n.retreat_tree="retreat_known_space.xml"
    n.frontier_clearance=.30
    swept=nav2['collision_monitor']['ros__parameters']['FootprintApproach']['points']
    n.frontier_footprint_radius=math.hypot(max(swept[::2]),max(swept[1::2]))
    n.frontier_view_radius=math.hypot(*drv['footprint_half'])
    n.flip_wait=FlipGoalWait()
    n.final_controller=t.PoseController(t.ApproachConfig(),vs['min_velocity'],vs['max_velocity'],vs['deadband_velocity'],[Wheel(*v) for v in configured_steering_limits(drv)],drv['steer_hold_speed'],True)
    n.final_timer=NS(reset=lambda:setattr(c,'wake',c.seconds+dt),cancel=lambda:setattr(c,'wake',None))
    n.navigation_obstacles=FrontierCostmap()
    n.navigation_recovery=NavigationRecovery()
    n._map_correction=lambda:(n.pose_stamp_ns,(0.,0.,0.))
    n.breadcrumbs=Breadcrumbs()
    n.odom_frame='odom'
    n.pose=start
    n._lookup_pose=lambda **kw:n.pose
    n._breadcrumb_poses=lambda clock,p,healthy:(n.pose_stamp_ns,n.pose,p if healthy else None)
    n.localization=ExplorationLocalization()
    n.localization.status=lambda _:("ok","ok")
    n.inverted_since=n.inverted_health=n.rejected_native_landing=None
    n.inverted_deadline=0.
    n.inverted_return=InvertedReturn()
    n.wheel_motion=True
    n.auto_resume=AutoResume()
    n.battery_until=0.
    n.battery_critical=n.battery_rtb=False
    n._publish_mission_status=Mock()
    n._publish_status=Mock()
    n.mission_tree=n._create_mission_tree(root/'behavior_trees/mission.xml',None)
    n.goal=None
    n.state='IDLE'
    n.mission=None
    n.home=target if state=='RETURN' else start
    n.map=None
    n.frontier_selection='cluster_tour'
    n.frontier_tree='frontier.xml'
    n.frontier_min_length=.45
    n.frontier_component=n.frontier_route_component=n.frontier_live_component=n.frontier_live_interior=None
    n.frontier_tour=n.reach_map=n.reach_component=n.routes_map=n.routes=None
    n.explore_alt_viewpoints=False
    n.explore_policy='budget_and_gain'
    n.low_soc=.2;n.low_cell_v=3.55;n.range_per_soc=100.;n.range_per_volt=180.
    n.blacklist_s=90.;n.blacklist_max=2;n.detour_factor=1.1;n.gain_m2=.25;n.gain_window_s=30.;n.low_remaining_m2=.5
    n.explore_progress_s=25.;n.explore_progress_m=.3;n.explore_reach=.5;n.replan_s=8.;n.last_replan=0.
    c.legs=[];c.commands=[];c.wake=None
    def sent(msg,**kw):
        c.legs.append((c.seconds,n.goal_seq,'follow' if hasattr(msg,'path') else 'intermediate' if n.nav_intermediate else 'view' if msg.behavior_tree=='retreat_known_space.xml' else 'direct',n.goal))
        return t.completed(NS(accepted=True,get_result_async=t.Future,cancel_goal_async=lambda:t.completed(NS(goals_canceling=[1]))))
    n.nav.send_goal_async=sent
    n.follow.send_goal_async=sent
    n._publish_final_twist=lambda v: c.commands.append((c.seconds,v))
    def feed(seconds,pose=None,width=80,have_map=True):
        c.seconds=seconds
        if pose is not None:n.pose=pose
        n.pose_stamp_ns=round(seconds*1e9)
        n.navigation_recovery.scan(n.pose_stamp_ns)
        if not have_map:return
        msg=t.message(stamp=math.floor(seconds),origin=(-2.,-2.),width=width,height=80,resolution=float(np.float32(.05)))
        n._on_costmap(msg)
        n._on_map(msg)
    c.feed=feed
    n._run_tree("command",{"action":{"RETURN":"home","GOTO":"goto","EXPLORE":"explore"}[state],"x":target[0],"y":target[1],"yaw":target[2]})
    return n,c
def exhaust(mode,down=False):
    n,c=case(mode)
    if mode=='RETURN':
        for k in range(111):
            p=(5.5-.05*k,0.,0.)
            n.breadcrumbs.record(int((1.+.5*k)*1e9),p,p)
    n.follow.server_is_ready=lambda:not down
    c.feed(100.);n._tick()
    while n.goal and not n.retrace and len(c.legs)<=30:
        old=n.pose
        target=n.goal
        k=max(1,math.ceil(math.dist(old[:2],target[:2])/.07), math.ceil(abs(math.remainder(target[2]-old[2],math.tau))/.15))
        for i in range(1,k+1):
            c.feed(c.seconds+.5,tuple(a+(b-a)*i/k for a,b in zip(old,target)))
            if i==k:n._action_terminal(n.goal_seq,t.STATUS.STATUS_SUCCEEDED)
            n._tick()
    print(mode,'last',c.seconds,'views',sum(v[2]=='view' for v in c.legs),'last leg',c.legs[-1],'state',n.state,n.detail,'pending',n.pending_actions,flush=True)
    assert n.goals_reached==0
    if n.retrace:
        trail=n.breadcrumbs.reverse_path(n.retrace['cursor'])
        print('trail',len(trail),trail[-1],max(math.dist(a[:2],b[:2]) for a,b in zip(trail,trail[1:])))
    return n,c
def transient(original,blocked=True):
    n,c=case('EXPLORE',start=(1.05,2.05,0.),original=original)
    grid=np.zeros((50,65),np.int8);grid[:,35:]=-1;grid[[0,-1],:35]=grid[:,:1]=100
    def tick(ti,closed):
        c.feed(ti,have_map=False)
        packet=t.message(stamp=ti,width=65,height=50,resolution=.1,origin=(0.,0.))
        packet.data=grid.ravel().tolist()
        if ti.is_integer():n._on_map(packet)
        cost=t.message(stamp=ti,width=65,height=50,resolution=.1,origin=(0.,0.))
        if closed:cost.data[20::65]=[100]*50
        if ti.is_integer():n._on_costmap(cost)
        n._tick()
    tick(10.,False)
    first=n.goal
    tick(10.5,False)
    tick(11.,blocked)
    mid=n.state
    for seq in list(n.pending_actions):
        if seq!=n.goal_seq:n._action_terminal(seq,5)
    tick(11.5,blocked)
    tick(12.,False)
    tick(12.5,False)
    print('base' if original else 's3','blocked',blocked,'initial',first,'mid',mid,'after vacancy',n.state,n.goal,n.detail,c.legs)
    return n,c
if __name__=='__main__':
    for mode in ('GOTO','RETURN'):exhaust(mode)
    transient(False,False)
    transient(True)
    transient(False)
