"""Astra 17 regression timelines, using production policy and mission XML."""
import itertools
import pytest


from test_s3g_probes import timeline, message, math, np, NS, completed, Future
from rover_autonomy.mission_recovery import load, save

def passage(width=1.1, block=1.3, start=.65, walking=True, inverted=False,delay=.01,slimit=13,
            persistent=False, abort=False):
    n,c=timeline("EXPLORE",start=(start,2.,0.))
    if inverted:
        n.inverted_since=5.
    res=float(np.float32(.05))
    g=np.zeros((80,130),np.int8)
    g[:,70:]=-1
    low,high=40-round(width*10),40+round(width*10)
    g[:low,:]=g[high:,:]=g[:,0]=100
    def tick(t):
        x=start+(min(1.,t-10.)*.1 if walking else 0.)
        c.feed(t,(x,2.,0.),have_map=False)
        if inverted:n.inverted_health=(t,{'state':'ok','landing_stamp_ns':5.})
        if t==10 or t==13:
            slam=message(stamp=t,origin=(0.,0.),resolution=res,width=130,height=80)
            slam.data=g.ravel().tolist()
            n._on_map(slam)
        if t==int(t):
            cost=message(stamp=t,origin=(0.,0.),resolution=res,width=130,height=80)
            cg=g.copy()
            if t==11 or (persistent and t>=12):cg[low:high,round(block*20)]=100
            cost.data=cg.ravel().tolist()
            n._on_costmap(cost)
        n._tick()
    tick(10.)
    first=n.goal
    if first is None:return 'no_initial'
    tick(10.5)
    seq=n.goal_seq
    tick(11.)
    assert n.goal_seq==seq and n.goal==first and seq in n.pending_actions
    c.seconds=11.+delay
    for old in list(n.pending_actions):
        if old!=n.goal_seq:n._action_terminal(old,5)
    if abort:
        n._action_terminal(seq,6)
        assert c.legs[-1][0]==c.seconds  # terminal callback replans without idle
        seq=n.goal_seq
    mid=n.state,n.detail
    for t in (11.5,12.,12.5,13.,13.5,14.,14.5):
        if t<=slimit:
            tick(t)
            if t==11.5:
                assert n.goal==first and n.goal_seq==seq and n.state=='EXPLORE'
            if persistent and t<14.:
                assert n.state=='EXPLORE'  # less than three seconds is transient
            if persistent and t>=12:
                c.seconds=t+delay
                for old in list(n.pending_actions):
                    if old!=n.goal_seq:n._action_terminal(old,5)
    assert not c.commands  # no policy-generated zero during the handover
    assert not n.blacklist and not n.frontier_visits
    print('PASSAGE',width,block,start,walking,inverted,delay,'after',n.state,'mid',mid,'legs',c.legs,'detail',n.detail,flush=True)
    return n.state
def restore(x,checkpoint_path,paused=False):
    n,c=timeline('RETURN',target=(0.,0.,0.),start=(1.6,0.,0.))
    n.home=(0.,0.,0.)
    for k in range(17):n.breadcrumbs.record(1000000000+k*500000000,(k*.1,0.,0.),(k*.1,0.,0.))
    c.feed(10.);n._tick()
    c.feed(10.5,(1.55,0.,0.));n.inverted_since=5.;n._tick()
    c.seconds=10.51;n._action_terminal(n.goal_seq,5)
    c.feed(11.,(1.5,0.,0.));n._tick()
    assert c.legs[-1][1]=='follow',c.legs
    for k in range(1,round((1.5-x)/.05)+1):
        c.feed(11.+.5*k,(1.5-.05*k,0.,0.));n._tick()
    assert n.state=='RETURN' and n.goal is not None
    if paused:n._run_tree('command',{'action':'pause'})
    n.launch_id='A17'
    n.checkpoint_path=str(checkpoint_path)
    n.saved,n.saved_at=None,0.
    n.blacklist=[]
    if not paused:n.paused_from=None
    n._checkpoint.__func__.__globals__['save_checkpoint']=save
    n._checkpoint()
    record=load(n.checkpoint_path,'A17')
    other,oc=timeline('RETURN',target=(0.,0.,0.),start=c.odom)
    other.inverted_since=5.
    oc.feed(c.seconds,c.odom)
    other._restore(record)
    other.follow_result_client.call_async.side_effect=lambda _:completed(NS(status=0))
    for i in range(12):
        oc.feed(c.seconds+.5*i,c.odom)
        if paused and i==7:other._run_tree('command',{'action':'resume'})
        other._tick()
    print('RESTART',x,paused,'cursor',n.retrace['cursor'],'tip',n.breadcrumbs.points[-1].odom,'after',other.state,'home',other.home,'legs',oc.legs,'detail',other.detail,flush=True)
    return other.state
@pytest.mark.parametrize('inverted', [False,True])
@pytest.mark.parametrize('delay', [.01,.2,.49])
def test_temporary_wall_without_reobservation_space(inverted,delay):
    assert passage(1.2,1.35,inverted=inverted,delay=delay)=='EXPLORE'

@pytest.mark.parametrize('inverted', [False,True])
def test_persistent_wall_requires_fresh_costmaps_through_the_blockage_grace(inverted):
    assert passage(1.2,1.35,inverted=inverted,persistent=True,slimit=14.5)=='RETURN'

@pytest.mark.parametrize('inverted', [False,True])
@pytest.mark.parametrize('delay', [.01,.2,.49])
def test_nav_abort_before_the_fresh_costmap_replans_without_idle(inverted,delay):
    assert passage(1.2,1.35,inverted=inverted,delay=delay,abort=True)=='EXPLORE'

@pytest.mark.parametrize('paused',[False,True])
@pytest.mark.parametrize('pose',[1.5,.8])
def test_rejoin_retrace_after_same_launch_restart(paused,pose,tmp_path):
    assert restore(pose,tmp_path/'restart.json',paused)=='RETURN'

@pytest.mark.parametrize('mode',['RETURN','GOTO'])
@pytest.mark.parametrize('offset',[(.275,0.,0.),(0.,.275,0.),(.204,.19,.18),(.19,-.21,-.18)])
def test_approach(mode,offset):
    dt=.05
    goal=(1.,0.,0.)
    n,c=timeline(mode,target=goal)
    c.feed(10.);n._tick()
    pose=(1-offset[0],-offset[1],-offset[2])
    c.feed(10.5,pose)
    n._tick()
    seq=n.goal_seq
    outside=[]
    for k in range(161):
        t=10.5+dt*k
        c.feed(t,pose)
        if c.wake:n._run_tree('precision')
        if k==4:n._action_terminal(seq,5)
        if k>0 and k%10==0:n._tick()
        if n.state=='DONE':break
        v=c.commands[-1][1] if c.commands else NS(vx=0.,vy=0.,wz=0.)
        if math.dist(pose[:2],goal[:2])>.15:outside.append((v.vx,v.vy,v.wz))
        x,y,h=pose
        pose=(x+dt*(v.vx*math.cos(h)-v.vy*math.sin(h)), y+dt*(v.vx*math.sin(h)+v.vy*math.cos(h)), h+dt*v.wz)
    v=np.array(outside)
    sp=np.linalg.norm(v[:,:2],axis=1)
    stop=sp<.03
    segments=sum(1 for val,g in itertools.groupby(stop) if val and len(list(g))*dt>=1)
    jerk=np.percentile(np.abs(np.diff(v,n=2,axis=0))/dt**2,95,axis=0)
    signs=np.sign(v[abs(v[:,2])>1e-6,2])
    turns=np.count_nonzero(np.diff(signs))
    print('APPROACH',mode,offset,n.state,'time',round(t-10.5,3),'stopped',round(np.mean(stop),4),'cycles',segments,'jerk',jerk,'yaw changes',turns,'peak',max(sp),'handover',round(c.commands[0][0]-10.5,3))
    assert n.state=='DONE' and not segments and not turns

@pytest.mark.parametrize("accept",[True,False])
def test_unresolved_then_unknown(accept):
    n,c=timeline(target=(1.,0.,0.))
    if not accept:n.nav.send_goal_async=lambda *a,**kw:Future()
    c.feed(10.);n._tick()
    old=n.goal_seq
    n._run_tree('command',{'action':'cancel'})
    n.nav_result_client.call_async.side_effect=lambda _:completed(NS(status=0))
    for i in range(1,21):
        c.feed(10+i*.5)
        if i==5:n._run_tree('command',{'action':'goto','x':.5,'y':.2,'yaw':0.})
        n._tick()
    pending=old in n.pending_actions
    n._action_terminal(old,4)
    print('DEAD ID',accept,'still pending',pending,n.state,n.goal)
    assert n.goal==(.5,.2,0.) and not n.goals_reached and not pending
