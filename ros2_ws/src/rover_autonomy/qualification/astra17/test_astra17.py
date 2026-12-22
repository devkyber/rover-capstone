"""Paired Astra 17 cases. Run with the selected export's modules and the shared fixtures."""
import itertools
import pytest
from passage import passage
from extra import restore, timeline, math, np, NS, completed, Future
@pytest.mark.parametrize('inverted', [False,True])
@pytest.mark.parametrize('delay', [.01,.2,.49])
def test_temporary_wall_without_reobservation_space(inverted,delay):
    assert passage(1.2,1.35,inverted=inverted,delay=delay)=='EXPLORE'

@pytest.mark.parametrize('paused',[False,True])
@pytest.mark.parametrize('pose',[1.5,.8])
def test_rejoin_retrace_after_same_launch_restart(paused,pose):
    assert restore(pose,paused)=='RETURN'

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
