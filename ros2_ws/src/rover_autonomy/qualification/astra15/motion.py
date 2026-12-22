from mission15 import *
from rover_autonomy.mission_recovery import snapshot
for mode in ['GOTO','RETURN']:
    for precise in [True,False]:
        n,c=case(mode,target=(1.,0.,0.))
        if not precise:n.final_controller=None
        for i in range(11):
            c.feed(10.+i*.5,(.068*i,0.,0.));n._tick()
        old=n.goal_seq
        c.feed(18.,(.68,0.,0.),have_map=False)
        n._on_costmap(t.message(stamp=15.,origin=(-2.,-2.),width=80,height=80))
        assert n.goal_seq==old
        n._action_terminal(old,4)
        n.navigation_recovery.begin_leg()
        n._tick()
        print(mode,precise,'stale cancels',n.nav_cancel_client.call_async.call_count,'32cm short',n.state,n.goals_reached,n.goals_failed)
        assert not n.goals_reached and n.state==mode
for accepted in (True,False):
    for newtime in (12.5,50.,150.):
        n,c=case(target=(1.,0.,0.))
        if not accepted:n.nav.send_goal_async=Mock(return_value=t.Future())
        c.feed(10.);n._tick()
        old=n.goal_seq
        n._run_tree('command',{'action':'cancel'})
        n.nav_result_client.call_async.side_effect=lambda req:t.completed(NS(status=0))
        for i in range(1,int((newtime-10)*2)+1):
            c.feed(10+.5*i)
            if c.seconds==newtime:n._run_tree('command',{'action':'goto','x':.5,'y':.2,'yaw':0.})
            n._tick()
        n._action_terminal(old,4)
        assert n.result is None and n.goal==(.5,.2,0.) and n.state=='GOTO' and n.pending_actions=={n.goal_seq}
        print('UNKNOWN',accepted,n.goal_sent_at,'old',old,'new',n.goal_seq)
for mode in ('GOTO','RETURN'):
    n,c=case(mode,target=(1.,0.,0.))
    for i in range(11):
        c.feed(10.+.5*i,(.075*i,0.,0.))
        n._tick()
    assert n.final_phase=='handoff' and c.commands[-1][1].vx>0
    c.seconds=15.02
    n._action_terminal(n.goal_seq,5)
    print(mode,'first',c.commands[0],'terminal gap',round(c.commands[-1][0]-15.02,6))
    assert c.commands[-1][0]==15.02
    for i in range(1,41):
        sec=15+i*dt
        c.feed(sec,(min(.90,.75+i*.006),0.,0.))
        if c.wake:n._run_tree('precision')
        if sec%.5==0:n._tick()
        if n.state=='DONE':break
    assert n.state=='DONE'
    n,c=case(mode)
    for i in range(21):
        c.feed(10+i*.5,(i*.075,0.,0.),width=80 if i<10 else 160)
        n._tick()
    c.seconds=20.01;n._action_terminal(n.goal_seq,4)
    c.feed(20.5,(1.53,0.,0.),width=160);n._tick()
    print(mode,'intermediate gap',round(c.legs[1][0]-20.01,4),c.legs[1])
    assert c.legs[1][2]=='direct'
def retrace(mode):
    n,c=case(mode,target=(0.,0.,0.),start=(.8,0.,0.))
    n.home=(0.,0.,0.)
    for j in range(5):n.breadcrumbs.record(1+j,(j*.2,0.,0.),(j*.2,0.,0.))
    c.feed(10);n._tick()
    c.feed(10.5,(.76,0.,0.));n.inverted_since=5.;n._tick()
    assert n.retrace is not None and len(c.legs)==1
    c.seconds=10.51;n._action_terminal(n.goal_seq,5)
    c.feed(11.,(.75,0.,0.));n._tick()
    assert c.legs[1][2]=='follow'
    return n,c
for mode in ('GOTO','RETURN'):
    n,c=retrace(mode)
    print(mode,'map cancellation -> FollowPath',round(c.legs[1][0]-10.51,4))
    for j in range(1,11):
        c.feed(11.+j*.5,(.75-.07*j,0.,math.radians(5)))
        n._tick()
    c.seconds=16.01;n._action_terminal(n.goal_seq,4)
    print(mode,'retrace first command',c.commands[:1],'terminal gap',round(c.commands[0][0]-16.01,5))
    assert c.commands[0][1].vx==c.commands[0][1].vy==0 and c.commands[0][1].wz<0
    for i in range(1,21):
        c.feed(16.+i*dt,(.05,0.,0.))
        if c.wake:n._run_tree('precision')
        if c.seconds%.5==0:n._tick()
        if n.state=='DONE':break
    print(n.state,n.home)
    assert n.state=='DONE'
n,c=retrace('RETURN')
for j in range(1,102):
    c.feed(11.+j*.5);n._tick()
print('frozen accepted retrace at 50.5s',n.state,n.goal,len(c.legs),n.pending_actions)
for mode in ('GOTO','RETURN','EXPLORE','retrace'):
    if mode=='retrace':n,c=retrace('RETURN')
    elif mode=='EXPLORE':n,c=transient(False,False)
    else:n,c=case(mode,target=(1.,0.,0.));c.feed(10.);n._tick()
    rec=snapshot('a',n.state,None,None,n.mission,n.home,False,0,0,[],1.,c.seconds)
    if mode=='retrace':rec['breadcrumb_return']=True
    other,c2=case()
    other._restore(rec)
    print('mission restart',mode,'home maintained',other.home==n.home,'state',other.state,'detail',other.detail)
for mode in ('GOTO','RETURN','retrace'):
    if mode=='retrace':n,c=retrace('RETURN');x0=.275;target=0.;start=11.
    else:n,c=case(mode,target=(1.,0.,0.));x0=.725;target=1.;start=10.;c.feed(start);n._tick()
    x=x0;vel=[];times=[]
    for i in range(100):
        sec=start+dt*(i+1)
        c.feed(sec,(x,0.,0.))
        if c.wake:n._run_tree('precision')
        if i==3:n._action_terminal(n.goal_seq,5)
        if sec%.5==0:n._tick()
        if n.state=='DONE':break
        v=c.commands[-1][1]
        if abs(x-target)>.15:
            times.append(sec);vel.append([v.vx,v.vy,v.wz])
        x+=v.vx*dt
    vs1=np.array(vel)
    sp=np.linalg.norm(vs1[:,:2],axis=1)
    print('straight',mode,n.state,'speed min/mean',min(sp),np.mean(sp),'stopped',np.mean(sp<.03),'jerk95',np.percentile(np.abs(np.diff(vs1,n=2,axis=0))/dt**2,95,axis=0),'yaw',max(abs(vs1[:,2])),'maxgap',max(np.diff(times)))
