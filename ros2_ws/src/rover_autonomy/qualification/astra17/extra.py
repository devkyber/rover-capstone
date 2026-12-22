from test_s3g_probes import timeline, message, NS, completed, Future, np, json, math, Path, Mock
from rover_autonomy.mission_recovery import load,save
def closure(rows,block,startx=.65,kind='wall',hz=1):
    n,c=timeline("EXPLORE",start=(startx,2.05,0.))
    grid=np.zeros((50,65),np.int8)
    grid[:,35:]=-1
    grid[:20-rows//2,:]=grid[21+rows//2:,:]=grid[:,0]=100
    def tick(t,closed):
        c.feed(t,have_map=False)
        if t*hz==int(t*hz):
            slam=message(stamp=t,origin=(0.,0.),resolution=.1,width=65,height=50)
            slam.data=grid.ravel().tolist()
            n._on_map(slam)
            cost=message(stamp=t,origin=(0.,0.),resolution=.1,width=65,height=50)
            cg=np.where(grid==100,100,0)
            if closed:cg[20-rows//2:21+rows//2,block]=100
            cost.data=cg.ravel().tolist()
            n._on_costmap(cost)
        n._tick()
    tick(10.,False)
    first=n.goal
    if first is None:return 'no_initial'
    tick(10.5,False)
    tick(11.,True)
    c.seconds=11.01
    for old in list(n.pending_actions):
        if old!=n.goal_seq:n._action_terminal(old,5)
    mid=n.state,n.detail
    tick(11.5,True)
    tick(12.,False)
    tick(12.5,False)
    print('WALL',rows,block,startx,hz,'after',n.state,'mid',mid,'legs',c.legs,'detail',n.detail,flush=True)
    return n.state
def restore(x,paused=False):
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
    n.checkpoint_path=str(Path.cwd().parent/(Path.cwd().name+'-restart.json'))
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
if __name__=='__main__':
    for args in [(47,20,1.05),(9,12,.65),(11,12,.65),(13,12,.65),(15,12,.65),(17,12,.65),(11,14,.65),(11,16,.65),(11,20,.65),(13,13,.65),(13,14,.65),(13,15,.65),(11,16,1.05),(13,17,1.05),(15,17,1.05)]:
        print('case',args,closure(*args))
    for x in [1.5,1.2,1.0,.8,.5]:
        for paused in [False,True]:restore(x,paused)
