from extra import *
def passage(width=1.1, block=1.3, start=.65, walking=True, inverted=False,delay=.01,slimit=13):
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
            if t==11:cg[low:high,round(block*20)]=100
            cost.data=cg.ravel().tolist()
            n._on_costmap(cost)
        n._tick()
    tick(10.)
    first=n.goal
    if first is None:return 'no_initial'
    tick(10.5)
    tick(11.)
    c.seconds=11.+delay
    for old in list(n.pending_actions):
        if old!=n.goal_seq:n._action_terminal(old,5)
    mid=n.state,n.detail
    for t in (11.5,12.,12.5,13.):
        if t<=slimit:tick(t)
    print('PASSAGE',width,block,start,walking,inverted,delay,'after',n.state,'mid',mid,'legs',c.legs,'detail',n.detail,flush=True)
    return n.state
if __name__=='__main__':
    for w in [.9,1.,1.1,1.2,1.3,1.4,1.6,2.]:
        for b in (1.35,1.55,1.95):
            print('case',w,b,passage(w,b))
    for inv in (True,False):
        for delay in (.01,.2,.49):
            print('face',inv,delay,passage(1.2,1.35,inverted=inv,delay=delay))
