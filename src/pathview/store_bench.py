"""Measure the same geometry in separate Linux processes, without machine I/O."""
import os,sys,time,resource,json,subprocess
from types import SimpleNamespace

def measure(mode,n):
    from store_checks import pv,env
    import gcode
    os.environ['LINUXCNC_PATHVIEW_STORE']='1' if mode=='rust' else '0'
    t=time.perf_counter()
    v=SimpleNamespace(rotation_xy=17.,g5x_offset_x=2.,g5x_offset_y=-3.,
                      preview_zero_rxy=[],is_foam=False)
    v.traverse,v.feed,v.arcfeed=pv.create()
    if mode=='rust' and not isinstance(v.feed,pv.Segments):
        raise RuntimeError('Rust unavailable')
    prev=(0.,)*9
    for i in range(n):
        pt=(i/1024.,(i%1024)/128.,-(i%27)/1000.)+(0.,)*6
        v.feed.append((i+1,prev,pt,12.5,(0.,0.,0.)))
        prev=pt
    if isinstance(v.feed,pv.Segments):
        v.feed.seal()
    t1=time.perf_counter()
    env['gcode']=gcode
    v.unrotate_preview=lambda: env['unrotate_preview'](v)
    env['calc_extents'](v)
    t2=time.perf_counter()
    assert len(list(pv.matches(v.feed,n)))==1
    t3=time.perf_counter()
    stats=dict(mode=mode,segments=n,append_s=t1-t,extents_s=t2-t1,
               lookup_ms=(t3-t2)*1000,peak_RSS_KiB=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,
               bounds=[v.min_extents,v.max_extents,v.min_extents_zero_rxy,v.max_extents_zero_rxy,
                       v.min_extents_notool,v.max_extents_notool,
                       v.min_extents_notool_zero_rxy,v.max_extents_notool_zero_rxy])
    # Measure the callback independently of arc interpolation and file I/O.
    v.arcfeed_append=v.arcfeed.append
    v.lo=(0.,)*9
    v.feedrate=5.
    v.xo,v.yo,v.zo=1.,2.,3.
    points=[(i/128.,float(i%57),-3.)+(0.,)*6 for i in range(1,101)]
    start=time.perf_counter()
    for i in range(0,n,100):
        v.lineno=i+1
        env['straight_arcsegments'](v,points[:min(n-i,100)])
    if isinstance(v.arcfeed,pv.Segments):
        v.arcfeed.seal()
    stats['arc_callback_s']=time.perf_counter()-start
    assert len(v.arcfeed)==n and v.arcfeed[-1][2]==points[(n-1)%100]
    print(json.dumps(stats))

if __name__=='__main__':
    n=int(sys.argv[1]) if len(sys.argv)>1 else 100000
    if not 1<=n<=5000000: raise SystemExit('range 1..5000000')
    if len(sys.argv)>2:
        measure(sys.argv[2],n)
    else:
        rows=[]
        for name in ('stock','rust'):
            out=subprocess.check_output([sys.executable,__file__,str(n),name],text=True)
            rows.append(json.loads(out.strip().splitlines()[-1]))
        if rows[0]['bounds']!=rows[1]['bounds']: raise SystemExit("extent mismatch")
        print(json.dumps(rows,indent=2))
