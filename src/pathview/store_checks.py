"""Exercise actual GLCanon methods without a display; optionally use the built .so."""
import ast,ctypes as C,math,os,sys,unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
root=Path(__file__).resolve().parents[2]
folder=root/'lib/python/rs274'
sys.path.insert(0,str(folder))
import pv_store as pv
from pv_store import FULL,XYZ,LIMIT

class Reference:
    """Independent Python test implementation of the block ABI."""
    def __init__(self):
        self.data={}
    def pv_block_new(self,raw,n):
        rows=list(FULL.iter_unpack(bytes(raw)[:FULL.size*n]))
        small=all(all(x==0 and math.copysign(1,x)==1 for x in r[4:10]+r[13:19]) for r in rows)
        fmt=XYZ if small else FULL
        packed=b''.join(fmt.pack(*(r[:4]+r[10:13]+r[19:] if small else r)) for r in rows)
        buf=C.create_string_buffer(packed)
        ptr=C.addressof(buf)
        self.data[ptr]=(buf,fmt.size,[r[0] for r in rows])
        return ptr
    def pv_block_free(self,p):
        del self.data[p]
    def pv_block_data(self,p): return p
    def pv_block_stride(self,p): return self.data[p][1]
    def pv_block_find(self,p,line,out,cap):
        ids=[i for i,v in enumerate(self.data[p][2]) if v==line]
        for j,i in enumerate(ids): out[j]=i
        return len(ids)

def methods():
    s=ast.parse((folder/'glcanon.py').read_text(encoding='utf8'))
    cls=next(n for n in s.body if isinstance(n,ast.ClassDef) and n.name=='GLCanon')
    names={'unrotate_preview','draw_lines','calc_extents','straight_arcsegments'}
    mod=ast.Module(body=[f for f in cls.body if isinstance(f,ast.FunctionDef) and f.name in names],type_ignores=[])
    def draw(geo,rows,select):
        assert isinstance(rows,list)
        calls.append((geo,len(rows),select,rows[0],rows[-1]))
    env=dict(math=math,pv_store=pv,linuxcnc=SimpleNamespace(draw_lines=draw))
    exec(compile(mod,'glcanon.py','exec'),env)
    return env

calls=[]
env=methods()
native='--native' in sys.argv
if native:
    sys.argv.remove('--native')
    lib=pv.backend()
    if not lib: raise RuntimeError("Rust backend required")
else: lib=Reference()

def row(i):
    p=(i+0.1234567890123,2.0,-4.0)+(0.,)*6
    return (i%13-1,p,(p[0]+0.25,)+p[1:],2.125,(0.5,1.,2.))

class Check(unittest.TestCase):
    @unittest.skipUnless(native and os.getenv("PV_TEST_GCODE"), "requires built LinuxCNC gcode")
    def test_interpreter_batches(self):
        import gcode, tempfile, struct
        class Recorder:
            def __init__(self, param):
                self.parameter_file=str(param)
                self.moves=[]
                self.line=-1
                self.rate=0.
            def next_line(self,state): self.line=state.sequence_number
            def get_axis_mask(self): return 7
            def get_external_length_units(self): return 1.
            def get_external_angular_units(self): return 1.
            def get_block_delete(self): return False
            def get_tool(self,i): return (-1,)+(0.,)*12+(0,)
            def set_feed_rate(self,rate): self.rate=rate
            def straight_feed(self,*pt): self.moves.append((0,self.line,self.rate,pt))
            def straight_traverse(self,*pt): self.moves.append((1,self.line,self.rate,pt))
            def _pv_linear(self,rapid,data):
                for n,*pt in struct.iter_unpack('=q9d',data):
                    self.moves.append((rapid,n,self.rate,tuple(pt)))
            def __getattr__(self,name): return lambda *a: None
        with tempfile.TemporaryDirectory() as td:
            f=Path(td)/"moves.ngc"
            f.write_text("G21 G90 G0 X0 Y0 Z0\nG1 F120 X1\n"+
                         ''.join("G1 X%d\n"%n for n in range(2,1030))+
                         "G0 Y3\nG1 F60 X0\nM2\n")
            stock=Recorder(Path(td)/"stock.var")
            batched=Recorder(Path(td)/"batch.var")
            for parser,rec in [(gcode.parse,stock),(gcode.parse_pathview,batched)]:
                result,seq=parser(str(f),rec,"G21","G90")
                self.assertLessEqual(result,gcode.MIN_ERROR,seq)
            self.assertGreater(len(stock.moves),1024)
            self.assertEqual(stock.moves,batched.moves)

    @unittest.skipUnless(native, "requires Rust block import")
    def test_worker_blocks(self):
        import io, runpy, struct
        with patch.dict(sys.modules,rs274=SimpleNamespace(pv_store=pv)):
            worker=runpy.run_path(str(folder/'pv_async.py'))
        def fresh():
            return SimpleNamespace(traverse=pv.Segments(lib,True),feed=pv.Segments(lib),
                                   arcfeed=pv.Segments(lib))
        v=fresh()
        for i in range(LIMIT+1):
            v.feed.append(row(i))
        p=tuple(map(float,range(9)))
        v.traverse.append((-2,p,p[::-1],(0.,0.,0.)))
        stream=io.BytesIO()
        worker['dump'](v,stream)
        raw=stream.getvalue()
        w=fresh()
        worker['restore'](w,io.BytesIO(raw))
        self.assertEqual(list(w.traverse),list(v.traverse))
        self.assertEqual(list(w.feed),list(v.feed))
        self.assertEqual(list(w.feed.matching(2)),list(v.feed.matching(2)))
        for bad in (raw[:17],raw+b'x',struct.pack('=II',LIMIT+1,88)):
            with self.assertRaises(ValueError):
                worker['restore'](fresh(),io.BytesIO(bad))

    @unittest.skipUnless(native, "requires Rust linear callback")
    def test_linear_batch(self):
        import struct
        tree=ast.parse((folder/'interpret.py').read_text(encoding='utf8'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='Translated')
        ns={'math':math}
        exec(compile(ast.Module(body=[cls],type_ignores=[]),'interpret.py','exec'),ns)
        c=ns['Translated']()
        c.traverse,c.feed,c.arcfeed=pv.Segments(lib,True),pv.Segments(lib),pv.Segments(lib)
        c.suppress,c.first_move,c.lo=0,True,(0.,)*9
        c.feedrate,c.dwell_time=2.5,0.3
        c.xo,c.yo,c.zo=0.1,-2.,3.
        c.set_g92_offset(*range(9))
        c.set_g5x_offset(1,*range(9,18))
        c.set_xy_rotation(-33.)
        moves=[(i%200-1, (i/7.,-i/3.,4.,5.,6.,7.,8.,9.,10.)) for i in range(LIMIT+8)]
        def send(rapid,rows):
            pv.linear(c,rapid,b''.join(struct.pack('=q9d',n,*p) for n,p in rows))
        send(True,moves[:2])
        self.assertEqual(len(c.traverse),0)
        prev=c.rotate_and_translate(*moves[1][1])
        self.assertEqual(c.lo,prev)
        expected=[]
        for n,p in moves:
            q=c.rotate_and_translate(*p)
            expected.append((n,prev,q,c.feedrate,(c.xo,c.yo,c.zo)))
            prev=q
        for k in range(0,len(moves),761):
            send(False,moves[k:k+761])
        self.assertEqual(list(c.feed),expected)
        c.set_xy_rotation(0.)
        send(True,moves[:1])
        self.assertEqual(c.traverse[0][1:3],(prev,c.rotate_and_translate(*moves[0][1])))
        c.suppress=1
        send(False,moves[:2])
        self.assertEqual(len(c.feed),len(expected))
        c.arcfeed.append(row(2))
        stock=SimpleNamespace(feed=expected,traverse=list(c.traverse),arcfeed=list(c.arcfeed),dwell_time=.3)
        for x,y in zip(pv.metrics(c,3.),pv.program_metrics(stock,3.)):
            self.assertTrue(math.isclose(x,y,rel_tol=1e-12))

    def test_chunks(self):
        a=pv.Segments(lib)
        for i in range(LIMIT+7): a.append(row(i))
        self.assertEqual(a[0],row(0))
        self.assertEqual(a[-1],row(LIMIT+6))
        self.assertEqual(a[LIMIT-1:LIMIT+1],[row(LIMIT-1),row(LIMIT)])
        a.seal()
        self.assertEqual([b.fmt.size for b in a.blocks],[88,88])
        a.append(row(1))
        a.seal()
        self.assertEqual(a[-1],row(1))
        self.assertEqual(list(pv.matches(a,0)),[r for r in a if r[0]==0])
        self.assertEqual(list(a.matching(-500)),[])
        calls.clear()
        a.native_draw = None  # no GL context in headless tests
        env['draw_lines'](SimpleNamespace(geometry='XYZ'),a,1)
        self.assertEqual([x[1] for x in calls],[LIMIT,7,1])
        self.assertEqual(calls[1][3],row(LIMIT))
        self.assertTrue(all(x[2]==1 for x in calls))
        with self.assertRaises(IndexError): a[len(a)]
    def test_direct_draw_order(self):
        a=pv.Segments(lib)
        a.append(row(1))
        a.seal()
        n,p,q,f,o=row(2)
        a.append((n,p,q[:-1]+(1.,),f,o))
        a.seal()
        a.append(row(3))
        a.seal()
        calls.clear()
        def direct(ptr,sel):
            calls.append((ptr,sel))
            return 1
        a.native_draw=direct
        env['draw_lines'](SimpleNamespace(geometry='XYZ'),a,1)
        self.assertEqual(calls[0],(a.blocks[0].ptr,1))
        self.assertEqual(calls[1][3][0],n)
        self.assertEqual(calls[2],(a.blocks[2].ptr,1))
        self.assertEqual(list(a.batches('UV')),list(a.batches()))

    def test_continuous_and_disconnected(self):
        for background in ('0','1'):
            with patch.dict(os.environ,LINUXCNC_PATHVIEW_ASYNC=background):
                a=pv.Segments(lib)
            prev=(0.,)*9
            expected=[]
            for i in range(LIMIT+4):
                if i in (4,LIMIT+2):
                    prev=(-5.,)*9
                end=(float(i),)+(0.,)*8
                r=(i,prev,end,1.,(0.,1.,2.))
                expected.append(r)
                a.append(r)
                prev=end
                if i in (1,LIMIT-1,LIMIT+1):
                    self.assertEqual(a[-1],r)
            self.assertEqual(list(a),expected)
            a.seal()
            self.assertEqual(list(a),expected)

    def test_arc_callback(self):
        a=pv.Segments(lib)
        a.append(row(5))
        start=row(6)[1]
        v=SimpleNamespace(arcfeed=a,arcfeed_append=a.append,lo=start,lineno=17,
                          feedrate=2.5,xo=0.25,yo=-1.,zo=3.)
        ends=[row(i)[2] for i in range(2*LIMIT+3)]
        ends[-1]=ends[-1][:-1]+(0.5,)
        env['straight_arcsegments'](v,ends)
        self.assertEqual(v.lo,ends[-1])
        self.assertEqual(a[LIMIT][1],ends[LIMIT-2])
        self.assertEqual(a[-1][2],ends[-1])
        a.seal()
        expected=[(17,p,q,2.5,(0.25,-1.,3.)) for p,q in zip([start]+ends,ends)]
        self.assertEqual(list(a),[row(5)]+expected)
        env['straight_arcsegments'](v,[])
        self.assertEqual(v.lo,ends[-1])

    @unittest.skipUnless(native,"requires native bounds")
    def test_native_bounds(self):
        def reference(*groups):
            pts=[]
            for group in groups:
                if group:
                    pts.extend((r[1],r[-1]) for r in group)
                    pts.append((group[-1][2],group[-1][-1]))
            return tuple([fn(p[i]+(off[i] if tool else 0.) for p,off in pts)
                          for i in range(3)] for tool in (False,True) for fn in (min,max))
        for angle in (0.,17.,-90.,180.):
            f,a,t=pv.Segments(lib),pv.Segments(lib),pv.Segments(lib,True)
            f.append(row(800))
            f.seal()
            f.append(row(1))
            _,p,q,rate,off=row(2)
            a.append((1,p,q[:-1]+(1.,),rate,off))
            t.append((3,q,p,(-100.,0.,1.)))
            v=SimpleNamespace(feed=f,arcfeed=a,traverse=t,rotation_xy=angle,
                              g5x_offset_x=0.123,g5x_offset_y=-11.,is_foam=False)
            v.unrotate_preview=lambda: env['unrotate_preview'](v)
            env['calc_extents'](v)
            for suffix,groups in [('',(a,f,t)),('_zero_rxy',(v.preview_zero_rxy,))]:
                actual=tuple(getattr(v,k+suffix) for k in
                    ('min_extents','max_extents','min_extents_notool','max_extents_notool'))
                self.assertEqual(actual,reference(*groups))
                if os.getenv('PV_TEST_GCODE'):
                    import gcode
                    self.assertEqual(actual,tuple(gcode.calc_extents(*groups)))
    def test_nine_axes(self):
        a=pv.Segments(lib,True)
        p=tuple(float(i) for i in range(9))
        r=(-1,p,p[::-1],(0.,1.,2.))
        a.append(r)
        a.seal()
        self.assertEqual(a.blocks[0].fmt.size,184)
        self.assertEqual(list(a),[r])
        self.assertEqual(list(a.matching(-1)),[r])
        with self.assertRaises(ValueError): a.append((1,p[:3],p,p[:3]))
    def test_rotation(self):
        for angle in (0,27,-90,180):
            f=[row(1),row(2)]
            a=[row(3)]
            t=[row(0)[:3]+row(0)[-1:]]
            v=SimpleNamespace(feed=f,arcfeed=a,traverse=t,rotation_xy=angle,
                    g5x_offset_x=3.14,g5x_offset_y=-1.75,preview_zero_rxy=[])
            env['unrotate_preview'](v)
            expected=v.preview_zero_rxy
            for name in ('feed','arcfeed','traverse'):
                data=pv.Segments(lib,name=='traverse')
                for r in getattr(v,name): data.append(r)
                data.seal()
                setattr(v,name,data)
            env['unrotate_preview'](v)
            self.assertEqual(list(v.preview_zero_rxy),expected)
            self.assertEqual(v.preview_zero_rxy[-1],expected[-1])
            if native and os.getenv("PV_TEST_GCODE"):
                import gcode
                self.assertEqual(gcode.calc_extents(v.preview_zero_rxy),gcode.calc_extents(expected))
                self.assertEqual(gcode.calc_extents(v.arcfeed,v.feed,v.traverse),gcode.calc_extents(a,f,t))
    def test_empty(self):
        v=SimpleNamespace(feed=pv.Segments(lib),arcfeed=pv.Segments(lib),traverse=pv.Segments(lib,True))
        env['calc_extents'](v)
        self.assertEqual(v.min_extents,[0,0,0])
        self.assertEqual(v.max_extents_zero_rxy,[0,0,0])
    def test_stock(self):
        with patch.dict(os.environ,LINUXCNC_PATHVIEW_STORE="0"):
            self.assertEqual(pv.create(),([],[],[]))
            self.assertEqual(list(pv.matches([row(1),row(2)],0)),[row(1)])
    def test_signed_zero(self):
        a=pv.Segments(lib)
        r=row(1)
        a.append((r[0],r[1][:-1]+(-0.0,),*r[2:]))
        a.seal()
        self.assertEqual(math.copysign(1,a[0][1][-1]),-1)

if __name__=='__main__': unittest.main()
