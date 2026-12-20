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
    names={'unrotate_preview','draw_lines','calc_extents'}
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
        env['draw_lines'](SimpleNamespace(geometry='XYZ'),a,1)
        self.assertEqual([x[1] for x in calls],[LIMIT,7,1])
        self.assertEqual(calls[1][3],row(LIMIT))
        self.assertTrue(all(x[2]==1 for x in calls))
        with self.assertRaises(IndexError): a[len(a)]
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
