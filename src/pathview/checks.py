import sys,unittest
from types import SimpleNamespace
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'lib/python/rs274'))
from pv_cache import Cache

class Lib:
    def __init__(self): self.ops=[]
    def pv_copy(self,p,w,h,op):
        self.ops.append(op)
        return 1

class Tests(unittest.TestCase):
    def test_motion(self):
        draws=[]
        lib=Lib()
        cache=Cache(SimpleNamespace(glCallList=draws.append),lib)
        cache.signature=lambda v,i:(800,600,i,v)
        for _ in range(60): cache.draw(0,(9,10))
        self.assertEqual(draws,[9,10])
        self.assertEqual(cache.hits,59)
        cache.draw(1,(9,10))
        cache.draw(1,(10,))
        cache.key=None
        cache.draw(1,(10,))
        self.assertEqual(draws,[9,10,9,10,10,10])
    def test_failure(self):
        lib=Lib()
        draws=[]
        c=Cache(SimpleNamespace(glCallList=draws.append),lib)
        c.signature=lambda v,i:(800,600)
        c.draw(0,(3,))
        lib.pv_copy=lambda *a:0
        c.draw(0,(3,))
        c.draw(0,(3,))
        self.assertEqual(draws,[3,3,3])
        self.assertTrue(c.skip)

if __name__=="__main__": unittest.main()
