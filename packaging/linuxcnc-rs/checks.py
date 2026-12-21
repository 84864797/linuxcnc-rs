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

import uuid,shutil
from metadata import audit,deps,ENTRIES,NAME,ROOT

class PackageTests(unittest.TestCase):
    def test_package_identity(self):
        folder=Path(__file__).resolve().parent
        self.assertEqual(NAME,"linuxcnc-rs")
        self.assertEqual(ROOT,"/opt/linuxcnc-rs")
        desktop=(folder/(NAME+".desktop")).read_text(encoding="utf8").splitlines()
        self.assertIn("Name=LinuxCNC-RS",desktop)
        self.assertIn("Exec=/usr/bin/"+NAME,desktop)
        for script in ("launcher","package.sh"):
            self.assertIn("p="+ROOT,(folder/script).read_text(encoding="utf8").splitlines())
        docker=(folder.parents[1]/"Dockerfile").read_text(encoding="utf8")
        self.assertIn("bash packaging/"+NAME+"/package.sh",docker)
        self.assertIn("/tmp/"+NAME+"_*.deb",docker)
    def test_namespace(self):
        tree=Path.cwd()/('pvtest-'+uuid.uuid4().hex)
        tree.mkdir()
        self.addCleanup(shutil.rmtree,tree)
        for f in list(ENTRIES)+["/opt/linuxcnc-rs/bin/linuxcnc"]:
            path=tree/f[1:]
            path.parent.mkdir(parents=True,exist_ok=True)
            path.touch()
        self.assertEqual(len(audit(tree)),3)
        (tree/"usr/bin/linuxcnc").touch()
        with self.assertRaises(ValueError): audit(tree)
    def test_relations(self):
        fields="Package: linuxcnc-uspace\nDepends:\n    $"+"{shlibs:Depends},\n    python3-opengl,\n    udev\nConflicts: linuxcnc"
        x=deps(fields,"libc6")
        self.assertIn("python3-opengl",x)
        self.assertNotIn("linuxcnc",x)
        with self.assertRaises(ValueError): deps(fields,"linuxcnc-uspace")

if __name__=="__main__": unittest.main()
