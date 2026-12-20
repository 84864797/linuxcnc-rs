import sys,os,re,subprocess
from pathlib import Path
from email.parser import Parser

NAME="linuxcnc-pathview"
ROOT="/opt/"+NAME
ENTRIES={"/usr/bin/"+NAME,"/usr/share/applications/"+NAME+".desktop"}

def audit(stage):
    paths=set()
    for f in stage.rglob("*"):
        if not f.is_symlink() and f.is_dir(): continue
        name="/"+f.relative_to(stage).as_posix()
        if name not in ENTRIES and not name.startswith(ROOT+"/"):
            raise ValueError("unexpected package path "+name)
        if f.is_symlink():
            target=os.path.normpath(os.path.join(os.path.dirname(name),os.readlink(f)))
            if not target.startswith(ROOT+"/"): raise ValueError("external link "+name+" -> "+target)
        elif f.stat().st_mode & 0o6000:
            raise ValueError("unexpected privileged file "+name)
        paths.add(name)
    if not ENTRIES.issubset(paths): raise ValueError("missing entry point")
    return paths

def deps(control,shlibs):
    entry=next(x for x in control.split("\n\n") if x.startswith("Package: linuxcnc-uspace\n"))
    depends=" ".join(Parser().parsestr(entry)["Depends"].split())
    values=[v.strip() for v in depends.split(",") if v.strip() and not v.strip().startswith("$")]
    values.extend(["python3","python3-pil","python3-pil.imagetk","python3-gi","python3-gi-cairo","gir1.2-gtk-3.0","python3-numpy","procps",shlibs])
    result=", ".join(dict.fromkeys(v for v in values if v))
    if any(k in result for k in ("linuxcnc-uspace","$","@")): raise ValueError(result)
    return result

def shared(stage):
    lib=stage/ROOT[1:]/"lib"
    elf=[]
    for f in (stage/ROOT[1:]).rglob("*"):
        if not f.is_file() or f.is_symlink(): continue
        with f.open("rb") as fp:
            if fp.read(4)!=b"\x7fELF": continue
        elf.append(str(f))
    if not elf: raise ValueError("no binaries")
    local=stage.parent/"shlibs.local"
    rows=set()
    for f in lib.glob("*.so*"):
        if not f.is_file(): continue
        text=subprocess.check_output(["readelf","-d",str(f)],text=True)
        for name,version in re.findall(r"SONAME.*?\[([^/\]]+)\.so\.([\d.]+)\]",text):
            rows.add(f"{name} {version} {NAME}")
    local.write_text("\n".join(sorted(rows))+"\n")
    output=subprocess.check_output(["dpkg-shlibdeps","-O","-x"+NAME,"-L"+str(local),"-l"+str(lib),*elf],text=True)
    return next(x.split("=",1)[1] for x in output.splitlines() if x.startswith("shlibs:Depends="))

if __name__=="__main__":
    stage=Path(sys.argv[1])
    paths=audit(stage)
    relations=deps(Path("debian/control").read_text(),shared(stage))
    (stage/"DEBIAN/control").write_text(f"""Package: {NAME}
Version: 2.9.10+pathview2
Architecture: {sys.argv[2]}
Maintainer: PathView Development <pathview@localhost>
Section: misc
Priority: optional
Depends: {relations}
Description: LinuxCNC PathView experimental parallel build
 Private LinuxCNC 2.9.10 tree with a Rust GL cache for simulation testing.
""")
    print(len(paths),"private package files checked")
