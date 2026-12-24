#!/usr/bin/env python3
# Generate no-op linker stubs for the task_rust_emc_* bridge symbols.  Used by
# the differential harnesses that link the task Rust object but do not
# exercise emcTaskIssueCommand (A/B/C/D).
import re, sys
lib = open('rust/task/src/lib.rs', encoding='utf-8').read() if __import__('os').path.exists('rust/task/src/lib.rs') else open('/home/lite/桌面/linuxcnc-rs/src/rust/task/src/lib.rs', encoding='utf-8').read()
out = ['// Auto-generated no-op bridge stubs for non-issue task harnesses\n']
seen = set()
for dm in re.finditer(r'^    fn (task_rust_[A-Za-z0-9_]+)\([^;]*?\)\s*(?:->\s*([^;]+?))?;', lib, re.M | re.S):
    name, ret = dm.group(1), (dm.group(2) or '').strip()
    if name in seen:
        continue
    seen.add(name)
    if ret == 'i32':
        out.append('extern "C" int %s(...) { return 0; }\n' % name)
    elif ret == 'f64':
        out.append('extern "C" double %s(...) { return 0.0; }\n' % name)
    else:
        out.append('extern "C" void %s(...) {}\n' % name)
open(sys.argv[1], 'w').write('\n'.join(out))
