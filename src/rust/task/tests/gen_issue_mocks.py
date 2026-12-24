#!/usr/bin/env python3
# Generate recording mocks for every task_rust_* C bridge symbol used by the
# task crate tests (both P2-04 E command-issue and F interpreter adapters).
import re, sys
lib = open(sys.argv[1], encoding='utf-8').read()
decls = []
seen = set()
for m in re.finditer(r'^    fn (task_rust_[A-Za-z0-9_]+)\(([^;]*?)\)\s*(?:->\s*([^;]+?))?;', lib, re.M | re.S):
    name = m.group(1)
    if name in seen:
        continue
    seen.add(name)
    raw = ' '.join(m.group(2).split())
    args = []
    if raw:
        depth = 0
        cur = ''
        for ch in raw:
            if ch in '<([':
                depth += 1
            if ch in '>)]':
                depth -= 1
            if ch == ',' and depth == 0:
                args.append(cur.strip()); cur = ''
            else:
                cur += ch
        if cur.strip():
            args.append(cur.strip())
    decls.append((name, args, (m.group(3) or '').strip()))

override = {
    'task_rust_emc_plan_execute': 'ISSUE_PLAN_EXECUTE_RC',
    'task_rust_emc_plan_level': 'ISSUE_PLAN_LEVEL',
    'task_rust_emc_plan_open': 'ISSUE_PLAN_OPEN_RC',
    'task_rust_emc_plan_close': 'ISSUE_PLAN_CLOSE_RC',
    'task_rust_emc_plan_init': 'ISSUE_PLAN_INIT_RC',
    'task_rust_emc_plan_synch': 'ISSUE_PLAN_SYNCH_RC',
    'task_rust_emc_all_homed': 'ISSUE_ALL_HOMED',
    'task_rust_emc_optional_stop': 'ISSUE_OPTIONAL_STOP',
    'task_rust_interp_open': 'ISSUE_INTERP_OPEN_RC',
    'task_rust_interp_read': 'ISSUE_INTERP_READ_RC',
    'task_rust_interp_execute': 'ISSUE_INTERP_EXECUTE_RC',
    'task_rust_interp_execute_line': 'ISSUE_INTERP_EXECUTE_LINE_RC',
    'task_rust_interp_synch': 'ISSUE_INTERP_SYNCH_RC',
    'task_rust_interp_close': 'ISSUE_INTERP_CLOSE_RC',
    'task_rust_interp_reset': 'ISSUE_INTERP_RESET_RC',
    'task_rust_interp_line': 'ISSUE_INTERP_LINE',
    'task_rust_interp_call_level': 'ISSUE_INTERP_CALL_LEVEL',
    'task_rust_interp_on_abort': 'ISSUE_INTERP_ON_ABORT_RC',
}

out = ['// Auto-generated recording bridge mocks for cargo tests of the task crate.\n']
for name, args, ret in decls:
    lines = ['let mut nums: Vec<f64> = Vec::new();', 'let mut strs: Vec<*const c_char> = Vec::new();']
    argnames = []
    for a in args:
        if ':' not in a:
            continue
        an, at = [x.strip() for x in a.split(':', 1)]
        argnames.append((an, at))
    if name == 'task_rust_interp_command':
        # write a fixed command string into dst and log only the call
        lines = ['if !dst.is_null() {', '    let s = b"mock-cmd\\0";', '    std::ptr::copy_nonoverlapping(s.as_ptr(), dst as *mut u8, s.len());', '}',
                 'issue_log("task_rust_interp_command", &[], &[]);']
    else:
        for an, at in argnames:
            if at == 'f64':
                lines.append(f'nums.push({an});')
            elif at == 'i32':
                lines.append(f'nums.push({an} as f64);')
            elif at in ('*const c_char', '*const std::ffi::c_char'):
                lines.append(f'strs.push({an} as *const c_char);')
            elif at in ('*const f64',):
                if an.endswith('9'):
                    lines.append(f'if !{an}.is_null() {{ for i in 0..9 {{ nums.push(*{an}.add(i)); }} }} else {{ nums.push(f64::NAN); }}')
                elif an.endswith('3'):
                    lines.append(f'if !{an}.is_null() {{ for i in 0..3 {{ nums.push(*{an}.add(i)); }} }} else {{ nums.push(f64::NAN); }}')
                else:
                    lines.append(f'if !{an}.is_null() {{ for i in 0..9 {{ nums.push(*{an}.add(i)); }} }}')
        lines.append(f'issue_log("{name}", &nums, &strs);')
    if name == 'task_rust_emc_now':
        lines.append('issue_now()')
    elif name in override:
        lines.append(f'{override[name]}.load(Ordering::SeqCst)')
    elif ret == 'i32':
        lines.append('0')
    elif ret == 'f64':
        lines.append('0.0')
    for vector in ("nums", "strs"):
        if not any(vector + ".push(" in line for line in lines):
            lines = [line.replace("let mut " + vector, "let " + vector) for line in lines]
    psig = ', '.join(args).replace("cmd: *mut c_void", "_cmd: *mut c_void")
    rsig = f'pub unsafe extern "C" fn {name}({psig})' + (f' -> {ret}' if ret else '')
    out.append('#[no_mangle]\n' + rsig + ' {\n    ' + '\n    '.join(lines) + '\n}\n')
s = '\n'.join(out)
s = s.replace('*mut c_void', '*mut std::ffi::c_void')
open(sys.argv[2], 'w', encoding='utf-8').write(s)
