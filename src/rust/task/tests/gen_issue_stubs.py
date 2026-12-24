#!/usr/bin/env python3
# Generate C++ stubs for the legacy emc* functions referenced by
# emcTaskIssueCommand, with argument logging for the differential harness.
import re, sys, os
sys.path.insert(0, __file__.rsplit('/',1)[0])
from extract_baseline_task import extract

src_path, out_path = sys.argv[1], sys.argv[2]
src = open(src_path, encoding='utf-8', errors='replace').read()
body = extract(src, "static int emcTaskIssueCommand(NMLmsg * cmd)")
names = set(re.findall(r'\b(emc[A-Za-z0-9_]+)\b', body))
names.update(['all_homed', 'GET_OPTIONAL_PROGRAM_STOP', 'etime', 'emcSystemCmd'])
# headers
repo = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..', '..', '..'))
hdr = []
for h in ['src/emc/nml_intf/emc.hh', 'src/emc/task/task.hh', 'src/emc/nml_intf/canon.hh',
          'src/emc/nml_intf/emcglb.h', 'src/emc/task/task_rust.h',
          'src/libnml/os_intf/timer.hh']:
    try:
        hdr.append(open(os.path.join(repo, h), encoding='utf-8', errors='replace').read())
    except OSError:
        pass
text = '\n'.join(hdr)
text = re.sub(r'//[^\n]*', '', text)
text = re.sub(r'/\*.*?\*/', '', text, flags=re.S)
decls = {}
for m in re.finditer(r'(?:extern\s+)?(int|double|void|bool|unsigned char)\s+(emc[A-Za-z0-9_]+)\s*\(([^;]*?)\)\s*(?:__attribute__\s*\(\([^;]*?\)\))?\s*;', text, re.S):
    ret, name, params = m.group(1), m.group(2), m.group(3)
    if name in ('emcOperatorError', 'emcOperatorText', 'emcOperatorDisplay') or name in ('all_homed', 'GET_OPTIONAL_PROGRAM_STOP', 'etime'):
        continue
    if name not in names:
        continue
    key = (name, ' '.join(params.split()))
    if key in decls:
        continue
    decls[key] = (ret, params)

def split_params(params):
    params = ' '.join(params.split())
    if not params or params == 'void':
        return []
    out, cur, depth = [], '', 0
    for ch in params:
        if ch in '(<[': depth += 1
        if ch in ')>]': depth -= 1
        if ch == ',' and depth == 0:
            out.append(cur); cur = ''
        else:
            cur += ch
    if cur.strip(): out.append(cur)
    res = []
    for p in out:
        p = p.split('=')[0].strip()
        if p == '...':
            res.append(('...', '...'))
            continue
        # find name: last identifier token that is not a type keyword
        toks = re.findall(r'[A-Za-z_][A-Za-z0-9_]*|\*|&', p)
        name = 'a%d' % len(res)
        # crude: if last token is identifier and there are >=2 tokens, use it
        ids = [t for t in toks if re.match(r'^[A-Za-z_]', t)]
        if len(ids) >= 2 and ids[-1] not in ('const','int','double','char','bool','unsigned','long','short','float','void'):
            name = ids[-1]
        ptype = p
        if name != 'a%d' % len(res):
            # remove the name from ptype
            ptype = re.sub(r'\b' + re.escape(name) + r'\s*$', '', p).strip()
        res.append((ptype, name))
    return res

def log_call(ptype, name):
    t = ' ' + ptype + ' '
    if 'EmcPose' in ptype:
        return 'log_pose(%s);' % name
    if 'PM_CARTESIAN' in ptype:
        return 'log_cart(%s);' % name
    if 'StateTag' in ptype or 'EMC_' in ptype:
        return '/* skipped complex arg */'
    if '*' in ptype and ('char' in ptype):
        return 'log_s(%s);' % name
    if 'bool' in ptype:
        return 'log_b(%s);' % name
    if 'double' in ptype or 'float' in ptype:
        return 'log_d((double)%s);' % name
    if 'char' in ptype:
        return 'log_i((int)%s);' % name
    if 'int' in ptype or 'long' in ptype or 'short' in ptype or 'unsigned' in ptype:
        return 'log_i((int)%s);' % name
    return '/* skipped %s */' % ptype.replace('*/', '')

ret_override = {
    'emcTaskPlanOpen': 'g_plan_open_rc',
    'emcTaskPlanClose': 'g_plan_close_rc',
    'emcTaskPlanExecute': 'g_plan_execute_rc',
    'emcTaskPlanInit': 'g_plan_init_rc',
    'emcTaskPlanSynch': 'g_plan_synch_rc',
    'all_homed': 'g_all_homed',
    'GET_OPTIONAL_PROGRAM_STOP': 'g_optional_stop != 0',
    'etime': 'g_now',
}
out = []
out.append('// Auto-generated stubs for diag_task_issue.cc\n')
src_nc = re.sub(r'/\*.*?\*/', '', src, flags=re.S)
src_nc = re.sub(r'//[^\n]*', '', src_nc)
used = set(re.findall(r'\b[A-Za-z_][A-Za-z0-9_]*\b', body))
globals = sorted(set((t, n) for t, n in re.findall(r'static\s+(EMC_[A-Z0-9_]+)\s*\*\s*([A-Za-z0-9_]+)\s*;', src_nc) if n in used))
out.append('// baseline file-scope message pointer globals\n')
for t,n in globals:
    out.append('static %s *%s = 0;\n' % (t,n))
out.append('''static void log_begin(const char *n) { g_log += n; g_log += "("; g_arg_count = 0; }
static void log_sep() { if (g_arg_count++ > 0) g_log += ","; }
static void log_end() { g_log += ")"; }
static void log_i(int v) { log_sep(); char b[32]; snprintf(b, sizeof b, "%d", v); g_log += b; }
static void log_d(double v) { log_sep(); char b[64]; snprintf(b, sizeof b, "%.9g", v); g_log += b; }
static void log_b(bool v) { log_sep(); g_log += v ? "1" : "0"; }
static void log_s(const char *v) { log_sep(); g_log += '"'; g_log += v ? v : "<null>"; g_log += '"'; }
static void log_cart(const PM_CARTESIAN &p) { log_sep(); char b[128]; snprintf(b, sizeof b, "%.9g,%.9g,%.9g", p.x, p.y, p.z); g_log += b; }
static void log_pose(const EmcPose &p) { log_sep(); char b[256]; snprintf(b, sizeof b, "%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g", p.tran.x, p.tran.y, p.tran.z, p.a, p.b, p.c, p.u, p.v, p.w); g_log += b; }
''')
# manual variadic/system/plugin stubs
out.append('''int all_homed(void) { log_begin("all_homed"); log_end(); return g_all_homed; }
bool GET_OPTIONAL_PROGRAM_STOP(void) { log_begin("GET_OPTIONAL_PROGRAM_STOP"); log_end(); return g_optional_stop != 0; }
double etime(void) { log_begin("etime"); log_end(); return g_now; }
int emcOperatorError(int id, const char *fmt, ...) { log_begin("emcOperatorError"); log_i(id); char b[512]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof b, fmt, ap); va_end(ap); log_s(b); log_end(); return 0; }
int emcOperatorText(int id, const char *fmt, ...) { log_begin("emcOperatorText"); log_i(id); char b[512]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof b, fmt, ap); va_end(ap); log_s(b); log_end(); return 0; }
int emcOperatorDisplay(int id, const char *fmt, ...) { log_begin("emcOperatorDisplay"); log_i(id); char b[512]; va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof b, fmt, ap); va_end(ap); log_s(b); log_end(); return 0; }
int emcSystemCmd(char *s) { log_begin("emcSystemCmd"); log_s(s); log_end(); return 0; }
''')
# functions not in scanned headers, generated manually if referenced
manual = {
    'emcTaskQueueCommand': ('int', [('NMLmsg *', 'cmd')], 'int emcTaskQueueCommand(NMLmsg *cmd)'),
    'ETIME_PLACEHOLDER': None,
}
# emit decls
declared_names = set()
for (name, sig), (ret, params) in sorted(decls.items()):
    args = split_params(params)
    if any(t == '...' for t, _ in args):
        continue
    declared_names.add(name)
    psig = ', '.join((t + ' ' + n).strip() if n else t for t, n in args)
    lines = ['log_begin("%s");' % name]
    for t, n in args:
        lines.append(log_call(t, n))
    lines.append('log_end();')
    if name in ret_override:
        lines.append('return %s;' % ret_override[name])
    elif ret == 'void':
        pass
    elif ret == 'double':
        lines.append('return 0.0;')
    elif ret == 'bool':
        lines.append('return false;')
    else:
        lines.append('return 0;')
    out.append('%s %s(%s) {\n    %s\n}\n' % (ret, name, psig, '\n    '.join(lines)))
# manual stubs for names referenced but not declared/generated
for nm in ['emcTaskQueueCommand']:
    if nm in names and nm not in declared_names:
        out.append('int %s(NMLmsg *cmd) { log_begin("%s"); log_i(cmd ? (int)cmd->type : -1); log_end(); return 0; }\n' % (nm, nm))
        declared_names.add(nm)
missing = sorted(n for n in names if n not in declared_names and not n.startswith('emcCommand'))
# ignore types/macros accidentally captured
missing = [n for n in missing if not n.startswith('emcStatus') and n not in ('emc_debug','emcTaskCommand','emcOperatorError','emcOperatorText','emcOperatorDisplay','emcSystemCmd')]
if missing:
    sys.stderr.write('WARNING unresolved referenced names: %s\n' % ' '.join(missing))
open(out_path, 'w').write('\n'.join(out))
print('generated', len(decls), 'stubs; missing:', ' '.join(missing))
