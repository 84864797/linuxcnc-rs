#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-2.0-only
# Extract the legacy task scheduling functions verbatim from a baseline
# emctaskmain.cc for the offline differential harness.
import sys

def extract(src, header):
    key = header
    starts = []
    pos = 0
    while True:
        i = src.find(key, pos)
        if i < 0:
            break
        starts.append(i)
        pos = i + len(key)
    if not starts:
        raise SystemExit("missing " + key)
    # use an occurrence whose next non-whitespace character is '{'
    i = None
    j = None
    for st in starts:
        k = st + len(key)
        while k < len(src) and src[k] in ' \t\r\n':
            k += 1
        if k < len(src) and src[k] == '{':
            i = st
            j = k
            break
    if i is None:
        raise SystemExit("no definition for " + key)
    depth = 0
    k = j
    n = len(src)
    state = None
    while k < n:
        c = src[k]
        nc = src[k+1] if k+1 < n else ''
        if state == 'line':
            if c == '\n':
                state = None
        elif state == 'block':
            if c == '*' and nc == '/':
                state = None
                k += 1
        elif state in ('str', 'chr'):
            if c == '\\':
                k += 1
            elif (state == 'str' and c == '"') or (state == 'chr' and c == "'"):
                state = None
        else:
            if c == '/' and nc == '/':
                state = 'line'
                k += 1
            elif c == '/' and nc == '*':
                state = 'block'
                k += 1
            elif c == '"':
                state = 'str'
            elif c == "'":
                state = 'chr'
            elif c == '{':
                depth += 1
            elif c == '}':
                depth -= 1
                if depth == 0:
                    return src[i:k+1]
        k += 1
    raise SystemExit("unterminated " + key)

def main():
    src_path, out_path = sys.argv[1], sys.argv[2]
    only_issue = len(sys.argv) > 3 and sys.argv[3] == 'issue'
    src = open(src_path, encoding='utf-8', errors='replace').read()
    names = [
        "static int emcTaskIssueCommand(NMLmsg * cmd)",
    ] if only_issue else [
        "static int emcTaskPlan(void)",
        "static int checkInterpList(NML_INTERP_LIST * il, EMC_STAT * stat)",
        "void readahead_reading(void)",
        "void readahead_waiting(void)",
        "static void mdi_execute_abort(void)",
        "static void mdi_execute_hook(void)",
        "static bool allow_while_idle_type()",
    ]
    parts = []
    for n in names:
        body = extract(src, n)
        parts.append("// --- extracted from baseline: " + n + " ---\n" + body + "\n")
    open(out_path, 'w').write("\n".join(parts))
    print("extracted", len(parts), "functions")

if __name__ == '__main__':
    main()
