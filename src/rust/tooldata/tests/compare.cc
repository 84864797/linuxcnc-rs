// SPDX-License-Identifier: GPL-2.0-only
#include <filesystem>
#include <unistd.h>
// Offline differential test for libtooldata. The same binary is linked
// against libtooldata.so.0 and run once with the baseline library and once
// with the Rust-backed library (selected via LD_LIBRARY_PATH). stdout must
// be identical.
#include "tooldata.hh"
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

static std::string workdir;

static std::string file_path(const char *name)
{
    return std::string(workdir) + "/" + name;
}

static void print_table(const char *tag,
                        std::vector<std::array<char, CANON_TOOL_ENTRY_LEN>> &store,
                        char **comments)
{
    for (int idx = 0; idx < CANON_POCKETS_MAX; idx++) {
        CANON_TOOL_TABLE t;
        if (tooldata_get(&t, idx) != IDX_OK) {
            printf("%s get-fail idx=%d\n", tag, idx);
            continue;
        }
        comments[idx] = store[idx].data();
        if (t.toolno != -1) {
            printf("%s entry idx=%d tn=%d pn=%d", tag, idx, t.toolno, t.pocketno);
            for (int i = 0; i < 9; i++)
                printf(" o%d=%.17g", i, ((double *)&t.offset)[i]);
            printf(" d=%.17g fa=%.17g ba=%.17g ori=%d\n",
                   t.diameter, t.frontangle, t.backangle, t.orientation);
            printf("%s comment idx=%d text=[%s]\n", tag, idx, comments[idx]);
        }
    }
}

int main(int argc, char **argv)
{
    if (argc != 2) return 2;
    int random = !strcmp(argv[1], "random");
    const char *tmp = getenv("TMPDIR");
    workdir = std::string(tmp ? tmp : "/tmp") + "/lcnc-tooldata-XXXXXX";
    if (!mkdtemp(workdir.data())) return 3;
    setenv("HOME", workdir.c_str(), 1);

    if (tool_mmap_creator(NULL, random) != 0) {
        printf("tool_mmap_creator failed\n");
        return 4;
    }
    tooldata_init(random != 0);
    tooldata_add_init(random ? 0 : 1);
    tooldata_reset();

    std::vector<std::array<char, CANON_TOOL_ENTRY_LEN>> store(CANON_POCKETS_MAX);
    std::vector<char *> comment_ptrs(CANON_POCKETS_MAX, nullptr);
    for (int i = 0; i < CANON_POCKETS_MAX; i++) {
        store[i][0] = 0;
        comment_ptrs[i] = store[i].data();
    }
    char **comments = comment_ptrs.data();

    const char *lines[] = {
        "T1 P1 D0.125 X1 Y2 Z3 A4 B5 C6 U7 V8 W9 I10 J11 Q12 ; first tool\n",
        "T2 P2 D0.25 ; second\n",
        "t3 p3 d0.5 x-1.5 y-2.5 z-3.5\n",
        "T4 P4 D1e-3 X1.5e2 Y-2.25E+1\n",
        "T5 P5 ; only tool and pocket\n",
        "T6\n",
        "T7 P7 Dbad\n",
        "T8 P1001\n",
        "T9 P-1\n",
        "T10 P10 Qbad\n",
        "T11 P11 unknown\n",
        "\n",
        " ; leading semicolon with space\n",
        "T12 P12 D0.125 ; trailing spaces   \n",
        "T13 P13 D0.25 X1 Y-2\n",
        "T14 P14 X1. .5 Y+.5\n",
        "T15 P15 D-0.0\n",
        "T16 P16 ;\n",
    };
    for (const char *line : lines) {
        int r = tooldata_read_entry(line, comments);
        printf("read r=%d line=[%s]\n", r, line);
        print_table("after-read", store, comments);
    }

    printf("=== format ===\n");
    for (int idx = 0; idx < CANON_POCKETS_MAX; idx++) {
        CANON_TOOL_TABLE t;
        if (tooldata_get(&t, idx) != IDX_OK) continue;
        if (t.toolno == -1) continue;
        for (int ignore = 0; ignore <= 1; ignore++) {
            char out[CANON_TOOL_ENTRY_LEN];
            memset(out, 0, sizeof out);
            tooldata_format_toolline(idx, ignore != 0, t, comments, out);
            printf("fmt idx=%d ignore=%d line=[%s]\n", idx, ignore, out);
            memset(out, 0, sizeof out);
            tooldata_format_toolline(idx, ignore != 0, t, NULL, out);
            printf("fmt-nocomment idx=%d ignore=%d line=[%s]\n", idx, ignore, out);
        }
    }

    printf("=== save ===\n");
    std::string path = file_path("saved.tbl");
    printf("save r=%d\n", tooldata_save(path.c_str(), comments));
    {
        FILE *f = fopen(path.c_str(), "r");
        if (f) {
            char buf[512];
            while (fgets(buf, sizeof buf, f)) printf("file [%s]", buf);
            fclose(f);
        }
    }

    printf("=== reload ===\n");
    tooldata_reset();
    for (int i = 0; i < CANON_POCKETS_MAX; i++) store[i][0] = 'X';
    printf("load r=%d\n", tooldata_load(path.c_str(), comments));
    print_table("after-load", store, comments);

    printf("=== find_index ===\n");
    int tools[] = {-1, 0, 1, 2, 5, 13, 14, 15, 16, 99, 1000, 1001};
    for (int t : tools)
        printf("find tool=%d idx=%d\n", t, tooldata_find_index_for_tool(t));

    printf("=== malformed file ===\n");
    if (chdir(workdir.c_str()) != 0) return 3;
    std::string bad = "bad.tbl";
    {
        FILE *f = fopen(bad.c_str(), "w");
        if (f) {
            fputs("T20 P20 D0.5 ; ok line\n", f);
            fputs("; pure comment\n", f);
            fputs("garbage line\n", f);
            fputs("T21 P21 unknown-token\n", f);
            fputs("T22 P22 D0.75\n", f);
            fclose(f);
        }
    }
    tooldata_reset();
    printf("load-bad r=%d\n", tooldata_load(bad.c_str(), comments));
    print_table("after-bad", store, comments);

    printf("=== nonrandom counter ===\n");
    tooldata_reset();
    tooldata_add_init(1000);
    printf("read r=%d\n", tooldata_read_entry("T30 P30\n", comments));
    printf("read r=%d\n", tooldata_read_entry("T31 P31\n", comments));
    print_table("after-counter", store, comments);

    tool_mmap_close();
    if (chdir("/") != 0) return 3;
    std::filesystem::remove_all(workdir);
    return 0;
}
