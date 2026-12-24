// SPDX-License-Identifier: GPL-2.0-only
#include <unistd.h>
// Offline differential test for liblinuxcncini: same binary, run once with
// the baseline library and once with the Rust-backed library.
#include "inifile.hh"
#include <cstdio>
#include <cstring>
#include <string>

static const char *path;

struct Probe : public IniFile {
    Probe() : IniFile(0) {}
    int intMap(int *out, const char *tag, const char *sec, int num, int *lineno)
    {
        static StrIntPair map[] = {{"one", 1}, {"TWO", 2}, {"three", 3}, {NULL, 0}};
        return (int)Find(out, map, tag, sec, num, lineno);
    }
    int dblMap(double *out, const char *tag, const char *sec, int num, int *lineno)
    {
        static StrDoublePair map[] = {{"mm", 1.0}, {"inch", 25.4}, {NULL, 0}};
        return (int)Find(out, map, tag, sec, num, lineno);
    }
};

static void write_file()
{
    FILE *f = fopen(path, "w");
    if (!f) return;
    fputs("# comment line\n", f);
    fputs("noSectionKey = top\n", f);
    fputs("[MAIN]\n", f);
    fputs("A = 1\n", f);
    fputs("B = two\n", f);
    fputs("C = 0x10\n", f);
    fputs("D = 3.5\n", f);
    fputs("E = mm\n", f);
    fputs("F = true\n", f);
    fputs("K = first\n", f);
    fputs("K = second\n", f);
    fputs("K = third\n", f);
    fputs("KEY = spaced value   \n", f);
    fputs("  \t \n", f);
    fputs("; another comment\n", f);
    fputs("[SECOND]\n", f);
    fputs("X = 2\n", f);
    fputs("K = fourth\n", f);
    fputs("[CONT]\n", f);
    fputs("LONG = alpha \\\n", f);
    fputs(" beta \\\n", f);
    fputs(" gamma\n", f);
    fputs("[EMPTY]\n", f);
    fputs("NOVALUE =\n", f);
    fputs("[BAD]\n", f);
    fputs("NUM = 12abc\n", f);
    fputs("EQ=4\n", f);
    fclose(f);
}

int main()
{
    const char *tmp = getenv("TMPDIR");
    std::string name = std::string(tmp ? tmp : "/tmp") + "/lcnc-ini-XXXXXX";
    int fd = mkstemp(name.data());
    if (fd < 0) return 2;
    close(fd);
    path = name.c_str();
    write_file();
    std::string openFile(path);

    Probe p;
    printf("open=%d\n", (int)p.Open(openFile.c_str()));

    struct Case { const char *tag; const char *sec; int num; };
    Case cases[] = {
        {"A", "MAIN", 1}, {"B", "MAIN", 1}, {"C", "MAIN", 1}, {"D", "MAIN", 1},
        {"K", "MAIN", 1}, {"K", "MAIN", 2}, {"K", "MAIN", 3}, {"K", "MAIN", 4},
        {"KEY", "MAIN", 1}, {"X", "SECOND", 1}, {"K", "SECOND", 1},
        {"LONG", "CONT", 1}, {"NUM", "BAD", 1}, {"EQ", "BAD", 1},
        {"A", "NOSEC", 1}, {"MISSING", "MAIN", 1}, {"NOVALUE", "EMPTY", 1},
        {"noSectionKey", NULL, 1}, {"A", NULL, 1}, {"X", NULL, 1},
        {"LONG", NULL, 1}, {"K", NULL, 4}, {"A", "MAIN", 0}, {"A", "MAIN", -1},
    };
    for (const auto &c : cases) {
        int ln = -1;
        const char *v = p.Find(c.tag, c.sec, c.num, &ln);
        printf("find tag=%s sec=%s num=%d -> [%s] ln=%d\n",
               c.tag, c.sec ? c.sec : "(null)", c.num, v ? v : "(null)", ln);
    }

    // numeric / enum / bool conversions
    int iv; double dv; std::string sv; int ln = -1;
    {
        int e = (int)p.Find(&iv, "A", "MAIN");
        printf("int A err=%d v=%d\n", e, iv);
        e = (int)p.Find(&iv, "C", "MAIN");
        printf("int C err=%d v=%d\n", e, iv);
        e = (int)p.Find(&iv, "NUM", "BAD");
        printf("int NUM err=%d v=%d\n", e, iv);
        e = (int)p.Find(&iv, "B", "MAIN");
        printf("int B err=%d v=%d\n", e, iv);
        e = (int)p.Find(&dv, "D", "MAIN");
        printf("double D err=%d v=%g\n", e, dv);
        e = (int)p.Find(&sv, "B", "MAIN");
        printf("str B err=%d v=[%s]\n", e, sv.c_str());
        char sbuf[64];
        memset(sbuf, 0, sizeof sbuf);
        const char *fs = p.FindString(sbuf, sizeof sbuf, "KEY", "MAIN");
        printf("findString KEY=[%s] ptr=%d\n", fs ? sbuf : "(null)", fs != NULL);
    }
    {
        int mapv = -1;
        printf("intMap B err=%d v=%d\n", p.intMap(&mapv, "B", "MAIN", 1, &ln), mapv);
        printf("intMap B ln=%d\n", ln);
        printf("intMap A err=%d\n", p.intMap(&mapv, "A", "MAIN", 1, &ln));
        printf("intMap MISSING err=%d\n", p.intMap(&mapv, "MISSING", "MAIN", 1, &ln));
        double dmapv = -1;
        printf("dblMap E err=%d v=%g\n", p.dblMap(&dmapv, "E", "MAIN", 1, &ln), dmapv);
        printf("dblMap D err=%d\n", p.dblMap(&dmapv, "D", "MAIN", 1, &ln));
    }
    {
        double lim = 0.0;
        printf("limits D err=%d\n", (int)p.Find(&lim, 0.0, 10.0, "D", "MAIN"));
        printf("limits D v=%g\n", lim);
        printf("limits OUT err=%d\n", (int)p.Find(&lim, 0.0, 1.0, "D", "MAIN"));
    }
    p.Close();

    // exceptions
    {
        IniFile g(IniFile::ERR_TAG_NOT_FOUND | IniFile::ERR_CONVERSION);
        printf("gopen=%d\n", (int)g.Open(openFile.c_str()));
        try {
            g.Find("MISSING", "MAIN");
            printf("no exception (unexpected)\n");
        } catch (IniFile::Exception &e) {
            printf("exc tag err=%d tag=%s sec=%s num=%d line=%u\n",
                   (int)e.errCode, e.tag ? e.tag : "(null)",
                   e.section ? e.section : "(null)", e.num, e.lineNo);
        }
        try {
            g.Find("A", "NOSEC");
            printf("no exception (unexpected)\n");
        } catch (IniFile::Exception &e) {
            printf("exc sec err=%d tag=%s sec=%s num=%d line=%u\n",
                   (int)e.errCode, e.tag ? e.tag : "(null)",
                   e.section ? e.section : "(null)", e.num, e.lineNo);
        }
        int tmp = 0;
        try {
            g.Find(&tmp, "B", "MAIN");
            printf("no exception (unexpected)\n");
        } catch (IniFile::Exception &e) {
            printf("exc conv err=%d line=%u\n", (int)e.errCode, e.lineNo);
        }
        g.Close();
    }
    unlink(path);
    return 0;
}
