"""The shares and the judge of a full test run (README.md; full-run.sh calls it).

  full-run.py plan [--shares SUITE=N].. [--only SUITE].. [--threads N] OUT   write OUT/jobs.tsv and the .runsettings
  full-run.py check [--only SUITE].. OUT       exit 0 only if every test the build holds ran once and none failed
  full-run.py compare [--only SUITE].. A B     the tests and outcomes of two runs' trx files; exit 1 if they differ
  full-run.py times OUT                        write test-times.tsv, which balances the shares, from a run's trx files
"""
import argparse
import collections
import glob
import os
import re
import sys
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape

HERE = os.path.dirname(os.path.abspath(__file__))
TOP = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
TIMES = os.path.join(HERE, "test-times.tsv")
SHARES = {"Kerf.Modeling.Tests": 4, "Kerf.Kernel.ModelingAlgorithms.Tests": 2}
STARTUP = 12  # seconds a test process takes before its first test and after its last
NS = "{http://microsoft.com/schemas/VisualStudio/TeamTest/2010}"
CRASHED = re.compile(r"Test Run Aborted|host process crashed|run was aborted|process has exited unexpectedly|"
                     r"No test matches|No test is available", re.I)


def suites():
    """The solution's test projects, by name: the list a run is held to, never one kept by hand."""
    text = open(os.path.join(TOP, "Kerf.slnx"), encoding="utf-8-sig").read()
    found = {re.sub(r".*/|\.csproj$", "", p): os.path.dirname(p) for p in re.findall(r'<Project Path="([^"]+\.Tests\.csproj)"', text)}
    if not found:
        sys.exit("no test project in Kerf.slnx")
    return found


def named(short, all_suites):
    """The suite a user names, with or without Kerf. (or Kerf.Kernel.) and .Tests."""
    for form in (short, f"{short}.Tests", f"Kerf.{short}.Tests", f"Kerf.Kernel.{short}.Tests"):
        if form in all_suites:
            return form
    sys.exit(f"no suite {short}: {', '.join(all_suites)}")


def chosen(only):
    every = suites()
    return {s: every[s] for s in every if not only or s in [named(o, every) for o in only]}


# ---- the plan ----------------------------------------------------------------------------------------------------------

def times():
    seconds = collections.defaultdict(dict)
    for line in open(TIMES, encoding="utf-8"):
        if line.strip() and not line.startswith("#"):
            suite, name, s = line.rstrip("\n").split("\t")
            seconds[suite][name] = float(s)
    return seconds


def shares_of(classes, n):
    """The classes of the first n - 1 shares; the last takes every class these don't name, whatever it is."""
    parts = [[] for _ in range(n)]
    load = [0.0] * n
    load[-1] = classes.get("*", 0.0)  # the classes too quick to list
    for name, s in sorted(((c, s) for c, s in classes.items() if c != "*"), key=lambda x: (-x[1], x[0])):
        k = min(range(n), key=lambda i: load[i])
        parts[k].append(name)
        load[k] += s
    return parts, load


def settings(path, threads, tests):
    where = f"    <TestCaseFilter>{escape(tests)}</TestCaseFilter>\n" if tests else ""
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(f'<?xml version="1.0" encoding="utf-8"?>\n<RunSettings>\n  <RunConfiguration>\n{where}'
                f"  </RunConfiguration>\n  <xUnit>\n    <MaxParallelThreads>{threads}</MaxParallelThreads>\n  </xUnit>\n</RunSettings>\n")


def plan(a):
    chosen_suites = chosen(a.only)
    count = dict(SHARES)
    for text in a.shares:
        short, _, n = text.partition("=")
        if not n.isdigit() or int(n) < 1:
            sys.exit(f"--shares {text}: say <suite>=<number>")
        count[named(short, suites())] = int(n)
    recorded = times()
    jobs = []
    for suite, project in chosen_suites.items():
        classes = recorded.get(suite, {})
        n = count.get(suite, 1)
        parts, load = shares_of(classes, n)
        if any(not p for p in parts[:-1]):
            sys.exit(f"{suite}: too few classes in test-times.tsv for {n} shares")
        for k in range(n):
            job = suite if n == 1 else f"{suite}.{k + 1}of{n}"
            if k < n - 1:
                tests = "|".join(f"FullyQualifiedName~{c}." for c in parts[k])
            else:
                tests = "&".join(f"FullyQualifiedName!~{c}." for p in parts[:-1] for c in p)
            settings(os.path.join(a.out, f"{job}.runsettings"), a.threads, tests)
            longest = max([classes[c] for c in parts[k]], default=0.0)
            jobs.append((max(load[k] / a.threads, longest) + STARTUP, job, suite, project, f"{k + 1}/{n}"))
    jobs.sort(key=lambda j: (-j[0], j[1]))  # the longest first
    with open(os.path.join(a.out, "jobs.tsv"), "w", encoding="utf-8", newline="\n") as f:
        for s, job, suite, project, share in jobs:
            f.write(f"{job}\t{suite}\t{project}\t{share}\t{s:.0f}\n")
    return 0


# ---- a run's results ---------------------------------------------------------------------------------------------------

def whole(name):
    """A trx's test name as the list has it: VSTest writes a character past U+FFFF as two \\u escapes there."""
    return re.sub(r"\\u(d[89ab][0-9a-f]{2})\\u(d[c-f][0-9a-f]{2})",
                  lambda m: chr(0x10000 + ((int(m[1], 16) - 0xD800) << 10) + int(m[2], 16) - 0xDC00), name)


def read_trx(path):
    """Its results as (class, test, outcome, seconds), the run's outcome and the number of tests it says it ran."""
    ids, rows, outcome, total = {}, [], None, None
    for _, e in ET.iterparse(path):
        if e.tag == NS + "UnitTest":
            ids[e.get("id")] = e.find(NS + "TestMethod").get("className")
            e.clear()
        elif e.tag == NS + "UnitTestResult":
            h, m, s = (e.get("duration") or "0:0:0").split(":")
            rows.append((e.get("testId"), whole(e.get("testName")), e.get("outcome"), 3600 * int(h) + 60 * int(m) + float(s)))
            e.clear()
        elif e.tag == NS + "Counters":
            total = int(e.get("total"))
        elif e.tag == NS + "ResultSummary":
            outcome = e.get("outcome")
    return [(ids.get(i, "?"), n, o, s) for i, n, o, s in rows], outcome, total


def results(folder, suite):
    """Every trx of a suite in a folder: whole (<suite>.trx) or in shares (<suite>.1of4.trx)."""
    exact = re.compile(re.escape(suite) + r"(\.\d+of\d+)?\.trx$")
    return [r for f in sorted(glob.glob(os.path.join(folder, "*.trx"))) if exact.match(os.path.basename(f)) for r in read_trx(f)[0]]


def listed(path):
    """The tests the build holds, from `dotnet test --list-tests`; None if it didn't list any."""
    names, on = collections.Counter(), False
    for line in open(path, encoding="utf-8", errors="replace"):
        if line.startswith("The following Tests are available"):
            on = True
        elif on and line.startswith("    "):
            names[line[4:].rstrip("\r\n")] += 1
    return names or None


def check(a):
    bad = []
    done = []
    def path(name):
        return os.path.join(a.out, name)
    def text(name):
        return open(path(name), encoding="utf-8", errors="replace").read() if os.path.exists(path(name)) else ""

    summary = text("summary.txt")
    if not re.search(r"^build exit 0\b", summary, re.M):
        bad.append("BUILD: failed or not run (build.log)")
    if not re.search(r"^DONE\b", summary, re.M):
        bad.append("NOT FINISHED: no DONE in summary.txt")
    bad += [f"SLOT: {line}" for line in summary.splitlines() if "slot timeout" in line]

    jobs = collections.defaultdict(list)
    for line in text("jobs.tsv").splitlines():
        job, suite, _, share, *_ = line.split("\t")
        jobs[suite].append((job, share))
    passed = skipped = 0
    for suite in chosen(a.only):
        if not jobs[suite]:
            bad.append(f"MISSING SUITE: {suite} is in Kerf.slnx and has no job")
            continue
        n = int(jobs[suite][0][1].split("/")[1])
        if sorted(s for _, s in jobs[suite]) != sorted(f"{k}/{n}" for k in range(1, n + 1)):
            bad.append(f"MISSING SHARE: {suite} has jobs {', '.join(s for _, s in jobs[suite])}")
        ran, owner, names = collections.Counter(), {}, collections.defaultdict(set)
        for job, _ in jobs[suite]:
            exits = re.findall(rf"^{re.escape(job)} exit (-?\d+)\b", summary, re.M)
            if exits != ["0"]:
                bad.append(f"EXIT: {job} {'has no exit line' if not exits else 'exited ' + ', '.join(exits)}")
            if crash := CRASHED.search(text(f"{job}.log")):
                bad.append(f"CRASH: {job}.log says \"{crash[0]}\"")
            try:
                rows, outcome, total = read_trx(path(f"{job}.trx"))
            except (OSError, ET.ParseError) as e:
                bad.append(f"NO RESULTS: {job}.trx: {e}")
                continue
            if outcome != "Completed" or total != len(rows) or not rows:
                bad.append(f"INCOMPLETE: {job}.trx ended \"{outcome}\", {len(rows)} results of {total}")
            for cls, name, result, _ in rows:
                ran[name] += 1
                if owner.setdefault(cls, job) != job:
                    names[cls].add(job)
                if result == "Passed":
                    passed += 1
                elif result == "NotExecuted":
                    skipped += 1
                else:
                    bad.append(f"FAILED: {name} ({result})")
        bad += [f"TWICE: {cls} ran in {owner[cls]} and {', '.join(sorted(j))}" for cls, j in names.items()]

        if not re.search(rf"^{re.escape(suite)} list exit 0$", summary, re.M):
            bad.append(f"NO LIST: listing {suite}'s tests failed")
        build = listed(path(f"{suite}.list.txt")) if os.path.exists(path(f"{suite}.list.txt")) else None
        if build is None:
            bad.append(f"NO LIST: {suite}.list.txt names no test")
            continue
        # A theory whose data can't be named ahead is listed once by its method, and gives a result for each row
        cases = collections.defaultdict(int)
        for name, k in ran.items():
            if name not in build:
                cases[name.split("(", 1)[0]] += k
        for name, k in build.items():
            if ran[name] == k:
                continue
            if ran[name] == 0 and k == 1 and cases.pop(name, 0):
                continue
            bad.append(f"{'MISSING' if ran[name] < k else 'TWICE'}: {name} ran {ran[name]} times, not {k}")
        bad += [f"NOT LISTED: {name} ran ({k} results) and the build doesn't list it" for name, k in cases.items()]
        done.append(suite)

    for line in bad[:60]:
        print(line)
    if len(bad) > 60:
        print(f"and {len(bad) - 60} more")
    counts = f"{passed} passed, {skipped} skipped, {len(done)} suites, {sum(len(jobs[s]) for s in done)} jobs"
    partial = "PARTIAL RUN, " if a.only else ""
    print(f"{partial}{'NOT CLEAN: ' + str(len(bad)) + ' problems; ' if bad else 'CLEAN: '}{counts}")
    return 1 if bad else 0


def compare(a):
    differ = 0
    for suite in chosen(a.only):
        x, y = (collections.Counter((c, n, o) for c, n, o, _ in results(f, suite)) for f in (a.a, a.b))
        gone, new = x - y, y - x
        differ += len(gone) + len(new) + (not x or not y)
        twice = sum(1 for k in y if y[k] > 1)
        print(f"{suite}: {sum(x.values())} and {sum(y.values())} results, {len(gone)} only in the first, {len(new)} only in the second, "
              f"{twice} named more than once")
        for mark, side in (("-", gone), ("+", new)):
            for (_, name, result), k in list(side.items())[:40]:
                print(f"  {mark} {name} {result}" + (f" x{k}" if k > 1 else ""))
    return 1 if differ else 0


def write_times(a):
    with open(TIMES, "w", encoding="utf-8", newline="\n") as f:
        f.write("# Seconds each test class took in a full run, for full-run.py to balance the shares by: the classes of\n"
                "# a second or more, and * for the rest together. Written by `full-run.py times <run>`; a class it doesn't\n"
                "# name runs in its suite's last share, so a stale line costs time and never a test.\n")
        for suite in sorted(suites()):
            took = collections.Counter()
            for cls, _, _, s in results(a.out, suite):
                took[cls] += s
            if not took:
                sys.exit(f"no results of {suite} in {a.out}")
            for cls, s in sorted(took.items()):
                if s >= 1:
                    f.write(f"{suite}\t{cls}\t{s:.0f}\n")
            f.write(f"{suite}\t*\t{sum(s for s in took.values() if s < 1):.0f}\n")
    return 0


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(required=True)
    for name, act, args in (("plan", plan, ["out"]), ("check", check, ["out"]), ("compare", compare, ["a", "b"]), ("times", write_times, ["out"])):
        q = sub.add_parser(name)
        q.set_defaults(act=act)
        if name != "times":
            q.add_argument("--only", action="append", default=[])
        if name == "plan":
            q.add_argument("--shares", action="append", default=[])
            q.add_argument("--threads", type=int, default=4)
        for x in args:
            q.add_argument(x)
    a = p.parse_args()
    return a.act(a)


sys.exit(main())
