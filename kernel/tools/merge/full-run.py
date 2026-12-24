"""The shares and the judge of a full test run (README.md; full-run.sh calls it).

  full-run.py plan [--shares SUITE=N].. [--only SUITE].. [--threads N] OUT   write OUT/jobs.tsv and the .runsettings
  full-run.py check [--only SUITE].. OUT       exit 0 only if every test the build holds ran once or was skipped, none failed
                                               and none left since the last accepted run without a reason given
  full-run.py accept OUT                       make a clean full run the accepted one (accepted-tests.txt)
  full-run.py sources | built OUT | unbuilt    what a build was made from, for --no-build (full-run.sh calls these)
  full-run.py compare [--only SUITE].. A B     the tests and outcomes of two runs' trx files; exit 1 if they differ
  full-run.py times OUT                        write test-times.tsv, which balances the shares, from a run's trx files
"""
import argparse
import collections
import glob
import hashlib
import json
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape

HERE = os.path.dirname(os.path.abspath(__file__))
TOP = os.path.normpath(os.path.join(HERE, "..", "..", ".."))
TIMES = os.path.join(HERE, "test-times.tsv")
ACCEPTED = os.path.join(HERE, "accepted-tests.txt")
CHANGES = os.path.join(HERE, "changed-tests.d")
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


# ---- the last accepted run ---------------------------------------------------------------------------------------------

def held(rows):
    """What the accepted list keeps of a suite's results, by test method: results, skipped, and a mark of the rows' names."""
    names, skipped = collections.defaultdict(list), collections.Counter()
    for _, name, outcome, _ in rows:
        method = name.split("(", 1)[0]
        names[method].append(name)
        skipped[method] += outcome == "NotExecuted"
    return {m: (len(n), skipped[m], "-" if n == [m] else hashlib.sha256("\n".join(sorted(n)).encode()).hexdigest()[:8])
            for m, n in names.items()}


def read_accepted(path):
    kept, suite, cls = collections.defaultdict(dict), None, None
    for line in open(path, encoding="utf-8"):
        line = line.rstrip("\n")
        if line.startswith("== "):
            suite = line[3:]
        elif line.startswith("= "):
            cls = line[2:]
        elif line and not line.startswith("#"):
            method, count, skipped, mark = line.split(" ")
            kept[suite][f"{cls}.{method}"] = (int(count), int(skipped), mark)
    return kept


def write_accepted(path, by_suite, of):
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(f"# The tests of the last accepted full run ({of}): each method, its results, how many were skipped, and a mark\n"
                "# of its rows' names. Written by `full-run.py accept <run>`; don't edit it (README.md).\n")
        for suite in sorted(by_suite):
            f.write(f"== {suite}\n")
            last = None
            for name in sorted(by_suite[suite], key=lambda n: n.rpartition(".")[::2]):
                cls, _, method = name.rpartition(".")
                if cls != last:
                    f.write(f"= {cls}\n")
                    last = cls
                f.write(" ".join([method, *map(str, by_suite[suite][name])]) + "\n")


def read_changes(folder):
    """The reasons given: (gone, skipped or rows, a method or Class.*) to (reason, file); and the lines that aren't one."""
    given, wrong = {}, []
    for path in sorted(glob.glob(os.path.join(folder, "*.txt"))):
        for line in open(path, encoding="utf-8"):
            line = line.strip()
            if not line or line.startswith("#"):
                continue
            what, _, rest = line.partition(" ")
            name, _, reason = rest.strip().partition(" ")
            if what not in ("gone", "skipped", "rows") or not reason.strip():
                wrong.append(f"CHANGE NOTE: {os.path.basename(path)}: \"{line}\" isn't gone|skipped|rows, a test or Class.*, and a reason")
            else:
                given[what, name] = (reason.strip(), os.path.basename(path))
    return given, wrong


def left(before, now):
    """Each test whose results aren't the accepted ones: gone, newly skipped, or of other rows. A new test isn't one."""
    for name, (count, skipped, mark) in sorted(before.items()):
        if name not in now:
            yield "gone", name, f"had {count} results"
        elif now[name][1] > skipped:
            yield "skipped", name, f"{now[name][1]} skipped, was {skipped}"
        elif now[name][0] != count or now[name][2] != mark:
            yield "rows", name, f"{now[name][0]} results, had {count}" if now[name][0] != count else f"{count} results, but not the same rows"


def against_accepted(a, ran):
    """The problems, and the changes a reason was given for."""
    if not os.path.exists(a.accepted):
        return [f"NO ACCEPTED LIST: {a.accepted}"], []
    before = read_accepted(a.accepted)
    given, bad = read_changes(a.changes)
    used, noted = set(), []
    for suite in before:
        if suite not in ran:  # one whose results aren't whole has said so in check
            if suite not in suites():
                bad.append(f"GONE: the suite {suite}, with {len(before[suite])} tests")
            continue
        for what, name, how in left(before[suite], ran[suite]):
            key = next((k for k in ((what, name), (what, name.rpartition(".")[0] + ".*")) if k in given), None)
            if key:
                used.add(key)
                noted.append(f"accepted: {what} {name} ({how}): {given[key][0]}")
            else:
                bad.append(f"{what.upper()}: {name} ({how}) and changed-tests.d gives no reason")
    if len(ran) == len(suites()):
        bad += [f"CHANGE NOTE: {where}: {what} {name}, and it isn't" for (what, name), (_, where) in given.items() if (what, name) not in used]
    return bad, noted


# ---- what a build was made from ----------------------------------------------------------------------------------------

def git(*args):
    return subprocess.run(["git", "-C", TOP, *args], capture_output=True, check=True).stdout


def sources():
    """The commit, and a digest of it with every uncommitted change and untracked file."""
    head = git("rev-parse", "HEAD").decode().strip()
    digest = hashlib.sha256(head.encode() + git("diff", "HEAD", "--binary"))
    for name in sorted(git("ls-files", "-o", "-z", "--exclude-standard").split(b"\0")):
        path = os.path.join(TOP, os.fsdecode(name))
        if name and os.path.isfile(path):
            digest.update(name + b"\0" + open(path, "rb").read())
    return [head, digest.hexdigest()]


def binaries():
    found = [p for project in suites().values() for p in glob.glob(os.path.join(TOP, project, "bin", "Release", "**", "Kerf*.dll"), recursive=True)]
    return {os.path.relpath(p, TOP).replace(os.sep, "/"): [os.path.getsize(p), os.stat(p).st_mtime_ns] for p in found}


def stamp():
    return os.path.join(TOP, os.fsdecode(git("rev-parse", "--git-path", "kerf-full-run-build.json")).strip())


def print_sources(a):
    print(json.dumps(sources()))
    return 0


def built(a):
    """After a build: the sources it began with (OUT/sources.json) and the binaries it left."""
    with open(os.path.join(a.out, "sources.json"), encoding="utf-8") as f:
        made_of = json.load(f)
    with open(stamp(), "w", encoding="utf-8") as f:
        json.dump({"sources": made_of, "binaries": binaries()}, f)
    return 0


def unbuilt(a):
    """For --no-build: whether the binaries there are those a full-run.sh made of these very sources."""
    if not os.path.exists(stamp()):
        print("STALE: full-run.sh hasn't built this checkout, so nothing says what the binaries were made from")
        return 1
    with open(stamp(), encoding="utf-8") as f:
        was = json.load(f)
    head, digest = sources()
    if was["sources"][0] != head:
        print(f"STALE: the binaries were built at {was['sources'][0]}, not at {head}")
    elif was["sources"][1] != digest:
        print("STALE: the sources have changed since the binaries were built")
    elif was["binaries"] != binaries():
        print("STALE: the binaries aren't the ones full-run.sh built")
    else:
        return 0
    return 1


def check(a):
    bad = []
    done = []
    skips = []
    ran_of = {}
    def path(name):
        return os.path.join(a.out, name)
    def text(name):
        return open(path(name), encoding="utf-8", errors="replace").read() if os.path.exists(path(name)) else ""

    summary = text("summary.txt")
    if not re.search(r"^build exit 0\b", summary, re.M):
        bad.append("BUILD: failed or not run (build.log)")
    if not re.search(r"^DONE\b", summary, re.M):
        bad.append("NOT FINISHED: no DONE in summary.txt")
    bad += re.findall(r"^STALE: .*", summary, re.M)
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
        all_rows = []
        ran, owner, names = collections.Counter(), {}, collections.defaultdict(set)
        for job, _ in jobs[suite]:
            exits = re.findall(rf"^{re.escape(job)} exit (-?\d+)\b", summary, re.M)
            if exits != ["0"]:
                bad.append(f"EXIT: {job} {'has no exit line' if not exits else 'exited ' + ', '.join(exits)}")
            if crash := CRASHED.search(text(f"{job}.log")):
                bad.append(f"CRASH: {job}.log says \"{crash[0]}\"")
            ends = text(f"{job}.host").split()
            if ends != ["started", "ended", "0"]:
                bad.append(f"CRASH: {job}'s test process didn't come to its end ({' '.join(ends) or 'no mark of its start'})")
            try:
                rows, outcome, total = read_trx(path(f"{job}.trx"))
            except (OSError, ET.ParseError) as e:
                bad.append(f"NO RESULTS: {job}.trx: {e}")
                continue
            if outcome != "Completed" or total != len(rows) or not rows:
                bad.append(f"INCOMPLETE: {job}.trx ended \"{outcome}\", {len(rows)} results of {total}")
            all_rows += rows
            for cls, name, result, _ in rows:
                ran[name] += 1
                if owner.setdefault(cls, job) != job:
                    names[cls].add(job)
                if result == "Passed":
                    passed += 1
                elif result == "NotExecuted":
                    skipped += 1
                    skips.append(name)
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
        ran_of[suite] = held(all_rows)

    problems, noted = against_accepted(a, ran_of)
    bad += problems
    for line in sorted(skips):
        print(f"skipped: {line}")
    for line in noted:
        print(line)
    for line in bad[:60]:
        print(line)
    if len(bad) > 60:
        print(f"and {len(bad) - 60} more")
    counts = f"{passed} passed, {skipped} skipped, {len(done)} suites, {sum(len(jobs[s]) for s in done)} jobs"
    partial = ("PARTIAL RUN, " if a.only else "") + ("NOT BUILT (--no-build), " if re.search(r"^build exit 0 \(not built", summary, re.M) else "")
    if at := re.search(r"^at (\w+), (\d+) changed", summary, re.M):
        print(f"commit {at[1]}" + (f" and {at[2]} uncommitted files" if at[2] != "0" else ", nothing uncommitted"))
    print(f"{partial}{'NOT CLEAN: ' + str(len(bad)) + ' problems; ' if bad else 'CLEAN: '}{counts}")
    return 1 if bad else 0


def accept(a):
    """The accepted list from a clean run of everything, and the reasons it was given done with."""
    a.only = []
    if check(a) != 0:
        sys.exit("not accepted: the run isn't clean")
    summary = open(os.path.join(a.out, "summary.txt"), encoding="utf-8").read()
    if re.search(r"^build exit 0 \(not built", summary, re.M):
        sys.exit("not accepted: a run with --no-build")
    at = re.search(r"^at (\w+)", summary, re.M)
    write_accepted(a.accepted, {s: held(results(a.out, s)) for s in suites()}, at[1] if at else "?")
    for path in glob.glob(os.path.join(a.changes, "*.txt")):
        os.remove(path)
    print(f"accepted: commit {os.path.relpath(a.accepted, TOP)} and the notes removed from {os.path.relpath(a.changes, TOP)}")
    return 0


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
    for name, act, args in (("plan", plan, ["out"]), ("check", check, ["out"]), ("compare", compare, ["a", "b"]), ("times", write_times, ["out"]),
                            ("accept", accept, ["out"]), ("sources", print_sources, []), ("built", built, ["out"]), ("unbuilt", unbuilt, [])):
        q = sub.add_parser(name)
        q.set_defaults(act=act)
        if name in ("check", "accept"):
            q.add_argument("--accepted", default=ACCEPTED)
            q.add_argument("--changes", default=CHANGES)
        if name in ("plan", "check", "compare"):
            q.add_argument("--only", action="append", default=[])
        if name == "plan":
            q.add_argument("--shares", action="append", default=[])
            q.add_argument("--threads", type=int, default=4)
        for x in args:
            q.add_argument(x)
    a = p.parse_args()
    return a.act(a)


sys.exit(main())
