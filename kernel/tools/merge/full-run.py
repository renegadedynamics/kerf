"""The shares and the judge of a full test run (README.md; full-run.sh calls it).

  full-run.py plan [--shares SUITE=N].. [--only SUITE].. [--threads N] OUT   write OUT/jobs.tsv and the .runsettings
  full-run.py check [--only SUITE].. OUT       exit 0 only if every test the build holds ran once or was skipped, none failed
                                               and every test did as in the last accepted run or has a note
  full-run.py accept OUT                       make a clean full run the accepted one (accepted-tests.txt)
  full-run.py begin | built | unbuilt OUT      what a build was made from, for --no-build (full-run.sh calls these)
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
NOTES = os.path.join(HERE, "changed-tests.d")
SHARES = {"Kerf.Modeling.Tests": 4, "Kerf.Kernel.ModelingAlgorithms.Tests": 2}
STARTUP = 12  # seconds a test process takes before its first test and after its last
NS = "{http://microsoft.com/schemas/VisualStudio/TeamTest/2010}"
COMMIT = re.compile(r"^at ([0-9a-f]{40}), (\d+) changed$", re.M)
NOT_BUILT = re.compile(r"^build exit 0 \(not built", re.M)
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
    """Its results as (class, test, outcome, seconds, method), the run's outcome and the number of tests it says it ran."""
    ids, rows, outcome, total = {}, [], None, None
    for _, e in ET.iterparse(path):
        if e.tag == NS + "UnitTest":
            method = e.find(NS + "TestMethod")
            ids[e.get("id")] = (method.get("className"), method.get("name"))
            e.clear()
        elif e.tag == NS + "UnitTestResult":
            h, m, s = (e.get("duration") or "0:0:0").split(":")
            rows.append((e.get("testId"), whole(e.get("testName")), e.get("outcome"), 3600 * int(h) + 60 * int(m) + float(s)))
            e.clear()
        elif e.tag == NS + "Counters":
            total = int(e.get("total"))
        elif e.tag == NS + "ResultSummary":
            outcome = e.get("outcome")
    return [(ids[i][0], n, o, s, ids[i][1]) for i, n, o, s in rows], outcome, total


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
# A run as records: "<suite>/<class>.<method>" to what became of its rows, "<passed>+<skipped>" and, where it has rows with
# names, ":" and a digest of the names, each marked if it was skipped. "<suite>/" stands for the suite itself.

def records(suite, rows):
    of = collections.defaultdict(list)
    for cls, name, outcome, _, method in rows:
        test = f"{cls}.{method}"
        of[test].append((name.removeprefix(test), outcome != "Passed"))
    kept = {f"{suite}/": "suite"}
    for test, r in of.items():
        skipped = sum(s for _, s in r)
        digest = "" if len(r) == 1 and not r[0][0] else ":" + hashlib.sha256(repr(sorted(r)).encode()).hexdigest()[:12]
        kept[f"{suite}/{test}"] = f"{len(r) - skipped}+{skipped}{digest}"
    return kept


def suite_of(key):
    return key.split("/", 1)[0]


def read_accepted(path):
    kept, at = {}, ""
    for line in open(path, encoding="utf-8"):
        if line.startswith("#") or not line.strip():
            continue
        first, second = line.split()
        if first == "==":
            kept[f"{second}/"] = "suite"
            at = f"{second}/"
        elif first == "=":
            at = f"{suite_of(at)}/{second}."
        else:
            kept[at + first] = second
    return kept


def write_accepted(kept, commit):
    """Written beside, read back and only then put in place: a list that can't be read must never be the accepted one."""
    new, last = ACCEPTED + ".new", None
    with open(new, "w", encoding="utf-8", newline="\n") as f:
        f.write(f"# Every test of the last accepted full run, commit {commit}, and what became of its rows (README.md).\n"
                "# Written by `full-run.py accept <run>`; never edited.\n")
        for key in sorted(kept, key=lambda k: (suite_of(k), k.rpartition(".")[::2] if not k.endswith("/") else ("", ""))):
            group, _, method = key.partition("/")[2].rpartition(".")
            if key.endswith("/"):
                f.write(f"== {key[:-1]}\n")
                continue
            if (suite_of(key), group) != last:
                last = (suite_of(key), group)
                f.write(f"= {group}\n")
            f.write(f"{method} {kept[key]}\n")
    if read_accepted(new) != kept:
        raise ValueError(f"{new} doesn't read back as it was written")
    os.replace(new, ACCEPTED)


def read_notes():
    """Each note, "<test> <old> <new> <reason>", by its test; and what is wrong with the others."""
    notes, wrong = {}, []
    for path in sorted(glob.glob(os.path.join(NOTES, "*"))):
        for line in open(path, encoding="utf-8"):
            if line.startswith("#") or not line.strip():
                continue
            parts = line.split(None, 3)
            if len(parts) < 4 or parts[0] in notes:
                wrong.append(f"NOTE: {os.path.basename(path)}: {'a second note for' if len(parts) == 4 else 'not a test, old, new and a reason:'} {line.strip()}")
            else:
                notes[parts[0]] = parts[1:]
    return notes, wrong


def against_accepted(now, whole_suites, everything):
    """Every difference between a run and the accepted one but a new test, unless a note states exactly that difference: the
    problems, the notes used and the new tests. Only suites whose results are whole are compared, and those the solution has lost."""
    if not os.path.exists(ACCEPTED):
        return [f"NO ACCEPTED LIST: {ACCEPTED}"], [], []
    solution = suites()
    compared = lambda key: suite_of(key) in whole_suites or (everything and suite_of(key) not in solution)
    before = {k: r for k, r in read_accepted(ACCEPTED).items() if compared(k)}
    new = {k for k in now if k not in before}
    notes, bad = read_notes()
    used, reached, unnoted = [], set(), []
    for key in sorted(before.keys() | {k for k in new if k.endswith("/")}):
        old, is_now = before.get(key, "none"), now.get(key, "gone")
        if old == is_now:
            continue
        said = notes.pop(key, None)
        if said and said[0] == old and said[1] == is_now:
            used.append(f"accepted: {key} {old} {is_now} {said[2].strip()}")
            continue
        # A test moved has its record under the other name, which no accepted test and no other note has
        there = [k for k in new - reached if now[k] == old and not k.endswith("/")] if is_now == "gone" else []
        if said and said[0] == old and said[1].removeprefix("moved:") in there and said[1].startswith("moved:"):
            reached.add(said[1].removeprefix("moved:"))
            used.append(f"accepted: {key} {old} {said[1]} {said[2].strip()}")
            continue
        unnoted.append((key, old, is_now, f"   (its note says {said[0]} {said[1]})" if said else ""))
    # Where a test gone may have moved to: the one new test with its record, class and method, then with its record and method
    # (a class's namespace changes with its project). A place offered to one test isn't offered to another
    offered = {}
    for parts in (2, 1):
        free = collections.defaultdict(list)
        for k in new - reached - set(offered.values()):
            free[now[k], *k.split(".")[-parts:]].append(k)
        for key, old, is_now, _ in unnoted:
            there = free[old, *key.split(".")[-parts:]] if is_now == "gone" and key not in offered else []
            if len(there) == 1:
                offered[key] = there.pop()
    bad += [f"CHANGED: {key} {old} {'moved:' + offered[key] if key in offered else is_now}{said}" for key, old, is_now, said in unnoted]
    bad += [f"NOTE: {key} {old} {is_now}: nothing changed so" for key, (old, is_now, _) in notes.items() if compared(key)]
    bad += [f"NOTE: {key}: no such suite" for key in notes if everything and not compared(key) and suite_of(key) not in solution]
    return bad, used, sorted(k for k in new - reached if not k.endswith("/"))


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


def begin(a):
    """Before a build: the sources it is made from, to OUT/sources.json, and the line that tells the judge the commit."""
    head, digest = sources()
    with open(os.path.join(a.out, "sources.json"), "w", encoding="utf-8") as f:
        json.dump([head, digest], f)
    print(f"at {head}, {len(git('status', '--porcelain').splitlines())} changed")
    return 0


def built(a):
    """After a build: the sources it began with and the binaries it left, beside the checkout's git files."""
    with open(os.path.join(a.out, "sources.json"), encoding="utf-8") as f:
        made_of = json.load(f)
    with open(stamp(), "w", encoding="utf-8") as f:
        json.dump({"sources": made_of, "binaries": binaries()}, f)
    return 0


def unbuilt(a):
    """For --no-build: exit 0 only if the binaries there are those a full-run.sh made of these very sources."""
    with open(stamp(), encoding="utf-8") as f:
        was = json.load(f)
    if was["sources"] != sources():
        print(f"STALE: the binaries were built of other sources, at {was['sources'][0]}")
    elif not was["binaries"] or was["binaries"] != binaries():
        print("STALE: the binaries aren't the ones full-run.sh built")
    else:
        return 0
    return 1


def check(a):
    bad = []
    done = []
    skips = []
    now, clean = {}, set()  # the records of the suites with nothing wrong
    def path(name):
        return os.path.join(a.out, name)
    def text(name):
        return open(path(name), encoding="utf-8", errors="replace").read() if os.path.exists(path(name)) else ""

    summary = text("summary.txt")
    commit = COMMIT.findall(summary)
    if len(commit) != 1:
        bad.append("COMMIT: summary.txt doesn't say what was run")
    if re.findall(r"^build exit (\S+)", summary, re.M) != ["0"]:
        bad.append("BUILD: failed or not run (build.log)")
    bad += [f"HELPER: full-run.py {line}" for line in re.findall(r"^helper (.* exit (?!0$).*)", summary, re.M)]
    if NOT_BUILT.search(summary) and not re.search(r"^helper unbuilt exit 0$", summary, re.M):
        bad.append("STALE: nothing says the binaries were made of these sources")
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
        problems = len(bad)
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
            for cls, name, result, _, _ in rows:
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
        if len(bad) == problems:
            clean.add(suite)
            now.update(records(suite, all_rows))

    changes, noted, new = against_accepted(now, clean, not a.only)
    changed = [c for c in changes if c.startswith("CHANGED:")]
    bad += [c for c in changes if c not in changed]
    for line in sorted(skips):
        print(f"skipped: {line}")
    for line in noted:
        print(line)
    classes = collections.defaultdict(list)
    for key in new:
        classes[key.rpartition(".")[0]].append(key.rpartition(".")[2])
    print(f"new since the accepted run: {len(new)} tests")
    for cls, methods in classes.items():
        print(f"  new: {cls}: {', '.join(methods)}")
    for line in bad[:60]:
        print(line)
    if len(bad) > 60:
        print(f"and {len(bad) - 60} more")
    for line in changed:  # all of them, to be copied into a note once looked at
        print(line)
    bad += changed
    counts = f"{passed} passed, {skipped} skipped, {len(done)} suites, {sum(len(jobs[s]) for s in done)} jobs"
    partial = ("PARTIAL RUN, " if a.only else "") + ("NOT BUILT (--no-build), " if NOT_BUILT.search(summary) else "")
    for head, uncommitted in commit:
        print(f"commit {head}" + (f" and {uncommitted} uncommitted files" if uncommitted != "0" else ", nothing uncommitted"))
    print(f"{partial}{'NOT CLEAN: ' + str(len(bad)) + ' problems; ' if bad else 'CLEAN: '}{counts}")
    return 1 if bad else 0


def accept(a):
    """Makes a clean run of everything, built from HEAD with nothing uncommitted, the accepted one, and removes the notes it
    used: all there are, as a note not used isn't clean."""
    a.only = []
    head = git("rev-parse", "HEAD").decode().strip()
    with open(os.path.join(a.out, "summary.txt"), encoding="utf-8") as f:
        summary = f.read()
    if check(a) != 0:
        sys.exit("not accepted: the run isn't clean")
    if NOT_BUILT.search(summary) or COMMIT.findall(summary) != [(head, "0")] or git("status", "--porcelain"):
        sys.exit(f"not accepted: it must be a run that built {head}, the commit checked out, with nothing uncommitted then or now")
    kept = {}
    for suite in suites():
        kept.update(records(suite, results(a.out, suite)))
    write_accepted(kept, head)
    for path in glob.glob(os.path.join(NOTES, "*")):
        os.remove(path)
    print(f"accepted {head}: commit {os.path.relpath(ACCEPTED, TOP)} and the notes removed from {os.path.relpath(NOTES, TOP)}")
    return 0


def compare(a):
    differ = 0
    for suite in chosen(a.only):
        x, y = (collections.Counter((c, n, o) for c, n, o, _, _ in results(f, suite)) for f in (a.a, a.b))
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
            for cls, _, _, s, _ in results(a.out, suite):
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
                            ("accept", accept, ["out"]), ("begin", begin, ["out"]), ("built", built, ["out"]), ("unbuilt", unbuilt, ["out"])):
        q = sub.add_parser(name)
        q.set_defaults(act=act)
        if name in ("plan", "check", "compare"):
            q.add_argument("--only", action="append", default=[])
        if name == "plan":
            q.add_argument("--shares", action="append", default=[])
            q.add_argument("--threads", type=int, default=4)
        for x in args:
            q.add_argument(x)
    a = p.parse_args()
    try:
        return a.act(a)
    except Exception as e:  # whatever it is, the run hasn't been judged
        if a.act in (check, accept):
            print("NOT CLEAN: the judge itself failed")
        raise e


sys.exit(main())
