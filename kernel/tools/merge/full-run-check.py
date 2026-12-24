"""Shows that the judge of a full run (full-run.py check) still fails a bad one: `python full-run-check.py`.

Makes a small clean run of every suite in a temporary folder, checks it is judged clean, then spoils a copy in each way a
run can go wrong and checks that each is refused, and for its own reason. A few seconds; run it after changing full-run.py
or full-run.sh.
"""
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
MODELING = "Kerf.Modeling.Tests"
SHARED = 4


def suites():
    text = open(os.path.join(HERE, "..", "..", "..", "Kerf.slnx"), encoding="utf-8-sig").read()
    return [p.split("/")[-1].removesuffix(".csproj") for p in text.split('"') if p.endswith(".Tests.csproj")]


def escaped(name):
    """As VSTest writes a character past U+FFFF in a trx."""
    return name.replace("\U0001F600", r"\ud83d\ude00")


def trx(tests, outcome="Completed"):
    ids = {t: str(i) for i, (_, t, _) in enumerate(tests)}
    rows = "".join(f'<UnitTestResult testId="{ids[t]}" testName="{escaped(t)}" outcome="{o}" duration="00:00:01" />' for _, t, o in tests)
    units = "".join(f'<UnitTest id="{ids[t]}" name="{t}"><TestMethod className="{c}" name="x" /></UnitTest>' for c, t, _ in tests)
    return (f'<?xml version="1.0"?><TestRun xmlns="http://microsoft.com/schemas/VisualStudio/TeamTest/2010"><Results>{rows}</Results>'
            f'<TestDefinitions>{units}</TestDefinitions><ResultSummary outcome="{outcome}"><Counters total="{len(tests)}" /></ResultSummary></TestRun>')


def write(folder, name, text):
    with open(os.path.join(folder, name), "w", encoding="utf-8", newline="\n") as f:
        f.write(text)


def read(folder, name):
    return open(os.path.join(folder, name), encoding="utf-8").read()


def edit(folder, name, old, new):
    text = read(folder, name)
    assert old in text, f"{old} not in {name}"
    write(folder, name, text.replace(old, new, 1))


def clean(folder):
    summary, jobs = ["build exit 0"], []
    for suite in suites():
        n = SHARED if suite == MODELING else 1
        names = []
        for k in range(1, n + 1):
            job = suite if n == 1 else f"{suite}.{k}of{n}"
            cls = f"{suite}.Class{k}"
            # a fact, a theory of two named rows, one skipped, and a theory whose rows the list can't name
            tests = [(cls, f"{cls}.Fact", "Passed"), (cls, f"{cls}.Rows(x: 1)", "Passed"), (cls, f"{cls}.Rows(x: \U0001F600)", "Passed"),
                     (cls, f"{cls}.Skipped", "NotExecuted"), (cls, f"{cls}.Unnamed(a)", "Passed"), (cls, f"{cls}.Unnamed(b)", "Passed")]
            names += [t for _, t, _ in tests[:4]] + [f"{cls}.Unnamed"]
            write(folder, f"{job}.trx", trx(tests))
            write(folder, f"{job}.log", "Passed!\n")
            write(folder, f"{job}.host", "started\nended 0\n")
            jobs.append(f"{job}\t{suite}\tproject\t{k}/{n}\t1")
            summary.append(f"{job} exit 0 from 1s to 2s Passed!")
        summary.append(f"{suite} list exit 0")
        write(folder, f"{suite}.list.txt", "The following Tests are available:\n" + "".join(f"    {t}\n" for t in names))
    write(folder, "jobs.tsv", "\n".join(jobs) + "\n")
    write(folder, "summary.txt", "\n".join(summary + ["DONE at 3s"]) + "\n")


def judged(folder, act="check"):
    """The judge on a run, held to an accepted list and change notes of its own beside the runs."""
    top = os.path.dirname(folder)
    r = subprocess.run([sys.executable, os.path.join(HERE, "full-run.py"), act, "--accepted", os.path.join(top, "accepted.txt"),
                        "--changes", os.path.join(top, "changes"), folder], capture_output=True, text=True, encoding="utf-8")
    return r.returncode, r.stdout + r.stderr


SHARE = f"{MODELING}.2of4"
FIRST = f"{MODELING}.1of4"
WHOLE = "Kerf.Sketching.Tests"


def without(folder, *names):
    for name in names:
        if os.path.exists(os.path.join(folder, name)):
            os.remove(os.path.join(folder, name))


def drop_job(folder):
    """The share planned nowhere, as if the plan had lost it."""
    without(folder, f"{SHARE}.trx", f"{SHARE}.log")
    write(folder, "jobs.tsv", "".join(line + "\n" for line in read(folder, "jobs.tsv").splitlines() if not line.startswith(SHARE)))


def drop_suite(folder):
    write(folder, "jobs.tsv", "".join(line + "\n" for line in read(folder, "jobs.tsv").splitlines() if not line.startswith(WHOLE)))


def lose(folder, test):
    """A test gone from the source: neither listed nor run."""
    listed = read(folder, f"{MODELING}.list.txt")
    write(folder, f"{MODELING}.list.txt", listed.replace(f"    {test}\n", ""))
    text = read(folder, f"{SHARE}.trx")
    row = next(r for r in text.split("<UnitTestResult")[1:] if f'testName="{escaped(test)}"' in r).split("/>")[0]
    write(folder, f"{SHARE}.trx", text.replace(f"<UnitTestResult{row}/>", "").replace('total="6"', 'total="5"'))


def note(folder, text):
    write(os.path.join(os.path.dirname(folder), "changes"), "lane.txt", text)


GONE = f"{MODELING}.Class2.Fact"
SPOILT = [
    ("a test gone from the source", lambda f: lose(f, GONE), "GONE:"),
    ("a row gone from a theory", lambda f: lose(f, f"{MODELING}.Class2.Rows(x: 1)"), "ROWS:"),
    ("a row gone that the list can't name", lambda f: lose(f, f"{MODELING}.Class2.Unnamed(a)") , "ROWS:"),
    ("a test newly skipped", lambda f: edit(f, f"{SHARE}.trx", f'testName="{GONE}" outcome="Passed"', f'testName="{GONE}" outcome="NotExecuted"'), "SKIPPED:"),
    ("a reason for another change", lambda f: (lose(f, GONE), note(f, f"skipped {GONE} it is slow\n")), "GONE:"),
    ("a change named with no reason", lambda f: (lose(f, GONE), note(f, f"gone {GONE}\n")), "CHANGE NOTE:"),
    ("a reason for nothing", lambda f: note(f, f"gone {GONE} moved\n"), "CHANGE NOTE:"),
    ("a process that died as it ended", lambda f: write(f, f"{SHARE}.host", "started\n"), "CRASH:"),
    ("a process that ended with a code", lambda f: write(f, f"{SHARE}.host", "started\nended 3\n"), "CRASH:"),
    ("a process that left no mark", lambda f: without(f, f"{SHARE}.host"), "CRASH:"),
    ("stale binaries", lambda f: edit(f, "summary.txt", "build exit 0", "build exit 0 (not built: --no-build)\nSTALE: old"), "STALE:"),
    ("the build failed", lambda f: edit(f, "summary.txt", "build exit 0", "build exit 1"), "BUILD:"),
    ("the run was cut off", lambda f: edit(f, "summary.txt", "DONE", "still going"), "NOT FINISHED:"),
    ("a job had no slot", lambda f: edit(f, "summary.txt", f"{SHARE} exit 0 from 1s to 2s Passed!", f"{SHARE} slot timeout"), "SLOT:"),
    ("a share left no results", lambda f: without(f, f"{SHARE}.trx"), f"NO RESULTS: {SHARE}"),
    ("a share left out of the plan", drop_job, "MISSING SHARE:"),
    ("a suite left out of the plan", drop_suite, "MISSING SUITE:"),
    ("a test that didn't run", lambda f: edit(f, f"{SHARE}.trx", f'testName="{MODELING}.Class2.Fact"', f'testName="{MODELING}.Class2.Unnamed(c)"'), "MISSING:"),
    ("a row that didn't run", lambda f: edit(f, f"{SHARE}.trx", escaped('Rows(x: \U0001F600)" outcome'), 'Unnamed(c)" outcome'), "MISSING:"),
    ("a test no share took", lambda f: edit(f, f"{MODELING}.list.txt", "available:\n", f"available:\n    {MODELING}.New.Fact\n"), "MISSING:"),
    ("a class run by two shares", lambda f: write(f, f"{SHARE}.trx", read(f, f"{FIRST}.trx")), "TWICE:"),
    ("a test run twice in one job", lambda f: edit(f, f"{WHOLE}.trx", escaped('Rows(x: \U0001F600)" outcome'), 'Rows(x: 1)" outcome'), "TWICE:"),
    ("a failure", lambda f: edit(f, f"{SHARE}.trx", 'outcome="Passed"', 'outcome="Failed"'), "FAILED:"),
    ("a process that exited 1", lambda f: edit(f, "summary.txt", f"{SHARE} exit 0", f"{SHARE} exit 1"), "EXIT:"),
    ("a job with no exit line", lambda f: edit(f, "summary.txt", f"{SHARE} exit 0", "nothing"), "EXIT:"),
    ("a crash in the log", lambda f: write(f, f"{SHARE}.log", "The active test run was aborted. Reason: Test host process crashed\n"), "CRASH:"),
    ("a trx that ended early", lambda f: edit(f, f"{SHARE}.trx", 'outcome="Completed"', 'outcome="Failed"'), "INCOMPLETE:"),
    ("a trx cut short", lambda f: write(f, f"{SHARE}.trx", read(f, f"{SHARE}.trx")[:400]), "NO RESULTS:"),
    ("a trx of fewer results than it counts", lambda f: edit(f, f"{SHARE}.trx", 'total="6"', 'total="7"'), "INCOMPLETE:"),
    ("a list that failed", lambda f: edit(f, "summary.txt", f"{MODELING} list exit 0", f"{MODELING} list exit 1"), "NO LIST:"),
    ("an empty list", lambda f: write(f, f"{MODELING}.list.txt", ""), "NO LIST:"),
    ("a test the build doesn't list", lambda f: edit(f, f"{MODELING}.list.txt", f"    {MODELING}.Class1.Fact\n", ""), "NOT LISTED:"),
]


def main():
    wrong = 0
    with tempfile.TemporaryDirectory() as top:
        good = os.path.join(top, "clean")
        os.mkdir(good)
        clean(good)
        notes = os.path.join(top, "changes")
        os.mkdir(notes)
        code, said = judged(good)
        if "NO ACCEPTED LIST:" not in said or code != 1:
            print(f"no accepted list: exit {code}\n{said}")
            wrong += 1
        # the first list, which a run can't be accepted without, as if of a run of nothing
        write(top, "accepted.txt", "")
        code, said = judged(good, "accept")
        if code != 0:
            print(f"accepting the clean run: exit {code}\n{said}")
            wrong += 1
        code, said = judged(good)
        if code != 0 or "CLEAN: " not in said or "NOT CLEAN" in said:
            print(f"the clean run: exit {code}\n{said}")
            wrong += 1
        for what, spoil, reason in SPOILT:
            bad = os.path.join(top, "bad")
            shutil.copytree(good, bad)
            spoil(bad)
            code, said = judged(bad)
            if code != 1 or not any(line.startswith(reason) for line in said.splitlines()) or "NOT CLEAN" not in said:
                print(f"{what}: exit {code}, wanted 1 and \"{reason}\"\n{said}")
                wrong += 1
            shutil.rmtree(bad)
            without(notes, "lane.txt")
        # a change with its reason is clean; a run that isn't built says so
        for what, change, says in (("a change with its reason", lambda f: (lose(f, GONE), note(f, f"gone {MODELING}.Class2.* moved\n")), "accepted: gone"),
                                   ("a run not built", lambda f: edit(f, "summary.txt", "build exit 0", "build exit 0 (not built: --no-build)"), "NOT BUILT (--no-build), CLEAN")):
            bad = os.path.join(top, "bad")
            shutil.copytree(good, bad)
            change(bad)
            code, said = judged(bad)
            if code != 0 or says not in said:
                print(f"{what}: exit {code}, wanted 0 and \"{says}\"\n{said}")
                wrong += 1
            shutil.rmtree(bad)
            without(notes, "lane.txt")
    print(f"the clean run, {len(SPOILT)} spoilt ones and 2 changed ones: {'all judged as they should be' if not wrong else f'{wrong} judged wrongly'}")
    return 1 if wrong else 0


sys.exit(main())
