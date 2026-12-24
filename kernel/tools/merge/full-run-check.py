"""Shows that the judge of a full run (full-run.py check) still fails a bad one: `python full-run-check.py`.

In a temporary folder, makes a small repository with these scripts in it and a clean run of every suite, accepts that run,
checks that it is judged clean, then spoils a copy in each way a run can go wrong and checks that each is refused, and for
its own reason. Then what may be accepted, and full-run.sh itself with a `dotnet` that does nothing. Under a minute; run it
after changing full-run.py or full-run.sh. Needs git and bash.
"""
import os
import re
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
MODELING = "Kerf.Modeling.Tests"
SHARED = 4
REPO = os.path.join(tempfile.mkdtemp(prefix="kerf-full-run-"), "repo")
MERGE = os.path.join(REPO, "kernel", "tools", "merge")
NOTE = os.path.join(MERGE, "changed-tests.d", "lane.txt")


def suites():
    text = open(os.path.join(HERE, "..", "..", "..", "Kerf.slnx"), encoding="utf-8-sig").read()
    return [p.split("/")[-1].removesuffix(".csproj") for p in text.split('"') if p.endswith(".Tests.csproj")]


def method(cls, name):
    """The method's own name; a test may be shown under another."""
    return name.removeprefix(cls + ".").split("(")[0] if name.startswith(cls) else "Spoken"


def escaped(name):
    """As VSTest writes a character past U+FFFF in a trx."""
    return name.replace("\U0001F600", r"\ud83d\ude00")


def trx(tests, outcome="Completed"):
    ids = {t: str(i) for i, (_, t, _) in enumerate(tests)}
    rows = "".join(f'<UnitTestResult testId="{ids[t]}" testName="{escaped(t)}" outcome="{o}" duration="00:00:01" />' for _, t, o in tests)
    units = "".join(f'<UnitTest id="{ids[t]}" name="{t}"><TestMethod className="{c}" name="{method(c, t)}" /></UnitTest>' for c, t, _ in tests)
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
    summary, jobs = [f"at {head()}, 0 changed", "build exit 0"], []
    for suite in suites():
        n = SHARED if suite == MODELING else 1
        names = []
        for k in range(1, n + 1):
            job = suite if n == 1 else f"{suite}.{k}of{n}"
            cls = f"{suite}.Class{k}"
            # a fact, a theory of two named rows, one skipped, and a theory whose rows the list can't name
            tests = [(cls, f"{cls}.Fact", "Passed"), (cls, f"{cls}.Rows(x: 1)", "Passed"), (cls, f"{cls}.Rows(x: \U0001F600)", "Passed"),
                     (cls, f"{cls}.Skipped", "NotExecuted"), (cls, f"{cls}.Unnamed(a)", "Passed"), (cls, f"{cls}.Unnamed(b)", "Passed"), (cls, f"{cls}.Part(x: 1)", "Passed"), (cls, f"{cls}.Part(x: 2)", "NotExecuted")]
            names += [t for _, t, _ in tests[:4] + tests[6:]] + [f"{cls}.Unnamed"]
            write(folder, f"{job}.trx", trx(tests))
            write(folder, f"{job}.log", "Passed!\n")
            write(folder, f"{job}.host", "started\nended 0\n")
            jobs.append(f"{job}\t{suite}\tproject\t{k}/{n}\t1")
            summary.append(f"{job} exit 0 from 1s to 2s Passed!")
        summary.append(f"{suite} list exit 0")
        write(folder, f"{suite}.list.txt", "The following Tests are available:\n" + "".join(f"    {t}\n" for t in names))
    write(folder, "jobs.tsv", "\n".join(jobs) + "\n")
    write(folder, "summary.txt", "\n".join(summary + ["DONE at 3s"]) + "\n")


def run(*command, **more):
    r = subprocess.run(command, capture_output=True, text=True, encoding="utf-8", **more)
    return r.returncode, r.stdout + r.stderr


def judged(folder, act="check"):
    return run(sys.executable, "-B", os.path.join(MERGE, "full-run.py"), act, folder)


def git(*args):
    code, said = run("git", "-C", REPO, "-c", "user.name=Kerf", "-c", "user.email=kerf@example.invalid", "-c", "core.autocrlf=false", *args)
    assert code == 0, said
    return said


def head():
    return git("rev-parse", "HEAD").strip()


def commit():
    git("add", "-A")
    git("commit", "-q", "--allow-empty", "-m", "x")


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


def lose(folder, *tests):
    """Tests gone from the source: neither listed nor run."""
    for test in tests:
        listed = read(folder, f"{MODELING}.list.txt")
        write(folder, f"{MODELING}.list.txt", listed.replace(f"    {test}\n", ""))
        text = read(folder, f"{SHARE}.trx")
        row = next(r for r in text.split("<UnitTestResult")[1:] if f'testName="{escaped(test)}"' in r).split("/>")[0]
        count = int(re.search(r'total="(\d+)"', text)[1])
        write(folder, f"{SHARE}.trx", text.replace(f"<UnitTestResult{row}/>", "").replace(f'total="{count}"', f'total="{count - 1}"'))


def outcome(folder, test, now):
    text = read(folder, f"{SHARE}.trx")
    write(folder, f"{SHARE}.trx", re.sub(rf'(testName="{re.escape(test)}" outcome=)"\w+"', rf'\1"{now}"', text))


def rename(folder, old, new):
    """A method under another name, its rows as they were."""
    for name in (f"{MODELING}.list.txt", f"{SHARE}.trx"):
        text = re.sub(rf"\b{old}\b", new, read(folder, name))
        (cls, was), (_, now) = old.split("."), new.split(".")
        write(folder, name, text.replace(f'{cls}" name="{was}"', f'{cls}" name="{now}"'))


def move_class(folder):
    for name in (f"{MODELING}.list.txt", f"{SHARE}.trx"):
        write(folder, name, read(folder, name).replace("Class2", "Class9"))


def split(folder):
    """Two classes of a suite go to another namespace, as when a project is split, each with a method of the same name."""
    for name in (f"{MODELING}.list.txt", f"{SHARE}.trx", f"{FIRST}.trx"):
        write(folder, name, re.sub(rf"{re.escape(MODELING)}\.Class([12])\b", rf"{MODELING}.Split.Class\1", read(folder, name)))


def note(*lines):
    os.makedirs(os.path.dirname(NOTE), exist_ok=True)
    write(os.path.dirname(NOTE), os.path.basename(NOTE), "".join(f"{line}\n" for line in lines))


def said_changed(folder):
    """The lines the judge prints for a note, each as it stands."""
    return [line.removeprefix("CHANGED: ") for line in judged(folder)[1].splitlines() if line.startswith("CHANGED: ")]


def noted(folder, wrong=lambda line: line):
    """A note of each change the judge prints, with a reason, made wrong by a function."""
    note(*[wrong(line) + " for a reason" for line in said_changed(folder)])


def unlisted_suite(_):
    text = read(MERGE, "accepted-tests.txt")
    start = text.index(f"== {MODELING}\n")
    write(MERGE, "accepted-tests.txt", text[:start] + text[text.index("\n== ", start) + 1:])


def lost_suite(_):
    """A suite the solution no longer has."""
    text = read(REPO, "Kerf.slnx")
    write(REPO, "Kerf.slnx", re.sub(rf'<Project Path="[^"]*/{re.escape(WHOLE)}\.csproj"[^>]*>', "", text))


GONE = f"{MODELING}.Class2.Fact"
ROWS = f"{MODELING}.Class2.Rows"
PART = f"{MODELING}.Class2.Part"
KEY = f"{MODELING}/{MODELING}.Class2"
def record(name):
    """The accepted record of a method of the share that is spoilt."""
    text = read(MERGE, "accepted-tests.txt")
    return re.search(rf"^{name} (\S+)$", text[text.index(f"= {MODELING}.Class2\n"):], re.M)[1]


SPOILT = [
    ("a test gone from the source", lambda f: lose(f, GONE), f"CHANGED: {KEY}.Fact 1+0 gone"),
    ("a class moved with no note", move_class, f"CHANGED: {KEY}.Fact 1+0 moved:"),
    ("a row gone from a theory", lambda f: lose(f, f"{ROWS}(x: 1)"), f"CHANGED: {KEY}.Rows "),
    ("a row gone that the list can't name", lambda f: lose(f, f"{MODELING}.Class2.Unnamed(a)"), f"CHANGED: {KEY}.Unnamed "),
    ("a test newly skipped", lambda f: outcome(f, GONE, "NotExecuted"), f"CHANGED: {KEY}.Fact 1+0 0+1"),
    ("another row skipped instead", lambda f: (outcome(f, f"{PART}(x: 1)", "NotExecuted"), outcome(f, f"{PART}(x: 2)", "Passed")), f"CHANGED: {KEY}.Part 1+1:"),
    ("a row gone behind a note of another skipped", lambda f: (outcome(f, f"{ROWS}(x: 1)", "NotExecuted"), noted(f), lose(f, f"{ROWS}(x: \U0001F600)")), f"CHANGED: {KEY}.Rows "),
    ("a note of one row gone, and two are", lambda f: (lose(f, f"{ROWS}(x: 1)"), noted(f), lose(f, f"{ROWS}(x: \U0001F600)")), f"CHANGED: {KEY}.Rows "),
    ("a note of a whole class", lambda f: (lose(f, GONE), note(f"{KEY}.* 1+0 gone moved")), f"CHANGED: {KEY}.Fact 1+0 gone"),
    ("a note of another old record", lambda f: (lose(f, GONE), noted(f, lambda s: s.replace("1+0", "2+0"))), f"CHANGED: {KEY}.Fact 1+0 gone"),
    ("a note of another change", lambda f: (lose(f, GONE), noted(f, lambda s: s.replace("gone", "0+1"))), f"CHANGED: {KEY}.Fact 1+0 gone"),
    ("a note with no reason", lambda f: (lose(f, GONE), note(*said_changed(f))), "NOTE: lane.txt: not a test"),
    ("two notes of one test", lambda f: (lose(f, GONE), noted(f), note(*2 * [f"{KEY}.Fact 1+0 gone moved"])), "NOTE: lane.txt: a second note"),
    ("a note of nothing", lambda f: note(f"{KEY}.Fact 1+0 gone moved"), "NOTE:"),
    ("a note of a suite there isn't", lambda f: note("Nothing.Tests/A.B 1+0 gone moved"), "NOTE:"),
    ("a test moved where there is none", lambda f: (lose(f, GONE), note(f"{KEY}.Fact 1+0 moved:{KEY}.Elsewhere moved")), f"CHANGED: {KEY}.Fact 1+0 gone"),
    ("a test moved to one there before", lambda f: (lose(f, GONE), note(f"{KEY}.Fact 1+0 moved:{MODELING}/{MODELING}.Class1.Fact moved")), f"CHANGED: {KEY}.Fact 1+0 gone"),
    ("a theory that lost a row as it moved", lambda f: (lose(f, f"{ROWS}(x: 1)"), rename(f, "Class2.Rows", "Class2.Moved"),
     note(f"{KEY}.Rows {record('Rows')} moved:{KEY}.Moved moved")), f"CHANGED: {KEY}.Rows "),
    ("a moved test's new place gone too", lambda f: (rename(f, "Class2.Fact", "Class2.Moved"), note(f"{KEY}.Fact 1+0 moved:{KEY}.Moved moved"), lose(f, f"{MODELING}.Class2.Moved")), f"CHANGED: {KEY}.Fact 1+0 gone"),
    ("a suite the accepted list hasn't", unlisted_suite, f"CHANGED: {MODELING}/ none suite"),
    ("a suite the solution has lost", lost_suite, f"CHANGED: {WHOLE}/ suite gone"),
    ("an empty accepted list", lambda f: write(MERGE, "accepted-tests.txt", ""), f"CHANGED: {MODELING}/ none suite"),
    ("no accepted list", lambda f: without(MERGE, "accepted-tests.txt"), "NO ACCEPTED LIST:"),
    ("an accepted list that can't be read", lambda f: write(MERGE, "accepted-tests.txt", "= a\nspoken name 1+0\n"), "NOT CLEAN: the judge itself failed"),
    ("two builds, the first failed", lambda f: edit(f, "summary.txt", "build exit 0", "build exit 1\nbuild exit 0"), "BUILD:"),
    ("nothing to say what was run", lambda f: edit(f, "summary.txt", "at ", "fatal: "), "COMMIT:"),
    ("a helper that failed", lambda f: edit(f, "summary.txt", "build exit 0", "build exit 0\nhelper built exit 1"), "HELPER:"),
    ("--no-build and nothing said of the binaries", lambda f: edit(f, "summary.txt", "build exit 0", "build exit 0 (not built: --no-build)"), "STALE:"),
    ("a process that died as it ended", lambda f: write(f, f"{SHARE}.host", "started\n"), "CRASH:"),
    ("a process that ended with a code", lambda f: write(f, f"{SHARE}.host", "started\nended 3\n"), "CRASH:"),
    ("a process that left no mark", lambda f: without(f, f"{SHARE}.host"), "CRASH:"),
    ("stale binaries", lambda f: edit(f, "summary.txt", "build exit 0", "build exit 0 (not built: --no-build)\nSTALE: old\nhelper unbuilt exit 1"), "STALE: old"),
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
    ("a trx of fewer results than it counts", lambda f: edit(f, f"{SHARE}.trx", 'total="8"', 'total="9"'), "INCOMPLETE:"),
    ("a list that failed", lambda f: edit(f, "summary.txt", f"{MODELING} list exit 0", f"{MODELING} list exit 1"), "NO LIST:"),
    ("an empty list", lambda f: write(f, f"{MODELING}.list.txt", ""), "NO LIST:"),
    ("a test the build doesn't list", lambda f: edit(f, f"{MODELING}.list.txt", f"    {MODELING}.Class1.Fact\n", ""), "NOT LISTED:"),
]


CHANGED = [
    ("each change with its note", lambda f: (lose(f, GONE), outcome(f, f"{ROWS}(x: 1)", "NotExecuted"), noted(f)), "accepted: "),
    ("a class moved, as the judge puts it", lambda f: (move_class(f), noted(f)), f"moved:{MODELING}/{MODELING}.Class9.Rows"),
    ("a project split, as the judge puts it", lambda f: (split(f), noted(f)), f"accepted: {KEY}.Fact 1+0 moved:{MODELING}/{MODELING}.Split.Class2.Fact"),
    ("a test moved under another name", lambda f: (rename(f, "Class2.Rows", "Class2.Moved"), note(f"{KEY}.Rows {record('Rows')} moved:{KEY}.Moved moved")), f"moved:{KEY}.Moved"),
    ("a new test, named", lambda f: (rename(f, "Class2.Fact", "Class2.New"), note(f"{KEY}.Fact 1+0 gone no longer true")), f"  new: {KEY}: New"),
    ("a new test, counted", lambda f: (rename(f, "Class2.Fact", "Class2.New"), note(f"{KEY}.Fact 1+0 gone no longer true")), "new since the accepted run: 1 tests"),
    ("a moved test, not a new one", lambda f: (move_class(f), noted(f)), "new since the accepted run: 0 tests"),
    ("a run not built, of these sources", lambda f: edit(f, "summary.txt", "build exit 0", "build exit 0 (not built: --no-build)\nhelper unbuilt exit 0"), "NOT BUILT (--no-build), CLEAN"),
]

REFUSED = [
    ("uncommitted files in the run", lambda f: edit(f, "summary.txt", ", 0 changed", ", 57 changed")),
    ("another commit's run", lambda f: edit(f, "summary.txt", f"at {head()}", "at " + 40 * "d")),
    ("uncommitted files now", lambda f: write(REPO, "new.txt", "x")),
    ("a run not built", CHANGED[-1][1]),
    ("a run not clean", lambda f: lose(f, GONE)),
]


def script(folder, dotnet):
    """full-run.sh itself on the smallest suite, with --no-build."""
    env = {**os.environ, "PATH": dotnet + os.pathsep + os.environ["PATH"]}
    env.pop("KERF_SLOT", None)
    bash = shutil.which("bash")
    return run(bash, os.path.join(MERGE, "full-run.sh").replace(os.sep, "/"), "--no-build", "--only", "Sketching", folder.replace(os.sep, "/"), env=env)


def main():
    wrong = 0

    def expect(what, got, code, says, never=None):
        nonlocal wrong
        if got[0] != code or not any(line.startswith(says) or (code == 0 and says in line) for line in got[1].splitlines()) \
           or (code and "NOT CLEAN" not in got[1] and "not accepted" not in got[1]) or (never and never in got[1]):
            print(f"{what}: exit {got[0]}, wanted {code} and \"{says}\"\n{got[1][-3000:]}")
            wrong += 1

    top = os.path.dirname(REPO)
    good, bad = os.path.join(top, "clean"), os.path.join(top, "bad")
    try:
        os.makedirs(MERGE)
        for name in ("full-run.py", "full-run.sh", "test-times.tsv"):
            shutil.copy(os.path.join(HERE, name), MERGE)
        shutil.copy(os.path.join(HERE, "..", "..", "..", "Kerf.slnx"), REPO)
        write(REPO, ".gitignore", "bin/\n")
        write(MERGE, "accepted-tests.txt", "")
        git("init", "-q")
        commit()

        def fresh():
            """A clean run of HEAD in place of the last, and the checkout as committed."""
            git("reset", "-q", "--hard")
            git("clean", "-qfd")
            for folder in (good, bad):
                shutil.rmtree(folder, ignore_errors=True)
            os.mkdir(good)
            clean(good)
            shutil.copytree(good, bad)

        # the first list: every suite is a change, noted
        fresh()
        noted(good)
        commit()
        fresh()
        expect("accepting the first run", judged(good, "accept"), 0, "accepted ")
        if os.path.exists(NOTE) or not os.path.getsize(os.path.join(MERGE, "accepted-tests.txt")):
            print("accepting left the notes, or no list")
            wrong += 1
        commit()
        fresh()
        expect("the clean run", judged(good), 0, "CLEAN: ")
        for what, spoil, reason in SPOILT:
            fresh()
            spoil(bad)
            expect(what, judged(bad), 1, reason)
        for what, change, says in CHANGED:
            fresh()
            change(bad)
            expect(what, judged(bad), 0, says)
        for what, change in REFUSED:
            fresh()
            change(bad)
            expect(f"accepting {what}", judged(bad, "accept"), 1, "not accepted")
        # a test shown under a name with spaces: accepted, and the next run judged by that list
        fresh()
        edit(bad, f"{SHARE}.trx", f'testName="{GONE}"', 'testName="a spoken name"')
        text = read(bad, f"{SHARE}.trx")
        write(bad, f"{SHARE}.trx", text.replace(f'name="{GONE}"><TestMethod className="{MODELING}.Class2" name="Fact"', f'name="a spoken name"><TestMethod className="{MODELING}.Class2" name="Spoken"'))
        edit(bad, f"{MODELING}.list.txt", f"    {GONE}\n", "    a spoken name\n")
        noted(bad)
        commit()
        edit(bad, "summary.txt", re.search("at .{40}", read(bad, "summary.txt"))[0], f"at {head()}")
        expect("accepting a spoken name", judged(bad, "accept"), 0, "accepted ")
        expect("the next run of it", judged(bad), 0, "CLEAN: ")

        # full-run.sh and its helpers: binaries of these sources, of others, and a note of them cut short
        shim = os.path.join(top, "shim")
        os.mkdir(shim)
        write(shim, "dotnet", "#!/bin/bash\nexit 0\n")
        os.chmod(os.path.join(shim, "dotnet"), 0o755)
        fresh()
        project = re.search(rf'"([^"]*)/{re.escape(WHOLE)}\.csproj"', read(REPO, "Kerf.slnx"))[1]
        made = os.path.join(REPO, project, "bin", "Release")
        os.makedirs(made)
        write(made, "Kerf.dll", "x")
        for act in ("begin", "built"):
            code, said = judged(good, act)
            assert code == 0, said
        expect("these sources' binaries", script(os.path.join(top, "s1"), shim), 1, "NO RESULTS:", never="STALE:")
        write(REPO, "new.cs", "x")
        expect("other sources' binaries", script(os.path.join(top, "s2"), shim), 1, "HELPER: full-run.py unbuilt exit 1")
        write(REPO, ".git/kerf-full-run-build.json", '{"sources": [')
        expect("a stamp cut short", script(os.path.join(top, "s3"), shim), 1, "HELPER: full-run.py unbuilt exit 1")
    finally:
        def writable(act, path, _):  # git's own files are read-only on Windows
            os.chmod(path, 0o700)
            act(path)
        shutil.rmtree(top, onerror=writable)
    tried = f"the clean run, {len(SPOILT)} spoilt, {len(CHANGED)} changed with notes, {len(REFUSED) + 3} to accept and 3 of full-run.sh"
    print(f"{tried}: {'all judged as they should be' if not wrong else f'{wrong} judged wrongly'}")
    return 1 if wrong else 0


sys.exit(main())
