# Merge tooling

Used to make each unit's branch ready for its pull request, to stack open pull requests so they merge in order, and to
merge a branch into an integration branch with a test gate. Run from Git Bash on Windows, or bash on Linux or macOS;
needs `perl`, `python` (3) and the .NET SDK, and `gh` (GitHub's CLI, signed in) for `pr-unit.sh` and `stack-prs.sh`.
Run each from any folder as `bash <path>/kernel/tools/merge/<script>`: a script finds the repository from its own
place, so the copy run is the one whose checkout it works in (or, for `pr-unit.sh`, whose helpers it uses).

**Working folders.** Worktrees, logs and other run output live outside the repository, in the folder `KERF_WORK`
names; by default `kerf-work` beside the main checkout (for a checkout at `~/src/kerf`, `~/src/kerf-work`), found from
a worktree too. `pr-unit.sh` takes a worktree there by name, and writes its test log there; `stack-prs.sh` and
`stack-suites.sh` use the worktree `wt-stack` there; `../quiet-release.sh` and `modeling/tools/guide-check/run.sh`
write their runs there. A worktree that links `kernel/.deps` to the main checkout's (a junction on Windows, a symbolic
link elsewhere) must have the link removed (`cmd /c rmdir <worktree>\kernel\.deps`, or `rm`) before the worktree is
deleted, or the delete can reach the shared dependencies.

## `pr-unit.sh <worktree> <branch> <prefix> "<title>" <body file> [plan row]`

The owner's workflow from 11 November 2026: a helper's branch is made ready, pushed and its pull request opened; the
owner merges it on GitHub. In the worktree (a folder, absolute or relative to where the script is called, or the name
of one in `KERF_WORK`), which must be on `<branch>` with nothing uncommitted, it:

1. **merges `origin/main` in,** keeping both sides of the docs that are only appended to (`decisions.md`,
   `occt-issues.md`, `state.md`, `performance.md`, `occt-defects.md`, both CHANGELOGs and `decision-map.txt`), main's
   side first, and in a conflicted `kernel/docs/phase*-plan.md` main's rows with the branch's own `[plan row]` (`15U`)
   as on the branch; any other conflict stops it, for resolving by hand and running again;
2. **numbers the branch's decisions** with `renumber.pl`, after the highest on `origin/main` and on every other open
   pull request's branch (`gh pr list`), then `map-placeholders.py <prefix>` and the CHANGELOGs' and
   `occt-defects.md`'s closing references; `<prefix>` is the placeholders' first digits (`298` for 29801 to 29809). It
   prints the placeholders still left in the docs, to check each, and commits the numbering with the new
   `decision-map.d/` file; it stops if `renumber.pl` refuses (a placeholder the history holds, one shared with another
   lane, an Oracle key it can't re-key; below);
3. **runs the suites the change against `origin/main` can affect** (`choose-suites.pl --base origin/main`), in
   Release, building first the projects it names to build, into `KERF_WORK/pr-<worktree>-test.log`, and stops
   (exit 3) if a build or a test fails;
4. **pushes the branch and opens the pull request** with `<title>` and the body file (relative to where the script is
   called), or says the pull request exists.

`NOPR=1` stops after step 3, with nothing pushed; the body file isn't needed then, but if given it must exist. Each
commit it makes ends with a `Co-Authored-By:` line. Exits 1 at the first step that fails, leaving the worktree as it is
(3 for the suites, 4 for the push).

## `map-placeholders.py [--dry-run] [--closing] <prefix>`

Run by `pr-unit.sh` in the worktree, after `renumber.pl`: maps the placeholders starting with `<prefix>` that
`renumber.pl` misses (bare numbers in the CHANGELOGs, the modelling and sketching layers, the kernel's docs and code
comments) by the latest numbering in `decision-map.txt` and `decision-map.d/`. Only on a line that says "decision" and,
in code, only in its comment, as a number in a data table can match a placeholder; it prints `LOOK` for other lines
holding one. It applies the history as `renumber.pl` does: only keys of 5000 or more whose latest mapping is a real
heading in the tree, and not in `decisions.md`, the record, which quotes old placeholders (its lines are printed,
`LOOK`). A key that is also a placeholder heading in the tree is refused (exit 2, naming each, nothing written), and
`pr-unit.sh` stops. `--closing` maps instead the closing references (`occt-defects.md`'s rows, the CHANGELOGs' lines
ending "N).") that `pr-unit.sh` used to map inline from every key with the prefix; `--dry-run` writes nothing.

## `stack-prs.sh <pr:row> ...`

Makes each open pull request's branch contain the one before it (the first contains `origin/main`), so that merged in
that order none conflicts. `<pr>` is a pull request's number (its branch from `gh pr view`) or a branch name on
`origin`; `<row>` its plan row. The docs only appended to keep the earlier side first, the plans the earlier side's
rows with the branch's own row; it stops if a conflict is left, a decision number is doubled, a conflict marker remains
or the branch's own row has changed. It works detached in the worktree `KERF_WORK/wt-stack`, made from `origin/main`
(with `kernel/.deps` linked to the main checkout's) if it isn't there. Dry by default: `PUSH=1` pushes each branch.

## `stack-suites.sh`

Builds `KERF_WORK/wt-stack` (or the worktree `STACK=<folder>` names) and runs every suite in Release: all the test
projects at once by default (about 10 minutes on a quiet machine), or with `SERIAL=1` one after another on 2 threads
each (about 40 minutes), for when helpers share the machine. It prints each suite's counts and the number of test
projects in the solution (10).

## `resolve-append.py <files...>`

Resolves merge conflicts in the given append-only files by keeping both sides, the merged-in (earlier) side first,
then this branch's, as `stack-prs.sh` does, and stages each file it resolves. A file whose conflict isn't plain blocks
of text is left alone. It doesn't judge what a file holds: give it append-only files alone. Re-sort the public API's
record after it.

## `merge-unit.sh [--no-gate | --all] <branch> "<title>"`

Merges `<branch>` into the branch checked out in the repository that holds this script, then:

1. **Refuses to start** if a merge is in progress, the tree is dirty, or there are untracked files (exit 4). Helpers
   have twice left stray files in the main checkout; this stops them being committed.
2. **Resolves conflicts that are always "keep both sides":**
   - appended sections of `docs/decisions.md`, `docs/occt-issues.md`, `CHANGELOG.md` and `docs/port-status.md`;
   - `*.csproj` conflicts where every conflicting line is an `<EmbeddedResource>` or `<None>` item or a comment (units append
     their native recordings at the same place);
   - `tests/Kerf.Kernel.DrawLite/DrawBuiltins.cs` conflicts where every conflicting line is an `X.Register(theInterpreter);`
     call or a comment.

   Any other conflict stops the merge (exit 2) and leaves it for you to resolve by hand.
3. **Runs `renumber.pl`** to turn the unit's placeholder decision numbers into real ones. If it refuses (below), the merge
   stops, uncommitted (exit 2).
4. **Runs the test suites the change can affect** (`choose-suites.pl`, below), in Release, and commits only if
   everything passes (exit 3 and the merge left uncommitted otherwise). The change is everything since the last merge
   this gate tested, so a merge committed with `--no-gate`, or a commit made on the branch directly, counts too. It
   prints the choice and ends with `Suites run:`, naming them. With `--all`, or when the choice says so, it runs
   `dotnet test Kerf.slnx -c Release` (the kernel and the modeling layer), as it did before unit 15J. The failing
   tests' names are printed. The whole test output is kept in `.git/merge-unit-test.log`, with the failures' messages.

**A release always runs every suite:** the release branch's merge (decision 2086's process, `release/x.y.z`) runs them
all, whatever the change since the last merge: the script takes `--all` for a branch named `release/…` by itself.

Every suite together takes about six minutes on an idle machine, plus the build (decision 2085: 345 to 368 s, from 1,246 s before
unit 14H), longer when helpers share the machine. The longest project bounds it: Kerf.Modeling.Tests (about 6 minutes),
then DrawLite (5.5), DataExchange and ModelingAlgorithms (4 to 5). DrawLite's corpus cases are rows of shard classes over
one shared scan and one run of each case (decision 2082), so a corpus test that grows wants more shards (its
`CorpusPlan`'s count and a line each in `CorpusShards.cs`, about 30 s of case time a shard), not a class of its own.
Merge units one
at a time, each as its own command, and check the exit code directly: a pipe through `grep` hides it.

If a gate fails for a reason outside the unit, fix it in the working tree (the merge is still staged), rerun the
failing project's tests, and commit the merge with a message that says what was fixed.

**Two units at once.** When both units of a step are ready, merge the first with `--no-gate` (it is resolved,
renumbered and built in Release, then committed untested) and the second without: its gate tests both. If that gate
fails, the failure may be either unit's; the log says which tests.

## `choose-suites.pl [--rev <commit>] [--base <commit>] [--explain]`

Chooses the suites a change can affect (unit 15J, decision 2118), and prints each changed path with why it counts,
then the choice: `ALL`, `TEST <project> <filter or ->`, `BUILD <project>` (in the solution, not a test, and built by
no chosen test), `DEP <project>` (what those build on, listed so it's built in Release too: MSBuild builds a reference
outside the solution being built in Debug) or `NONE`. With no `--rev` the change is the working tree and index against
`--base` (`HEAD` by default), as in the gate; with `--rev` it is a commit against its first parent, to replay a merge;
`--explain` adds, for each test suite not chosen, what it builds on, checked to hold none of the changed projects.

The project graph is read from the `.csproj` files and every `Directory.Build.props` above them, at both ends of the
change: each project's references (with `$(KerfModelingRoot)`, `$(KerfKernelRoot)` and `$(MSBuildThisFileDirectory)`
resolved; an unknown property runs everything) and the files it takes from outside its folder (`Compile`,
`EmbeddedResource`, and `None` or `Content` copied to the output, such as `kernel/tests/Shared`'s and the PaveFiller
recordings the oracle shares). A changed path is then, in this order:

- **everything** if nothing can place it: a `Directory.Build.props` or `.targets`, a solution, `.editorconfig`,
  `.gitattributes`, `nuget.config`, `global.json`, `occt-version.json`, `kernel/.deps`, or the analyzers
  (`kernel/src/Kerf.Analyzers`, which every kernel project runs), or any path no rule below takes;
- **the CI's workflow and its scripts** (`.github/`, unit 19B): nothing, as GitHub runs them on the pull request;
- **the public API's record** (`kernel/docs/api/public-api.txt`, `modeling/docs/public-api.txt`): its suite's
  `PublicApiBaselineTests` alone, unless the suite runs whole anyway;
- **an input of the projects** whose folder holds it (the deepest) or that name it as an item; a changed `.csproj` also
  runs `ProjectGraphTests`, the rule below;
- **a document** (`*.md`, any `docs/` folder, the licences and notices, `.gitignore`) that no project names: nothing;
- **a tool or benchmark** no project builds (`kernel/tools`, `kernel/benchmarks`, `modeling/tests/reference`): the
  benchmarks' build. A tool or benchmark a test project builds on is an input like any other: `stepgen` is
  DataExchange's tests', `Kerf.UserCases` Kerf.Modeling.Tests'.

Every test project that builds on a changed project, directly or through others, runs whole; the rest of the solution
that does builds. A project outside `Kerf.slnx` (`kerf-rename`, `Kerf.Modeling.Packaging.Tests`) is never run, as
before. Choosing takes a few seconds.

**The rule:** no project under `kernel/src` or `kernel/tests` builds on Kerf.Modeling, directly or through another
project, so a change to the modelling layer alone runs none of the kernel's suites. `ProjectGraphTests` in
Kerf.Kernel.PublicApi.Tests checks it, and the script stops (exit 5, the gate exit 3) if a change breaks it.

## `full-run.sh [--shares <suite>=<n>] [--only <suite>] [--no-build] [--jobs <n>] [--threads <n>] <out folder>`

Every test of `Kerf.slnx`, for a release or an integration branch: builds in Release with warnings as errors, runs the
test projects four at once on 4 threads each, and judges the run. **Exit 0, and `CLEAN` in `verdict.txt`, mean that every
test the build holds ran once or was skipped, that none failed, and that no test was lost or newly skipped since the last
accepted run without a reason written down**; the verdict names each skipped test and the commit. Anything else is a run to look at. The out folder must be new or empty,
so that an earlier run's results are never taken for this one's.

- **Shares.** A long suite runs as several processes (Kerf.Modeling.Tests 4, ModelingAlgorithms 2; `--shares` changes
  it), each with a generated `.runsettings` holding a filter by class. The last share takes every class the others don't
  name, so a new test class runs without anything being listed. They are balanced by `test-times.tsv`, the seconds each
  class took; an out-of-date file makes the shares uneven, never incomplete.
- **The longest first.** Jobs start in the order of their expected length, and in each process so do the test classes
  (`kernel/tests/Shared/LongestFirst.cs`, through `KERF_TEST_TIMES`).
- **The judge**, `full-run.py check`, holds the results to the tests the build lists (`dotnet test --list-tests`) and the
  suites to `Kerf.slnx`. It fails a build that failed or didn't end, a run cut off, a suite or share that is missing, was
  never run, exited with an error or has no whole results file, a crashed test host (also one that dies as it ends, after
  its results are written: `kernel/tests/Shared/HostEnd.cs` marks each process's end), a test missing, run twice, in two
  shares or not listed, and any failure. `python kernel/tools/merge/full-run-check.py` tests it: a clean run made up for the
  purpose, and the same run spoilt in 53 ways, with what may be accepted and `full-run.sh` itself. Run it after changing the judge.
- **The accepted tests.** `accepted-tests.txt` has the record of every test method in the last accepted full run: how many of
  its rows passed and were skipped (`7+0`), and a digest of which. Any difference but a new test is a `CHANGED:` line in
  the verdict, and makes the run not clean until a note in `changed-tests.d/<lane>.txt` states exactly that difference.
  Look at each line, then copy it into the note without `CHANGED: ` and add the reason:
  `<suite>/<class>.<method> <old record> <new record> <reason>`. The new record of a test no longer there is `gone`, or
  `moved:<suite>/<class>.<method>`, a new test with the same record. There are no wildcards, and a note that doesn't hold is
  itself a problem. Two lanes that change the same theory each note their own new record, and neither is the merged one:
  after merging, make the two notes into one, from the line the judge then prints. The verdict also counts and names the
  tests new since the accepted run, so that one lost in a merge can be missed there before the next accept. A suite new to the solution, or gone from it, is a line too (`<suite>/ none suite`).
- **To renew the list**, after every full run of the integration branch, whoever accepts the run runs
  `python kernel/tools/merge/full-run.py accept <out folder>`, and commits the new list and the notes' removal. It takes only
  a clean run of everything that built the commit now checked out, with nothing uncommitted then or now. Never edit the
  list by hand; if a merge conflicts in it, keep the integration branch's.
- **`--no-build`** runs the binaries there, and the verdict says `NOT BUILT`. It is not clean unless `full-run.sh` itself
  built them, from this commit with these uncommitted changes, and nothing has touched them since.
- **`--only <suite>`** (repeatable) runs and judges some suites; the verdict then says `PARTIAL RUN`.
- **`KERF_SLOT=<file>`**: a script with a function `slot`, called before each build and test process, to wait for room on a
  shared machine.
- **`python kernel/tools/merge/full-run.py compare <A> <B>`** compares two runs' tests and outcomes (either may be in
  shares or not): each test only in one, each whose outcome differs, each run twice. Exit 1 if there is any.
- **`python kernel/tools/merge/full-run.py times <out folder>`** writes `test-times.tsv` from a run: after a full run on a
  quiet machine when tests have been added or the shares' lengths have drifted apart (`summary.txt` has them).

Tests that only time things are skipped here, and say so; **before a release run them with `kernel/tools/timing-tests.sh`**
on a quiet machine (`kernel/docs/benchmarks/README.md`).

## Change fragments (from 0.7.0; decision 2479)

Every branch used to append its decisions to `kernel/docs/decisions.md`, its CHANGELOG lines under `## Unreleased`
and its numbering to `decision-map.txt`, all at the same place, so nearly every pair of pull requests conflicted. Now
a unit writes:

- its decisions in `kernel/docs/decisions.d/<unit>.md` (for example `17a.md`), headed as in `decisions.md`
  (`## Phase 17: unit 17A, ...`), with placeholder numbers;
- its CHANGELOG lines in `<package>/changelog.d/<unit>.md` (`kernel/`, `modeling/` or `sketching/`), as they would
  read under `## Unreleased`.

When its pull request is opened, `renumber.pl` gives the placeholders their numbers, after the highest in
`decisions.md`, every fragment and every other open pull request, and records the numbering in
`decision-map.d/<first number>.txt`. Nothing shared is appended to, so branches touching different code merge without
conflicts. A release runs `gather-fragments.pl`, below, to fold the fragments into the shared files.

## `renumber.pl [--dry-run] [--literals-checked] <repo> [floor]`

Helpers number their decisions with placeholders of 5000 or more (one range per unit, e.g. 8201…). Real numbers passed 1000 in phase 7, so the threshold was raised from 1000 to 5000. This script gives
every placeholder heading in `docs/decisions.md` and then in the fragments in `docs/decisions.d/` (by name) the next
real number in that order, and rewrites every reference to them ("decision 926", "decisions 924, 925 and 928–930")
in the kernel's `docs`, `src`, `tests`, `tools`, `samples`, `benchmarks` and `changelog.d`, the modelling layer's and
the sketching package's `docs`, `src`, `tests` and `changelog.d`, and the READMEs (`.md .cs .csproj .props .targets
.ps1 .py .cpp .sh .sed`, and `.txt` under `tests`, the Oracle's snapshots). A placeholder is only a heading `N. ` with
N of 5000 or more; nothing else makes a number one.

**Pick a placeholder range the history doesn't hold.** Its keys run from 4001 to 39003 with gaps (`grep '^N '
decision-map.txt` finds a number; 39004 and up are all free). The script refuses (exit 2, naming each, writing
nothing) when:

- a placeholder heading is also a key in the history: a citation of it from a tree without its heading would silently
  become the old decision (R1's 5001–5006 were keys, to 0.10.0's 2989–2994, and spline-bends' 6101–6104, to
  617–620: they were moved to 55001–55006 and 56101–56105 on 8 December);
- a number is headed twice: one placeholder in two lanes' fragments (bottle's and R1's 5001–5003 on 8 December), or a
  real number doubled. The old script gave the second lane the first lane's numbers;
- an Oracle known difference (listed by the hash of its words, decision 2994) names a renumbered decision in its comment,
  but the comment's words don't hash to its key, so it can't be re-keyed: re-key it by hand from a `KERF_KNOWN_WRITE=1` run;
- a string literal in a file of known differences names a renumbered decision that no re-keyed difference names: its
  text may be hashed; check it, then run again with `--literals-checked`.

**The Oracle's known differences are re-keyed.** Each is listed as `["<16 hex>"] = cause` under a comment holding its
words; when those words (the comment's lines, or its last few, joined by single spaces) hash to the key and name a
renumbered decision, the script writes the new number into the comment and the new words' hash as the key. On the
0.10.0 tree before d4af7451b (its 77 keys hashing the words with the placeholder 32710 where 2763 stands now) it
gives exactly that commit's keys and comments; the release had re-keyed them by hand after three Oracle tests failed.

**`--dry-run`** (`-n`) prints the numbering in the order given, with where each placeholder is, the Oracle keys it
would change and the files it would rewrite, and writes nothing (no `decision-map.d` file either); it exits 2 on
anything it would refuse. Run it before a release's or a pull request's renumbering. Either way it prints `LEFT` for
each reference to a number of 5000 or more that it leaves: a placeholder of a lane not in the tree, or a typo.

## `decision-map.txt` and `decision-map.d/`

Every mapping applied so far (`placeholder real`): `decision-map.txt`, then `decision-map.d/*.txt` in the order of
their names (each named after the first number it gave), latest last. Placeholders are reused across units, so a key
is ambiguous; the history is applied only to stale citations of decisions already numbered: a reference to a number of
5000 or more that is no placeholder heading in the tree, and whose latest mapping is a real heading in it (a unit
citing a decision renumbered before it merged). Keys below 5000 (4001 to 4809, placeholders under the former threshold)
are never applied, so a real number is never rewritten through the history, and `decisions.md` itself, which quotes
old placeholders as history, is renumbered only by the tree's own placeholders. `renumber.pl` writes a new file in
`decision-map.d/` each time; commit it with the branch.

## `gather-fragments.pl <repository root>`

For a release: appends the decision fragments to `decisions.md` in order of their first number, the numbering
fragments to `decision-map.txt`, and each package's CHANGELOG fragments at the top of its `## Unreleased` section, then
deletes the fragments. It refuses a decision fragment that still holds a placeholder. A release that numbers the lanes'
placeholders itself (as 0.10.0 did) runs `perl kernel/tools/merge/renumber.pl --dry-run kernel` first, and settles
what it refuses (a lane's range the history holds, two lanes sharing a range, an Oracle key it can't re-key) before
the real run; then `gather-fragments.pl`.
