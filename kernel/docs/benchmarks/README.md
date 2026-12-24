# Benchmark runs

Each run of the rig (`kernel/tools/bench.ps1`) is named after its date and commit, `<date>-<commit>`:

- `<run>.md`, the report, and `<run>.tsv`, every figure, which `bench.ps1 -Compare` reads;
  [performance.md](../performance.md) has how to read them and says which run to compare with now;
- `<run>.corpus.txt`, from 0.8.0's run on: the status of every case of the full Draw-lite corpus on the same commit,
  one line each (`group/grid/case: STATUS`), from `kernel/tools/quiet-release.sh` in the same quiet window.

`releases.txt` names each release's run, oldest first. `kernel/tools/perf-summary.py` shows them side by side, and
`kernel/tools/quiet-release.sh` compares a new run with the last, its bench and its corpus (decision 2565). A release
adds its line, its run's three files and its row in `performance.md`.

Two runs have a `.tsv` alone, kept from outside the repository: `2026-11-13-d0e4d369b` (0.5.1's run) and
`2026-11-13-99995ecd4` (the pull requests' tip on 13 November, before #52), both quiet, which decision 2463
compares with.

## `kernel/tools/quiet-release.sh [--no-bench] [--only <file>] [--against <run>] [--corpus-baseline <file>] [label]`

For a release, on a quiet machine (no helpers, nothing else building): the full Draw-lite corpus
(`KERF_CORPUS_FULL=1`) and the full bench on the checkout that holds the script, compared with the last release's
run. About 25 minutes: the corpus about 9, the bench about 15. Needs bash, the .NET SDK and PowerShell (`powershell`,
or `pwsh`), and OCCT's source and test data in `kernel/.deps` (`kernel/tools/get-occt.ps1` and
`get-occt-testdata.ps1`), or where `OCCT_SOURCE_DIR` and `OCCT_TESTDATA_DIR` say.

It writes to `KERF_WORK/quiet-<label>/` (`KERF_WORK` is described in `kernel/tools/merge/README.md`; the label is
the date by default): `run.log`, the steps and their exit codes; `corpus.log`, the test's output; `corpus.txt`, each
case's status, sorted; `baseline.txt`, the baseline's lines compared with; `corpus-diff.txt`, the lines that differ
(`<` the baseline's, `>` this run's); `bench.log` and `main/`, the bench's output. The bench exits 1 when it flags a
regression: read `bench.log`.

- `--against <run>` the run to compare with, a name here (`2026-11-16-016afa914`) or a `.tsv` file; by default the
  last line of `releases.txt`.
- `--corpus-baseline <file>` the corpus statuses to compare with; by default `<run>.corpus.txt` beside the run.
- `--only <file>` runs only the cases the file names (`KERF_CORPUS_ONLY`: a case id a line, or a group or grid
  ending in a slash, as `blend/buildevol/`), and compares them with the baseline's lines for the same cases.
- `--no-bench` runs the corpus alone, without the timed bench: with `--only`, a helper's check of the cases it
  touches, on a loaded machine.

At a release, the run's `corpus.txt` becomes `<run>.corpus.txt` here, beside the bench's files.

## `kernel/tools/perf-summary.py <words...>`

The releases' runs side by side, one column a release, for the rows whose group, case or metric contains any of the
words (`result` rows only when `result` is one of them):

```sh
python kernel/tools/perf-summary.py bento recalc
```

## `kernel/tools/timing-tests.sh [--no-build] [<out folder>]`

For a release, in the same quiet window: the tests that only time things, one after another, in Release. They are marked
`[TimingFact]` or `[TimingTheory]` with `[Trait("Category", "Timing")]`, and every other run skips them, as their figures
mean little beside other work (decision 71003). It prints the figures, keeps a log for each project in
`KERF_WORK/timings-<date>/`, and exits 1 if a test fails or if the number that ran isn't the number marked in the source.
Compare the figures by eye with the last release's: no time is asserted.
