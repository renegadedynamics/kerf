# Continuous integration

Two workflows, on GitHub's hosted runners: `.github/workflows/ci.yml` on every pull request to `main` and every merge to
it, on Windows x64 and Linux x64; and `.github/workflows/release-platforms.yml`, run by hand for a release, for what is too
costly to run each time, macOS arm64 above all. (Unit 19B, decisions 2587 to 2591; decision 2587 ran all of it, on all
three, every time.)

## Usage

The runners are shared and free to a public repository, so a change to either workflow keeps to these rules:

- a newer push cancels the older run, on `main` too;
- the full tests run only on pull requests and `main`; a push to any other branch runs nothing;
- macOS runs only for a release, never on a push;
- changes to documentation alone (Markdown, and pictures under `docs/`) run nothing, except to the `diagnostics.md` pages,
  which tests read; NuGet packages and OCCT's files are cached; every job has a time limit.

A push to a pull request now starts 6 jobs, where it started 27, 3 of them on macOS; a merge to `main` starts 1, where it
started 27. Push a pull request when it is ready, not for each commit.

## For a release

`release-platforms.yml` runs only when someone starts it. Nothing on `main` or a pull request shows a fault on macOS or in
the packages, so a release isn't ready until it has passed:

1. For a large release, run it once when the last of its work is in, so that there is time to mend what it finds.
2. When the release's branch is final, run it on that branch: Actions, "Release platforms", "Run workflow", choosing the
   branch; or `gh workflow run release-platforms.yml --ref release/<version>-prep`.
3. If it fails, mend the branch and run it again. Read Linux's drift report too: it warns and doesn't fail.
4. Pack, publish and tag the commit it passed on, and name the run in the release's decision ("*version* prepared").

GitHub offers a workflow to run by hand only once its file is on `main`.

## What it checks

| Workflow | Job | Platform | What |
|---|---|---|---|
| CI | Build and short suites (linux) | Linux | `Kerf.slnx` built in Release, warnings as errors; then Kerf.Sketching, Foundation, Reliability, PublicApi and ModelingData, less the tests listed below. The only job a merge to `main` runs |
| CI | Kerf.Modeling (linux) | Linux | Kerf.Modeling, less the tests listed below |
| CI | *four jobs* (windows) | Windows | `Kerf.slnx` built, and every suite, whole: the six short ones in a job; DataExchange and DrawLite in one; ModelingAlgorithms; Kerf.Modeling |
| Release platforms | *suite* (linux, report) | Linux | ModelingAlgorithms, DataExchange, DrawLite and Oracle, as a report (below): the job fails only if the suite doesn't build or run |
| Release platforms | Build and suites (macos) | macOS | `Kerf.slnx` built, then Kerf.Sketching, Foundation, ModelingData, PublicApi and Reliability, less the tests listed below |
| Release platforms | Kerf.Modeling (macos) | macOS | Kerf.Modeling, less the tests listed below |
| Release platforms | Pack (windows) | Windows | `kernel/tools/pack-nuget.ps1`, whole: the six packages packed and read back, and its smoke test in each of its six builds, Kerf.Sketching's solved bits alike in all |
| Release platforms | Packages (linux, macos) | Linux, macOS | `.github/scripts/package-smoke.ps1`: the packages packed on Windows restored into a project of their own and its smoke test run, built for no runtime (the packages' IL byte for byte) and published ReadyToRun for `linux-x64` or `osx-arm64`; the bits Kerf.Sketching solved must be Windows' |

Windows is the reference: its jobs are the merge gate's suites (`dotnet test Kerf.slnx -c Release`, without
`KERF_CORPUS_FULL`), on a clean checkout. The suites run in Release, as the gate does.

**Kerf.Sketching's determinism** is checked on all three: its suite, with `DeterminismTests`' and `TimingSketchTests`'
recorded hashes, runs whole on each, and the package smoke test compares the solved bits of a rectangle and a slot,
from the published packages, with Windows'. Decision 2482's promise holds: the same bits on Windows x64, Linux x64
and macOS arm64, under the JIT and ReadyToRun alike.

**OCCT's source and test data**, which ModelingData, ModelingAlgorithms, DataExchange, DrawLite and the oracle read
(about 660 MB unpacked), are fetched by the repository's own scripts on a cache miss: `kernel/tools/get-occt.ps1`
clones the tag `occt-version.json` names from OCCT's GitHub and checks its commit, and `get-occt-testdata.ps1`
downloads the dataset from OCCT's GitHub release and checks its SHA-256. `actions/cache` keeps them per platform,
keyed on `occt-version.json`'s hash, so a new OCCT version fetches them again. A miss costs under a minute.

**The oracle's processor count.** `DistShapeShape` splits its work by processor count, as OCCT does, and the split
decides which solutions it finds first (decision 447); the oracle's recordings were made on 24 logical processors.
The runners have 3 or 4, where `Distmini_matches_native_values_and_solutions` fails, so the oracle's jobs set
`DOTNET_PROCESSOR_COUNT=24` (decision 2590). Locally the rule is unchanged: run the oracle without the variable, on a
machine with 24.

## Off Windows: the kernel's results aren't Windows' to the bit

`System.Math`'s sine, cosine, power, exponential and their kin call the platform's C runtime, and Windows', glibc's
and Apple's round some results differently in the last bit. Measured on the runners (unit 19B, .NET 10.0.15): over
100,000 fixed arguments, `Math.Sqrt` gave the same bits on all three, as IEEE 754 requires, and `Sin`, `Cos`, `Tan`,
`Asin`, `Acos`, `Atan`, `Atan2`, `Exp`, `Log`, `Log10`, `Pow`, `Cbrt` and `Sinh` each gave different bits on each of
the three (`Math.Tan(1e22)`, say, is `BFFA0F79C1B6B258` on Windows and `...B257` on Linux and macOS;
`dotnet run .github/scripts/libm-probe.cs` prints the hashes). The port calls them where OCCT calls the C runtime,
so its results off Windows can differ in the last bits from Windows', and where a result is near a threshold (a
tolerance, a limit, whether a wire closes) the difference can change an outcome. The kernel's suites that compare
with native OCCT's results bit for bit, as recorded on Windows x64 (the oracle, the `*NativeTests`, the corpus's
recorded statuses), differ off Windows for that reason (decision 2588). Kerf.Sketching doesn't use `Math` in a
solve (decision 2482), and is the same on all three.

So on Linux those four suites run as a report: each job's summary lists the tests that differed. On 16 November 2026
they were 164 of the oracle's 383, 144 of ModelingAlgorithms' 6,529, 6 of DataExchange's 478 and 4 of DrawLite's
16,191; DrawLite's come from two corpus cases, `lowalgos/intss/bug29910_2` and `bug567_1`, whose OCCT scripts have
TODOs of their own for Linux and for Windows, as native OCCT's results differ between them too. (A second run had a
fifth: `DrawCaseProcessTests.A_cycle_that_holds_on_to_what_it_made_fails`, a check of memory growth, once. That wasn't
the platform's arithmetic but the heap reading, which failed the same way on Windows too; see below.) On macOS they don't
run, for want of runners. The tests below are left out of the suites that otherwise pass off Windows, by name, in
`ci.yml`'s `LINUX_FILTER` and `release-platforms.yml`'s `MACOS_FILTER`:

| Test | Linux | macOS | Why |
|---|---|---|---|
| `Foundation: Standard_StreamInputTests.Atoi_is_the_C_runtimes` | out | out | compares with Windows' C runtime's `atoi`, called in `ucrtbase.dll`, which only Windows has |
| `ModelingData: AdvApp2Var_ApproxAFunc2VarTests.SinCos_C0_ReproducesOcctsUnderestimatedError` | out | out | approximates sin(u)cos(v); the maximum error recorded is Windows' (1.0346934213069106E-05; Linux gives …3022869E-05) |
| `Kerf.Modeling: ConstructorFailureTests.A_large_triangle_finds_its_sides` | runs | out | on macOS a 3e10 x 4e10 x 5e10 mm triangle fails, "Face can only be created with closed wires" |
| `Kerf.Modeling: FilletRimSweepTests.Within_tolerance_of_a_limit_is_the_limit_and_it_is_built` | runs | out | at size 10000, a fillet at its limit is refused on macOS as past it |
| `Kerf.Modeling: FilletRimSweepTests.A_fine_sweep_either_side_changes_outcome_once` | runs | out | the same limit |

The three macOS-only differences are real outcomes, not last bits: a triangle 50,000 km across and fillets
exactly at their limit, so they matter little in practice, but they are recorded (decision 2591).

A test that compares with Windows' bits needn't be left out for that. Where the last bits are all that can differ, it
compares exactly on Windows and by value, within a stated tolerance, everywhere (decision 3461):

- **Lofts** (`LoftGuidesTests`, `LoftCenterlineTests`, `LoftCoverageTests`, `ControlledLoftTests`) hash their faces'
  poles. `LoftValues` holds, for each, how many numbers its faces have and two weighted sums of them, recorded on Windows
  and compared within 5e-6 on every platform; the hash is compared on Windows only. The differences are larger than a last
  bit: OCCT's conversion of a conic's short arc subtracts an angle from its tangent, so the last bit of a tangent moves the
  arc's poles along it by up to about 1e-7 mm, though the arc itself is as exact.
- **Volumes** recorded from such faces are compared to the bit, or to 1e-12, on Windows, and to 1e-8 of themselves off it
  (a loft of five ellipses differs by 3.4e-10 of its volume on Linux), or 1e-12 where no conversion comes in
  (`NearCoincidentBooleanTests`).
- **A hash of an evaluation** (`LowDegreeEvaluationBitsTests`) needs only inputs that are the same everywhere: its random
  weights now come from square roots and products, which are, and its hash is compared on all three.
- **Messages** recorded whole (`WarningsCarriedTests`) are compared to the letter on Windows. Off it a line may differ in
  its figures (those with a point, or of four digits and more), each by a thousandth or a unit of its last digit: where a
  flat largest lies moves with the last bits. The cut of a thread whose faces state a tolerance they miss may also say
  `boolean.made-again-closed` once more than on Windows. The cut is the same, to 3e-6 mm³ of 7,859 mm³: one of its first
  tries left other gaps.

- **Outcomes that hang on the last digits** (decision 3728's run) are allowed off Windows where each is right: a pyramid's
  corner fitted to 1e-4 as the ball or as a filling (`FilletCornerSeededFeetTests`), two edges joined or not in one of
  the examples (`TooTallTobyTests`, macOS), and which of two checks refuses a loft far from the origin
  (`LoftEndsTests`). A loft's crater offset by 0.3 with round joins is refused on macOS, saying so, and exact on Windows
  (`PointedPoleOffsetTests`). On Windows each is held to its recorded outcome.
- **OCCT's STEP files** aren't fetched for Kerf.Modeling's jobs: a test that reads one is marked `OcctStepFact` and is
  skipped, saying so, where the file isn't there.

To record a new value, or see how far a change moves one, run on Windows with `KERF_LOFTVALUES_RECORD` naming a file.

## Tests that failed now and then, and why they no longer can

- **The chamfer's time limit** (`ChamferMeetTests.A_chamfer_past_its_time_limit_stops_there_and_says_so` on Windows, three
  times in a day; its modelling-layer twin `ReliabilityTests.A_lofts_chamfer_past_its_time_limit_fails_saying_so` once).
  The limit was a timer on the construction's token, and a timer's callback runs on a thread-pool thread: with every one
  busy, as when the suites run side by side on a runner of four, it came seconds late (the construction stopped after 6
  to 8 s against a limit of 1 s) or not before the construction had finished, and the chamfer was built past its limit
  (8 and 14 s). Reproduced on macOS by holding every pool thread: built in 4.9 s with a limit of 1 s. Now each look of the
  construction reads the clock as well (decision 2662), and the tests read the limit on a clock of their own that says it
  has passed, whose timers never fire, so they no longer depend on the machine (decision 2663). (Decision 3694 has since taken the limit away for a budget of work.) The twin chamfers at
  0.0105, where ChFi3d fails off Windows too, so it runs on all three again (at 0.05 ChFi3d builds the chamfer on all
  three, and no limit applies).
- **A patch's time limit** (`PatchTests`, 0.12.1: returned past its limit on Windows; on Linux refused for its last grid
  and not for its time). It was the chamfer's fault again: the limit was only a timer. `Cancellation.Within`, which
  replaced it, reads the clock at every check. Its tests, and those of any limit, give it a clock of their own
  (`Cancellation.WithinOn` and `LimitClock`; decision 3462).
- **A cancel after a time** in a test comes from a thread of its own (`SoonCancelled`), not from `CancelAfter`, and the
  bound is on the time since the cancel. A bound on how long something takes, where it can't be ten times or more what
  it guards, is stretched by the machine's load (`LoadFactor`).
- **`TriangleMeshTests.A_large_mesh_costs_its_buffers_and_writes_in_proportion`** (Linux, once, 7 kB over a margin of 1 kB).
  Where allocating one of the mesh's large buffers starts a garbage collection, the thread gives up its unused allocation
  block, 8 kB, which the runtime counts as allocated. It happens on Windows too, about once in 90 meshes. The test takes
  the least of five.
- **`LoftEndsProofTests.A_closed_section_off_a_periodic_patch_face_is_brought_onto_it_and_capped`** (Linux). Not the test's
  fault: a loft was refused as folding, or not, by the last bits of the sines, as a face of it started a hair from a knot
  of a section. Windows refused other lofts of the same kind. The face now starts at the knot (decision 3460).
- **The loft's chamfer by 0.05** (`ReliabilityTests.A_lofts_chamfer_is_built_by_ChFi3d_on_every_platform`, once
  `A_lofts_chamfer_that_OCCT_cant_build_is_built`) was left out on Linux and macOS: there ChFi3d built it, 740.85236,
  where on Windows it failed at the loft's top corners and Kerf's own construction built it, 740.8526. On Windows the
  failure was a 2D intersection's error flag that stayed set after one failed solve and dropped the crossings after it
  (upstream 3270746444); most likely that solve failed on Windows' arithmetic and not on the others' (not run off Windows
  here). Since decision 2964 Windows builds it with ChFi3d too, 740.85236, so the test runs on all three again; the next
  Linux and macOS runs confirm it.
- **`OSD_ParallelAdditionsTest.A_loop_does_not_wait_for_a_busy_thread_pool`** (macOS and Linux, once). It read the pool's
  own count of queued items, which other tests' items move too. It now counts the requests for a helper that its own
  thread left queued (decision 2664).
- **`DrawCaseProcessTests.A_cycle_that_holds_on_to_what_it_made_fails`** (Linux once, Windows once, for a kept box). The
  case it runs keeps a box every cycle and should fail `checktrend`; it passed. The failing Windows run's log has every
  reading: a box survives as 12 kB a cycle, but seven of the thirty readings stood 8 to 10 kB above the trend, which
  widened sigma past the mean. `meminfo h` was `GC.GetTotalMemory`, read after the collection, which reads more than
  survived (on macOS, twice the growth). It is now the collector's own count of what survived, made during the
  collection, and the box the test keeps no longer replaces one made before the loop. Every run of the four rows now
  fails at the third reading, and a reading would have to be about 20 kB out early in the run to let one pass
  (decision 2801).

## The assurance gate on the corpus (decision 3491)

DrawLite's corpus tests and the reliability tests audit every result they make: each edge on a face gets
`EdgeFigures.Of`, and an edge whose tolerance understates its distance from its faces fails the test unless
`kernel/tests/Shared/assurance-understated.tsv` lists it no worse. The ledger only shrinks: its rows are pinned
(`AssuranceGateTests.PinnedRows`), and a row whose edge is audited and found within its tolerance fails as gone. What
the gate does **not** check, plainly:

- **Edges only.** Not `Verify`'s vertex audit, nor its face figures measured again: the corpus's results are kernel
  shapes, which state no face figures.
- **Not every case.** A case that only builds XDE documents (xcaf: as1_motor.step) binds no shapes to variables and isn't
  audited; nor is a case that reads the process's memory, which runs in a process of its own (decision 1699); both are
  counted in each case's audit summary.
- **A default run doesn't audit every edge.** It covers what a cheap screen shows (64 even samples of each curve on a face;
  2,048, the largest refined, for an edge within 5 % of its tolerance, up to 50 edges a case; the screen
  itself within 5 % of the case's own time and 10 ms, the edges past it counted as unscreened), each flagged edge confirmed
  by proof (up to 50 a case), plus whatever the time allowance reaches (10 % of the case's own time and 10 ms), nearest the
  tolerance first; the rest is counted (`OverBudget`). An understatement no sample shows, on an edge the allowance doesn't
  reach, can pass a default run, and what the allowance reaches depends on the machine (never a false failure: a row counts
  as gone only where its edge was audited). Edges the ledger already holds aren't audited again on a default run.
  `KERF_ASSURANCE_FULL=1` audits everything.
- **The ratios are lower bounds.** "found" is a distance proved reached (AtLeast), so found/stated bounds the edge's ratio
  from below; the largest may be larger.

To rebuild the ledgers after a change that shrinks them (or, reviewed, grows them): run the corpus tests with
`KERF_ASSURANCE_FULL=1 KERF_ASSURANCE_OUT=dir`, then `kernel/tools/assurance-ledger-merge.py kernel/tests/Shared dir`,
which rewrites `assurance-understated.tsv` (made and inherited), `assurance-inputs.tsv` and `assurance-skipped.tsv`, and set
the pins to the counts it prints.

## Time and runners

The longest jobs are Windows' ModelingAlgorithms and Kerf.Modeling: about 16 minutes each with the build on 16 November
2026, and more now, as the suites have grown (not yet timed on the runners). A job is stopped at 45 to 90 minutes. macOS
arm64 runners are scarce: a free account has 5 at a time, and jobs have waited 30 minutes for one and been cancelled ("not
acquired"), so macOS has two jobs of suites and one of packages, not one a suite.
