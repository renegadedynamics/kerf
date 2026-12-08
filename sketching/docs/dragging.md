# Dragging and re-solving

Unit 17C (decisions 2511 to 2520, `kernel/docs/decisions.d/17c.md`): solving with points pulled towards targets, as a
view drags them, and re-solving from a previous solution, cheaply and with exactly the numbers a solve from scratch
gives. The solve itself is in [solver.md](solver.md).

## Dragging

```csharp
// Each frame: the last frame's solved sketch, the dragged point pulled to the cursor
SketchSolution frame = sketch.Solve().Value;
while (dragging)
{
    var result = frame.Sketch.Solve(new SketchSolveOptions { Drag = [new SketchDrag("top.start", cursor)] });
    if (result.TryGetValue(out var next))
        frame = next;            // show it; the next frame starts from it
}
```

- **`ConstrainedSketch.Solve(SketchSolveOptions options)`** solves as `Solve()` does, with the points in
  `options.Drags` pulled towards their targets. `SketchSolveOptions` is an immutable record; with no drags it is
  `Solve()`, bit for bit.
- **`SketchDrag(string Point, Point2D Target)`**: the point, named as everywhere (`"top.start"`, `"arc1.center"`, a point
  entity's id), and where it is pulled to, in the sketch's plane.

**What it does.** Two things, in order of priority:

1. **Each dragged point goes as near its target as the constraints allow.** A free point reaches it; a point on a fixed
   circle goes to the circle's nearest point to the target; the corner of a rectangle whose width is dimensioned goes
   straight up or down to the target's height. If several pulls can't all be met, the sum of their squared distances
   from their targets is least (two ends of a line of length 10 pulled 30 apart end 10 short each).
2. **Then everything else moves as little as it can** from where it was when the frame began (the sum of the squared
   moves of every coordinate, as in `Solve()`), with the dragged points held where 1 put them.

A point the constraints hold doesn't move, and the solve still succeeds: a drag is not a constraint. It never makes a
sketch fail, and it isn't in `Residuals` or `MaximumResidual`. A sketch that fails without the drag (constraints that
conflict, a sketch that can't be solved) fails with it, as `Solve()` would.

If the sketch doesn't hold where the frame begins (a drawing never solved, or a dimension just changed), it is first
solved as `Solve()` solves it, then dragged.

**Misuse** throws an `ArgumentException`: a drag naming no point of the sketch, or an entity rather than a point; a target
that isn't finite; the same point dragged twice; a null drag or null options.

**How** (`Solving/SketchSolver.Newton.cs`): the first priority is Newton's method on the dragged points' squared distance
from their targets, subject to the equations, the other coordinates held back by a proximal damping of 10⁻⁶ (it damps the
steps, not the objective, so it doesn't move where the dragged points end); its steps stop when the dragged points stop
moving. Then rows of their own hold the dragged points where they are, and the nearest-point phase ([solver.md](solver.md))
moves the rest to the nearest solution to where the frame began. Weighted rows pulling the points softly, the usual way,
were not used: a weight leaves the dragged point short of where it could go by an amount that depends on the weight, and
a large weight makes the system badly conditioned (decision 2516).

**Diagnostics** ([diagnostics.md](diagnostics.md); unit 17E). A drag frame reports what `Solve()` reports on a success:
the degrees of freedom, the free entities, redundant constraints, ambiguity and flips, at the frame's positions. Only
the search for a conflict, which re-solves parts of the sketch, is left out: a frame that fails reports 17A's failure
(not converged, degenerate). `SketchSolveOptions.Diagnose = false` leaves out everything (`DegreesOfFreedom` is -1, no
free entities, no warnings); the solved numbers are the same either way.

**What Swarf should call when:**

| When | Call | What it gives |
|---|---|---|
| Each frame of a drag | `frame.Sketch.Solve(new SketchSolveOptions { Drag = [new(point, cursor)] })` | the frame, with its freedom: colour free geometry from `FreeEntities` as it goes |
| Each frame, where a frame's time matters most (a large sketch in the browser, interpreted) | the same, with `Diagnose = false` | the frame only; keep the colours from the last solve that had them |
| When the drag ends (on the last frame's `Sketch`), or after any edit | `sketch.Solve()` | everything, the search for a conflict included if it fails |

The degrees of freedom are the rank of the constraints' Jacobian, which a drag doesn't change unless it passes through a
singular configuration (three points brought into line, two tangencies brought to one point), so the colours kept from
the last full solve during a drag with `Diagnose = false` are right except at such moments; the plain `Solve()` at the end
makes them right again. Before 17E, the dense basis made every frame cost the diagnostics' 130 ms at 200 entities, and a
frame left out only the free entities.

## Re-solving from a previous solution

`SketchSolution.Sketch` is the sketch with its entities where the solve put them; solving it again, or a change of it,
starts there. A sketch with other positions or dimension values (`WithPoint`, `WithRadius`, `WithValue` on a driving
dimension, and the solution's `Sketch`) **keeps the structure of the sketch it came from**: the pattern of the systems
its solves factor, worked out by the first solve (the minimum-degree order and the factor's pattern, which for 200
entities cost more than the numbers of a re-solve). Adding or removing anything, or making a dimension driven, starts a
new structure.

**The guarantee: a re-solve gives exactly the numbers of a solve from scratch from the same positions, bit for bit.**
What is kept is worked out from which rows read which variables alone, never from values, and a solve checks the rows
still read the same variables before using it, working it out afresh if not; so the arithmetic is the same either way.
No numbers are kept between solves: no factorisation, no multipliers, no step sizes. Reusing a factorisation would have
been cheaper still, but would have made a result depend on the solves before it (decision 2517).

**Tested** (`ResolveTests`), by comparing every bit of the solved numbers (positions, residuals, driven values, steps)
of a warm solve, which reuses the structure, with a cold one, from a sketch built afresh with the same positions:

- each timing sketch (below) re-solved after a dimension change;
- four drag frames in a row of each timing sketch, each from the last;
- the rounded rectangle re-solved after a point is moved;
- a drag of one point after a drag of another, whose kept pattern no longer fits;
- two threads re-solving sketches that share one structure (the pattern is immutable once made, and published whole).

## How fast

The **timing sketches** (`TimingSketches` in the tests), written for this, drawn roughly and fully constrained, every
drawn number from integers and + − × ÷ √ so the browser solves the same inputs:

| Family | What | Entities | Constraints |
|---|---|---|---|
| chain | a staircase of segments at 0° and 60°, joined, each a length (every fourth equal to the one before) and each turn an angle | 10, 50, 200 | 30, 150, 600 |
| grid | cells eight to a row, each a rectangle with a circle in it, each placed from the one before | 10, 50, 200 | 29, 149, 599 |
| profile | a closed star with rounded points: lines and tangent arcs, sides and radii equal, each turn an angle | 12, 52, 200 | 41, 181, 699 |

Three cases each: **scratch**, a solve from the drawing with nothing kept; **re-solve**, the solved sketch with one
dimension changed (a chain's middle length 10 → 12.5, a grid cell's width, the profile's side 10 → 10.5, which scales it),
solved with its structure kept; **drag**, one frame dragging a point a third of a millimetre from the solved, freed sketch
(the chain unfixed and one angle driven, the grid's last cell with its width and height driven, the profile with its side
driven).

**Measured** (16 November 2026, Windows 11 x64; on a machine others were using, so: the three cases interleaved, a
warm-up first, the median of 15 runs (5 at 200 entities), and the whole set run twice, desktop then browser
interpreted then browser AOT then the same again; the two rounds agree within 5% and the table gives their mean). The
desktop runs fully optimised (`DOTNET_TieredCompilation=0`, the steady state of a long-running app; with default
tiering in a short run the small cases take two to four times as long); the browser is Node 22.17.1 with .NET 10.0.15's
browser-wasm runtime, interpreted (with its jiterpreter) and AOT-compiled; Kerf.Modeling and the kernel are main's
(b7ff04f52). Milliseconds, scratch / re-solve / drag:

| Family | Entities | Desktop | Browser, AOT | Browser, interpreted |
|---|---|---|---|---|
| chain | 10 | 0.05 / 0.03 / 0.06 | 0.27 / 0.08 / 0.14 | 0.65 / 0.32 / 0.61 |
| chain | 50 | 0.34 / 0.22 / 0.37 | 1.48 / 0.48 / 0.79 | 3.19 / 1.52 / 2.91 |
| chain | 200 | 1.98 / 1.37 / 1.45 | 6.91 / 2.70 / 3.04 | 15.0 / 8.84 / 10.3 |
| grid | 10 | 0.03 / 0.02 / 0.03 | 0.12 / 0.06 / 0.08 | 0.33 / 0.21 / 0.28 |
| grid | 50 | 0.15 / 0.10 / 0.16 | 0.62 / 0.28 / 0.39 | 1.44 / 0.74 / 1.11 |
| grid | 200 | 0.75 / 0.47 / 0.67 | 2.57 / 1.16 / 1.54 | 6.00 / 3.34 / 4.22 |
| profile | 12 | 0.11 / 0.06 / 0.10 | 0.67 / 0.14 / 0.22 | 1.41 / 0.49 / 0.87 |
| profile | 52 | 0.75 / 0.68 / 0.63 | 3.90 / 1.27 / 1.27 | 8.05 / 4.26 / 4.65 |
| profile | 200 | 4.21 / 2.23 / 2.09 | 24.1 / 4.27 / 4.31 | 51.2 / 13.0 / 15.0 |

So a 50-entity sketch re-solves and drags in under a millisecond on the desktop, about a millisecond AOT and under
5 ms interpreted; 200 entities stay under 16 ms everywhere but a solve from scratch interpreted. A solve from scratch
pays for working out the pattern (most of the gap between scratch and re-solve in the browser), which a re-solve keeps.
For comparison, 17A's dense solve, measured at the start of 17C on the same machine with default tiering: the chain
re-solved in 4.4, 96 and 11,655 ms at 10, 50 and 200 entities, the grid in 0.49, 69 and 5,308 ms.

## How fast, with the diagnostics (17E)

Measured 16 November 2026 on the same Windows 11 x64 machine, **loaded** (other helpers' builds running), with 17C's
harness extended by Swarf's chain of lines ("line": each joined to the next, a length and a horizontal each, the first
start fixed; Swarf's preview-2 case) and run as 17C ran it: the three cases interleaved, a warm-up, the median of 15
runs (5 at 200 entities), main's code (7c1d42c1e, 17B's dense diagnostics) and 17E's interleaved, desktop then
browser AOT, the whole set twice; the table gives the two rounds' mean. Desktop fully optimised
(`DOTNET_TieredCompilation=0`); browser Node 22.17.1, .NET 10.0.15 browser-wasm, AOT. Every solve includes the
diagnostics a caller gets by default (a solve's full ones, a drag frame's light ones). Milliseconds, scratch / re-solve
/ drag:

| Family | Entities | Desktop, main | Desktop, 17E | Browser AOT, main | Browser AOT, 17E |
|---|---|---|---|---|---|
| line | 10 | 0.069 / 0.056 / 0.060 | 0.051 / 0.038 / 0.045 | 0.19 / 0.11 / 0.12 | 0.24 / 0.13 / 0.14 |
| line | 50 | 2.35 / 2.27 / 2.29 | 0.29 / 0.20 / 0.25 | 4.04 / 3.68 / 3.65 | 1.27 / 0.74 / 0.73 |
| line | 200 | 126 / 126 / 125 | 1.43 / 1.06 / 1.27 | 202 / 200 / 199 | 6.14 / 4.08 / 3.46 |
| chain | 10 | 0.075 / 0.055 / 0.088 | 0.071 / 0.045 / 0.087 | 0.33 / 0.13 / 0.19 | 0.39 / 0.15 / 0.23 |
| chain | 50 | 2.52 / 2.36 / 2.47 | 0.51 / 0.30 / 0.52 | 4.92 / 3.81 / 4.14 | 2.19 / 0.89 / 1.30 |
| chain | 200 | 127 / 126 / 125 | 2.62 / 1.85 / 2.19 | 206 / 201 / 202 | 9.69 / 4.47 / 5.96 |
| grid | 10 | 0.051 / 0.042 / 0.053 | 0.043 / 0.032 / 0.048 | 0.17 / 0.11 / 0.13 | 0.20 / 0.12 / 0.14 |
| grid | 50 | 2.02 / 1.94 / 1.99 | 0.27 / 0.17 / 0.26 | 3.51 / 3.17 / 3.25 | 1.07 / 0.58 / 0.69 |
| grid | 200 | 108 / 108 / 107 | 1.37 / 0.89 / 1.22 | 175 / 172 / 173 | 4.67 / 2.51 / 2.90 |
| profile | 12 | 0.18 / 0.13 / 0.17 | 0.19 / 0.089 / 0.15 | 0.81 / 0.27 / 0.36 | 0.96 / 0.29 / 0.39 |
| profile | 52 | 5.83 / 5.40 / 5.23 | 1.36 / 0.97 / 1.03 | 11.0 / 8.48 / 8.47 | 6.13 / 2.42 / 2.63 |
| profile | 200 | 246 / 244 / 244 | 9.9 / 5.39 / 6.08 | 412 / 390 / 389 | 49 / 20 / 24 |

So at 200 entities a drag frame takes 1.2 to 6.1 ms on the desktop (main: 107 to 244 ms) and 2.9 to 24 ms in the browser
AOT (main: 173 to 389 ms), and a re-solve 0.9 to 5.4 ms and 2.5 to 20 ms. The diagnostics are now about a third (chain,
grid) to two thirds (profile) of a frame at 200 entities, measured on the desktop by depth, interleaved: the profile's
drag frame 2.2 ms with `Diagnose = false`, 6.1 ms diagnosed; the chain's 1.5 and 2.1. The profile is the dear case:
sides and radii all equal to the first's make a block of some 200 rows every basis has to treat together. A solve from
scratch also works out the basis's row order once per structure (the profile at 200: 3.1 ms on the desktop). Both rounds
gave the same 17 hashes in all four columns: the solved numbers are unchanged, desktop and browser.

**The other side:** the smallest sketches solved from scratch in the browser AOT are a little slower than main's, by
0.03 to 0.15 ms (10 to 25%: the row ordering and the sparse basis's arrays cost more than 17B's dense basis does when it
is tiny); on the desktop they are as fast or faster, and re-solves and drag frames are within 0.02 ms everywhere.

## The profile's diagnostics (17F)

17E inferred that the profile's block of rows equal to the first made its diagnostics two thirds of a frame. Measured by
timing each part (17F, desktop, loaded machine): of the 3.3 ms they took per re-solve, 3.0 ms was the first basis of the
rows, 0.1 ms setting up and 0.2 ms the flips. The basis now takes such a group as a chain of differences, the shared term
cancelling exactly ([diagnostics.md](diagnostics.md), "Groups that share a term"), and a solve from scratch no longer
works out 17E's row order when the chain serves (it was 3.1 ms of the profile's).

Measured 16 November 2026, desktop as above (`DOTNET_TieredCompilation=0`), **loaded machine**, phase18/base's code
(17E's) and 17F's processes run alternately twice (`kerf-tools/work/bench17f/run17f.sh`, 17E's check with an extra part),
medians of 15 (5 at 200 entities), the two rounds' range. Milliseconds, scratch / re-solve / drag, diagnosed as a caller
gets them by default:

| Family, 200 entities | 17E | 17F |
|---|---|---|
| profile | 10.3–11.0 / 5.5–5.8 / 6.1–6.2 | 6.3–6.8 / 3.6 / 3.6–3.7 |
| chain | 2.7 / 1.9 / 2.2 | 2.7–3.1 / 1.9–2.6 / 2.2–2.3 |
| grid | 1.4 / 0.92–0.94 / 1.2 | 1.4 / 0.90 / 1.1–1.2 |
| line (Swarf's) | 1.5–1.6 / 1.1–1.2 / 1.3–1.4 | 1.6 / 1.2 / 1.2–1.3 |

The profile's drag frame diagnosed and not: 17E 9.3–10.0 against 3.0–3.6 ms (3,379 against 1,929 KB), 17F 3.5–3.6
against 2.2–2.3 ms (2,927 against 1,930 KB): the diagnostics a third of the frame, where they were two thirds. The
chain's first round of 17F's (2.6 ms to re-solve) was a stretch of the machine's load: its second round, and the bytes
(2,038 KB against 2,032 KB), are 17E's. At 10 and 50 entities the two builds are within the noise. Every hash is the
same in both: the solved numbers are unchanged. The browser was not measured (not a priority for 0.8.0).

## Determinism

The same sketches, drags included, solved on the desktop and in the browser, interpreted and AOT, give the same bits:

**Measured:** the five classic sketches, and the nine timing sketches each from scratch, re-solved and dragged (32
hashes of every solved number's bits), are identical on the desktop (Windows x64, RyuJIT) and in the browser,
interpreted and AOT; the multiply-add probe is 0 in all three. The hashes are recorded in `DeterminismTests` and
`TimingSketchTests`, which run on every platform the suite runs on. Linux and macOS were not run here (Swarf's CI
runs them); the arithmetic is the same IEEE 754 operations in the same order ([determinism.md](determinism.md)), so they
are expected to match.
