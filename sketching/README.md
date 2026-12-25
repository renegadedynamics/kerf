# Kerf.Sketching

A 2D constraint solver for sketches in a plane, over [Kerf.Modeling](../modeling/README.md): points, lines, circles,
arcs, ellipses and elliptical arcs drawn roughly, each with an id you choose; constraints and dimensions between them; and a solve that moves the
sketch from where it was drawn to the nearest positions that meet them all, giving the same numbers bit for bit on
every platform Kerf runs on, the browser's interpreter and AOT included. The solution comes back as numbers by id and
as Kerf edges, which `FillOutline` and `FindRegions` take.

```csharp
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

// A 40 × 20 rectangle, drawn roughly and fully constrained
var sketch = new ConstrainedSketch(Frame3D.XY)
    .Line("bottom", new(0, 0), new(38, 1)).Line("right", new(38, 1), new(39, 19))
    .Line("top", new(39, 19), new(1, 21)).Line("left", new(1, 21), new(0, 0))
    .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
    .Horizontal("h1", "bottom").Horizontal("h2", "top").Vertical("v1", "left").Vertical("v2", "right")
    .Length("width", "bottom", 40).Length("height", "left", 20).Fix("origin", "bottom.start");

Result<SketchSolution> solved = sketch.Solve();
if (solved.TryGetValue(out var solution))
{
    Point2D corner = solution.Position("top.start");                       // (40, 20)
    Sketch face = FillOutline(solution.Edges().Select(e => (Shape)e.Edge)).Value;    // 800 mm²
}
else
{
    Console.WriteLine(solved.Error);   // sketching.conflicting, .not-converged, .unsatisfied or .degenerate, in words
}
```

A sketch is an immutable value: each method returns a new sketch. Misuse (an unknown id, the wrong kind of entity, a
null, a negative length) throws an `ArgumentException`; what a maker's sketch can do is reported by the `Result`.

## Documentation

- The user guide's section on constrained sketches ([modeling/docs/guide.md](../modeling/docs/guide.md), section 10):
  the package, the model, solving, faces from the solution, and the classic sketches (a rectangle, a slot, an L bracket,
  a hexagon, a rounded rectangle) as worked examples.
- [docs/model.md](docs/model.md): the entities, the ids and how an entity's points are named, the constraints and
  dimensions, the solution, and the codes a solve reports.
- [docs/equations.md](docs/equations.md): every constraint's equations, the checks made after the solve, and how
  driven dimensions are measured.
- [docs/solver.md](docs/solver.md): the solve, its tolerance and when it stops.
- [docs/diagnostics.md](docs/diagnostics.md): degrees of freedom and what is free, redundant and conflicting
  constraints, not converged, flips; the rank tolerance, the rules for naming, and what each costs.
- [docs/dragging.md](docs/dragging.md): dragging points (`Solve(SketchSolveOptions)`), re-solving from a previous
  solution with exactly the numbers of a solve from scratch, and the timings, desktop and browser.
- [docs/determinism.md](docs/determinism.md): the rules that make a solve the same bit for bit everywhere, and why
  `a * b + c` isn't fused.

## Building and testing

`Kerf.Sketching` (namespace `Kerf.Sketching`) builds against Kerf.Modeling's project in the repository's `modeling`
folder (`KerfModelingRoot`), and needs only the .NET 10 SDK:

```powershell
dotnet test sketching/tests/Kerf.Sketching.Tests -c Release
```

Its public API is recorded in [docs/public-api.txt](docs/public-api.txt), checked by `PublicApiBaselineTests`
(regenerate with `KERF_API_UPDATE=1`).

## Package and licence

`Kerf.Sketching` is versioned with Kerf from 0.8.0, its first release (decision 2538; its previews were
0.1.0-preview.N). It depends on Kerf.Modeling, always at a version that exists: the one packed with
it, or one named when it is packed alone (`kernel/tools/pack-nuget.ps1 -Packages Sketching -SketchingDependsOn`;
decision 2497). The package carries IL only, as Kerf's do from 0.8.0 (decision 2537): an application that wants
faster startup sets `PublishReadyToRun` when it publishes, which compiles Kerf.Sketching ahead of time with it. Its
changes are in [CHANGELOG.md](CHANGELOG.md). It is under the Apache License 2.0 ([LICENSE](LICENSE), [NOTICE](NOTICE)); see
[THIRD-PARTY-NOTICES.md](THIRD-PARTY-NOTICES.md).
