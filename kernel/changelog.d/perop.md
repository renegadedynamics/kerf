- **Booleans made again, or checked several times, are quicker, with the same results** (decision 56201): within one
  operation, each check of a Boolean's result hands the next the work it built for each face (its intersector,
  polyhedron and boxes, its 2D classifier), so a Boolean remade after its check failed, retried another way or checked
  as made after its clean doesn't build the same faces' work again. In the Boolean tests, 21–31% of the checks' 2D
  classifiers and 38–41% of their polyhedra were built again this way. A single Boolean checked once is unchanged.
  Nothing is kept after the operation returns, so a held result keeps no more memory; every verdict, diagnostic and
  volume is the same, bit for bit.
- **New: `BooleanChecks.Use()`** (namespace `Kerf.Booleans`; decisions 56201–56203): a scope inside which the checks of
  Booleans' results hand each other their faces' work, dropped when it's disposed. It changes speed only, never results.
  Like `ParallelVolumes.Use()` and `Cancellation.Use(token)`, it flows into the tasks and parallel loops started inside it
  (`await Task.Run(…)` included) and ends everywhere when disposed. The checked Booleans, `RetryWithVolumeCheck`,
  `RetryWithSpheresTurned` and every Kerf.Modeling operation open one of their own; a scope opened inside another is part
  of it. A client may open one round a whole rebuild, with `using`, so that consecutive operations hand on their checks'
  work; never hold one open between rebuilds, as it keeps the last check's work alive (about 6 MB on a 57-Boolean part).
  See `booleans.md`.
