- **Booleans made again, or checked several times, are quicker, with the same results** (decision 56201): within one
  operation, each check of a Boolean's result hands the next the work it built for each face (its intersector,
  polyhedron and boxes, its 2D classifier), so a Boolean remade after its check failed, retried another way or checked
  as made after its clean doesn't build the same faces' work again. In the Boolean tests, 21–31% of the checks' 2D
  classifiers and 38–41% of their polyhedra were built again this way. A single Boolean checked once is unchanged.
  Nothing is kept after the operation returns, so a held result keeps no more memory; every verdict, diagnostic and
  volume is the same, bit for bit.
- **New: `BooleanChecks.Share()`** (decisions 56201–56203): a scope, on this thread, inside which Boolean checks hand
  each other their faces' work, dropped when it's disposed. The checked Booleans, `RetryWithVolumeCheck` and
  `RetryWithSpheresTurned` open one of their own; a scope opened inside another is part of it. For a caller that checks
  several Booleans of the same shapes as one operation, as Kerf.Modeling does.
