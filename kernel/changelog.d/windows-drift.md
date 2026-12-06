- **Breaking: a loft whose consecutive sections are matched mirror-wise fails with `construction.loft-folds`, on every
  platform** (decision 5001). The loft matches each section's edges and starting point to the next one's; in a closed ring
  it can match a section to the next one turned over, so the surface between them turns inside out and crosses itself.
  A ruled ring of five hexagons was built and valid on Windows at 1,853 mm³ where its segments hold 9,266 (the Mac
  refused it, by the luck of its rounding), and so were ruled rings of five squares and four hexagons and smooth rings of
  three squares and three triangles. The check now reads the sections as matched, which no rounding decides. It runs
  after the loft's other checks, so a loft they refused fails as before, with the same code and message: two sections in
  one plane (half a ring apart, or a closed ring of two) still fail `construction.no-volume`. **What a caller does:** a
  loft built before and refused now fails `construction.loft-folds`, the code a folded loft already had; no loft refused
  before changes its code.
- **Breaking: an approximation kept past its tolerance where no operation watches for it is refused with
  `geometry.conversion-inexact` as an error, thrown as an `ArithmeticException`, where it threw `InvalidOperationException`**
  (decision 5002). `Diagnostic.FromException` gives the error, with `largest` and `tolerance`, and `IsKernelFailure` is true
  for it, as for an unconfirmed measure. Booleans now watch the whole of their work, so a fit past its tolerance in their
  volume check or retries is a warning on the result, as in the Boolean itself. **What a caller does:** where it caught
  `InvalidOperationException` from a kernel member for this, catch `ArithmeticException` or read the code; no route was
  found to throw it from the public API with a real input, but the call graph has them. Where the fit's distance couldn't
  be bounded, the message says so ("kept by an amount that couldn't be bounded within its tolerance").
- **Known gap: a sweep through two or more sections names the wrong edge along the path for two vertices of each
  section** (decision 5008). In the history `Construction.Sweeps.Sweep` returns, the two vertices of each section's first
  edge generate each other's edge along the path; the other vertices, every section's edges and the caps are named
  right, and through one section every vertex is right. A selection Kerf.Modeling builds on that history
  (`ModelHistory.FromHistory`) takes the same wrong edges for those vertices; its own sweep through sections keeps no
  history, so its selections don't meet it. **What a caller does:** where it needs the edge along the path from a
  section's vertex, find it from the geometry (the edge through the vertex) until the fix.
