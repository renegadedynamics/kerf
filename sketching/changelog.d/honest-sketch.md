- **A solve's findings are Kerf's own diagnostics, each with its ids and the numbers a program needs as data**
  (batch K4; decision 9401). **Breaking:** `SketchIssue` is gone. `SketchSolution.Issues` is now an
  `ImmutableArray<Diagnostic>`, the result's `Diagnostics` exactly, in the same order, so on a failure the error is
  last, where it was first: read a failure's error as `result.Error` (or `Issues[^1]`). Each diagnostic's ids are
  `Diagnostic.Ids` (new in Kerf), read as `SketchIssue.Ids` was; `Severity`, `Code` and `Message` are as before. The
  warnings in `Result.Diagnostics` now carry the ids too, where they carried only the code and the words.
- **Numbers a program needs, by name** (`SketchValues`; read with `Diagnostic.TryGetValue`): `sketching.redundant`
  carries `equations` and `redundant-equations`, so partly redundant (fewer than all: it still takes a freedom away) is
  told from wholly without the words (Swarf's request 17); `sketching.ambiguous` carries `within`, how loosely the
  touching positions are placed, in millimetres, and, for two tangencies at one point, `apart` (request 23);
  `sketching.conflicting` carries `residual`, how far the constraint named first is from holding.
- **The fewest constraints the solver can't meet are a warning of their own, `sketching.suspected-conflict`**
  (`SketchCodes.SuspectedConflict`; request 28; decision 9404). **Breaking:** a `sketching.not-converged` error's ids
  are now only the constraints still unmet, and its message no longer ends with the sentence naming the fewest set; that
  set is the new warning's ids, beside the error in the failed result's diagnostics.
- **A distance met on a side nothing was drawn on is said: `sketching.side-chosen`** (`SketchCodes.SideChosen`;
  request 25; decision 9405). A point drawn on a line and then held 5 mm from it, points drawn level and given a vertical
  distance, a circle tangent to a line through its centre: the solve still takes the side its rule gives, and now warns,
  naming the constraint and its entities. Draw the geometry a little way off on the side meant, and it is kept, silently.
  **A behaviour change:** such a tangency written at a shared point no longer fails as `sketching.unsatisfied` ("touches
  on the other side of the line from the one drawn") when no side was drawn; it solves, with the warning.
- **Lines drawn parallel can be made perpendicular** (request 18; decision 9402). Two lines drawn exactly parallel and
  made `Perpendicular` failed as `sketching.conflicting`, naming the perpendicular alone, a line collapsed to a point; with
  one of them held level they failed as `sketching.degenerate` from as much as a degree off parallel. A solve that fails
  where an angle (parallel, perpendicular, collinear, an angle, a sweep, tangency at ends) was drawn more than 45° from
  holding is now tried again with that angle's line turned to hold, its length kept, and the search for a conflict solves
  its subsets so too: both cases solve, the lines' lengths kept, and fixed parallel lines made perpendicular are a
  conflict naming the fixes. Every sketch that solved from its drawing before solves to the same bits.
- **A conflict of one constraint alone reads** "The constraint 'p' can't hold: …", where it read "Where  hold, …"
  (request 18; decision 9403).
- **A solve obeys cancellation** (decision 9406): `Solve(SketchSolveOptions, CancellationToken)`, the token optional,
  replaces `Solve(SketchSolveOptions)` (source-compatible; recompile), and every solve, `Solve()` too, obeys the
  cancellation in force (`Cancellation.Use`) at every step of the solve and of the search for a conflict, throwing
  `OperationCanceledException` when cancelled.
- **A rounded rectangle whose corners can't fit isn't called a conflict** (request 28; decision 9407): its constraints
  have a solution, a profile that crosses itself, so no conflict is certified; from the drawing it fails as
  `sketching.not-converged`, with the fewest constraints in `sketching.suspected-conflict`.
