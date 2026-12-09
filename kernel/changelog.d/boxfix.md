- **An offset surface is evaluated on its own side through the whole band where its basis's normal is singular**
  (decision 60101): decision 57002 took the normal's side by continuity only where one of the basis's first derivatives
  was itself under the tolerance, not where the normal was singular because a derivative was merely short or the two
  nearly parallel. Beside it, an offset of an extruded offset hyperbola was still evaluated 0.4 off its surface, on the
  other side of its basis, with no word (the box sweep found it). The normal now takes its side from its neighbours
  wherever it is read from higher derivatives. OCCT 8.0.1 does as Kerf did; Kerf differs from it here.
