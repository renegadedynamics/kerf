### Fixed

- **A STEP file of a closed rational B-spline surface or curve whose end weights differ read back as another shape,
  silently** (decisions 95701, 95702): a loft joined round its loop (its closing edge weighted 1 to 3.06) written to STEP
  and read back was 6583.89 where it is 6470.58, valid, with only a transfer warning "Surface forced to be periodic".
  The reader makes closed curves and surfaces periodic, as OCCT's does, by dropping the last pole or row; it now does so
  only where the periodic form is the same geometry, and otherwise keeps the curve or surface as the file has it.
  Circles, conics and other closed splines whose end weights agree still read periodic. The same assumption in
  `UnifySameDomain` (`Simplify`, and the simplify after a Boolean) made a fuse of such a loft's two halves the same
  wrong solid; that fuse is now refused as not valid (a known limit: loud, not yet right), and unsimplified it is the
  loft.
