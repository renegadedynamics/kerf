### Changed

- **`Kerf.Booleans.SectionCurve` is `SectionPiece`** (decision 94701; new in 0.13.0, so no released code changes): one
  piece of the section of `BooleanOperations.SectionCurves`, in `SectionCurves.Curves`. `SectionCurve` is now
  Kerf.Modeling's object for the whole curve where two faces meet, so `using Kerf.Booleans;` beside
  `using Kerf.Modeling;` leaves no name ambiguous.
