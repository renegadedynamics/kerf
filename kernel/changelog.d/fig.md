### Added: Figure, FigureBasis and AssuranceClass (lane FIG)

- **`Kerf.Figure(Value, FigureBasis Basis)`: a stated figure and how it was obtained** (decision 97601). `FigureBasis`
  is `Exact`, `Proved` (an upper bound, rounding counted), `Measured` (the largest a dense, every-span measure found, every
  peak that could reach the largest refined: checked, not a guarantee), `AtLeast` (a coarser search; the true largest
  may be larger) or `Estimate`.
  `IsBound` is true only for `Exact` and `Proved`; `Max` keeps the less sure basis; `default(Figure)` states nothing.
  Nothing says `Proved` yet: proofs say `Measured` until their rounding is audited. `AssuranceClass` (`Exact`, `Proved`,
  `Measured`, `Unverified`) is defined for the shape assurance that follows.

### Changed (breaking): GordonSurface.Deviation is a Figure (lane FIG)

- **`GordonSurface.Deviation` is a `Figure`, basis `Measured`** (decisions 97601, 97602), from a `double`: read
  `.Value` for the number.
