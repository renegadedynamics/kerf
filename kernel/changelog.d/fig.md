### New: figures that say how sure they are

- **`Kerf.Figure(Value, FigureBasis Basis)`: a stated figure and how it was obtained** (decision 97601). `FigureBasis`
  is `Exact`, `Proved` (an upper bound, rounding counted), `Measured` (the largest a dense, every-span measure found,
  every peak that could reach the largest refined: checked, not a guarantee), `AtLeast` (a coarser search; the true
  largest may be larger) or `Estimate`. `IsBound` is true only for `Exact` and `Proved`; `Max` keeps the less sure
  basis; `default(Figure)` states nothing. `AssuranceClass` (`Exact`, `Proved`, `Measured`, `Unverified`) is
  Kerf.Modeling's, for a whole shape.
- **`Figure.Measured(largest, scale)` states a densely measured figure with its rounding allowance**, and
  `Figure.RoundingAllowance(largest, scale)` is the allowance alone (decision 98701): `RoundingUnits` (32) machine
  epsilons of the scale, the largest coordinate of what was measured, plus `RoundingRelative` (8) of the figure.
