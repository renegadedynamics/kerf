### Breaking changes: report figures are Figures, with their basis

- **A report's figure that states how far a result is from what was asked is now a `Figure`** (`Value` and `Basis`,
  decisions 97601, 97602), from a `double`: read `.Value` for the number, `.Basis` for how sure it is. They are
  `PatchReport.Deviation`, `PatchEdgeReport.Deviation`, and in `LoftReport` `PairingDeviation`, the rails' `Deviation`,
  `ParameterSpread`, `CurvatureJump` and `Strain`, the centerline's `Deviation`, `Overshoot.Largest`, and the ends'
  `CurvatureFromRequested`, `CurvatureAlongSection`, `CurvatureFromRequestedBound` and `SectionMoved`. A list of point
  distances (`PointDeviations`), a smallest figure (`TightestRadius`) and an angle stay as they were.
- **The basis** is `Measured` (sampled on every knot span of every curve and surface it runs along, every local peak
  refined; decisions 98702, 98704), but for a rail's `Strain`, an `Estimate`; `Overshoot.Largest`, `Proved` where every
  cell of the loft is proved to keep within its sections (99004); a `SectionMoved` where nothing moved, an `Exact` 0; and
  an `Opening.Gap` whose sampling was capped, `AtLeast`. `Measured` is the largest found, never a guarantee.
- **A `Measured` figure includes a rounding allowance** (decision 98701): 32 ε of the largest coordinate of what was
  measured plus 8 ε of the figure. It is 7e-13 mm on a 100 mm part, and about 7e-9 mm 1e6 mm from the origin, so an
  exact result far out states its rounding rather than 0. Figures can be larger than 0.12.1's, as a peak between the old
  samples is now found; judgments against a tolerance use the figure as stated.
