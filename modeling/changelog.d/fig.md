### Changed (breaking): report figures are Figures, with their basis (lane FIG)

- **Every report figure that states how far a result is from what was asked is now a `Figure`** (`Value` and `Basis`,
  decisions 97601, 97602), from a `double`: read `.Value` for the number, `.Basis` for how sure it is. `Measured`:
  `PatchReport.Deviation` and `CurvatureError`, `PatchEdgeReport.Deviation` and `CurvatureError`,
  `NetworkSurfaceReport.Deviation` and `CurvatureError`, `NetworkCurveReport.Deviation` and `CurvatureError`,
  `LoftReport.EndReport.CurvatureFromRequested`, `CurvatureAlongSection` and `CurvatureFromRequestedBound` (the last a
  proved bound, said `Measured` until its rounding is audited), `Opening.Gap` (`AtLeast` where its sampling was
  capped). `AtLeast`: `ProjectionReport.Deviation`, `SectionCurveReport.Deviation`, `LoftReport.PairingDeviation`,
  `LoftReport.RailReport.Deviation`, `ParameterSpread` and `CurvatureJump`, `LoftReport.CenterlineReport.Deviation`,
  `LoftReport.OvershootReport.Largest` (`Measured` where `Proved`), `LoftReport.EndReport.SectionMoved` (an `Exact` 0
  where nothing moved), `BridgeReport.MaxCurvature` (an `Exact` 0 for a line) and `NetworkSurfaceReport.Ripple`, now
  null rather than NaN for the variational fill. `Estimate`: `LoftReport.RailReport.Strain`. A figure at a point (a
  bridge's end `Gap`), a list of point distances (`PointDeviations`), a smallest figure (`TightestRadius`) and an
  applied tolerance stay `double`s.
- **`Enclose`'s refusal no longer says an opening is "at most" a gap from another**: it says the gap "at its widest
  (the largest measured …)", or "at least" where the sampling was capped (decision 97601).
