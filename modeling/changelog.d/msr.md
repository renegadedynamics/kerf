### Changed: figures measured on every span, every peak refined (lane MSR)

- **These report figures are now `Measured`, from `AtLeast`** (decision 98702): each is sampled on every knot span of
  every curve and surface it runs along (several points a span) and every local peak is refined, so a narrow feature
  between even samples is found. `ProjectionReport.Deviation` and `SectionCurveReport.Deviation`;
  `LoftReport.PairingDeviation`; `LoftReport.RailReport.Deviation`, `ParameterSpread` and `CurvatureJump`;
  `LoftReport.CenterlineReport.Deviation`; `LoftReport.OvershootReport.Largest` (also where not proved);
  `LoftReport.EndReport.SectionMoved` (still an `Exact` 0 where nothing moved); `BridgeReport.MaxCurvature`;
  `NetworkSurfaceReport.Deviation`, `NetworkCurveReport.Deviation` and `NetworkSurfaceReport.Ripple` of the Gordon
  network, exact or fitted. Values can be slightly larger than before (a peak between the old samples is now found);
  a loft's centerline fit whose refined peak passes its tolerance is refined further rather than accepted.
- **Every `Measured` figure includes a rounding allowance** (decision 98701): 32 ε of the largest coordinate of what was
  measured plus 8 ε of the figure. Near the origin it is negligible (7e-13 mm on a 100 mm part); 1e6 mm from the origin
  about 7e-9 mm, so an exact result far out states its rounding rather than 0. Judgments against a tolerance (a curve's
  or network's refusal, a rail's deviation past 1e-7 mm) use the figure as stated, so a result is never said within a
  tolerance its figure exceeds; whether a curve is `Exact` is still judged on what was found.
- **Still `AtLeast`, by design**: `Opening.Gap` where sewing's sampling of an edge was capped (its message says so).
