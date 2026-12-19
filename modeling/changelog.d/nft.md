### New

- **`NetworkSurface` fitted within its tolerance** (kernel decisions 95401 to 95404): `NetworkSurfaceOptions.Fit =
  NetworkFit.WithinTolerance`, for previews and for curves whose knots don't line up. Each curve is refitted as a cubic
  on knots its family shares, through the points where the curves meet, and the surface is summed on those knots, so it
  has only the fitted curves' poles: six 11-point splines each way give 27 x 15 poles of degree 3 in about 50 ms, where the exact
  surface (the default, `NetworkFit.Exact`, unchanged) is 270 x 270 of degree 9 in about a second. It is measured
  against the curves given and the figure is in the report (`Report.Deviation`, `Report.Exact` false); it is warned of
  (`modeling.network-approximate`, value `fit` 1) and refused past the tolerance (`modeling.network-inexact`, value
  `fit` 1), never built exactly in its place. The fold proof, the ripple warning and `Timeout` apply as to the exact
  surface. A `Tolerance` given is used as given, so a looser one takes fewer poles. Arcs are fitted like any other curve
  (`NetworkFit.ExactElseApproximate` isn't needed). A network with a closed curve (a tube) isn't fitted: it is built exactly, and
  `Report.Exact` says so. With `TangentTo` or `CurvatureTo` the fitted surface places the curves for the fill.
- **One option for how a `NetworkSurface` is made** (kernel decision 95405): `NetworkSurfaceOptions.Fit` is
  `NetworkFit.Exact` (the default), `NetworkFit.ExactElseApproximate` or `NetworkFit.WithinTolerance`.
  `NetworkSurfaceOptions.AllowApproximate`, added earlier in this release's development and never released, is gone:
  write `Fit = NetworkFit.ExactElseApproximate` where it was `AllowApproximate = true`.
- **A network surface's deviation is measured on every span of its curves** (kernel decisions 95404, 95406), the exact
  surface's too: each B-spline's knot spans, and those of the spline under a trimmed or offset curve, however many, with
  every peak refined. A narrow feature between evenly spaced samples (a tooth a thousandth of the curve long) could be
  stepped over before and the surface stated nearer its curve than it was.
