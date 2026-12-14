- **A loft along a long, high-degree B-spline centerline no longer hangs** (decisions 90240 to 90242). Inverting the
  centerline's arc length could step off the start of the curve (a clamped spline of degree 9 to 25 and hundreds of
  poles), and the loft then never returned or was refused "straying" millions of mm. The inversion now stays on the
  curve, the centerline's arc length is tabulated to rounding (so lofts there that were refused near 1e-7 mm now build,
  and those still refused say an honest bound), and a parameter off a curve fails as `modeling.loft-failed` instead of
  being evaluated on the curve extrapolated.
