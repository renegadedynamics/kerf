- **`Loft` says when its sections' knots were merged** (`construction.loft-knots-merged`, kernel decision 7901), and its
  result carries the kernel's warnings: sections interpolated by their own chord lengths (`Spline`, `MakeSpline`) give
  the loft every section's knots, which makes everything done with it slower; interpolate them through the same
  parameters (`Edge.MakeSpline`'s `parameters`).
- Smooth lofts are polynomial where OCCT's fit left noise weights, and their check that they enclose something is exact
  where their faces allow it (kernel decisions 7902, 7903): the same shapes to under 1e-8 mm, volumes changed by at most
  the area × 1e-8 (about 1e-12 relative on lofts near the origin), lofts and what's done with them faster.
