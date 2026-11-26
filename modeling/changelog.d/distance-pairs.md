- **`Distance`, `DistanceTo` and `ClosestPoints` between shapes are right where a spline face is near another shape**
  (kernel decisions 10701 to 10716): a ball touching a revolved spline was 0.12 apart, a gap of 0.05 0.17. A distance the
  kernel can't prove to a thousandth raises `measurement.distance-unproven`.
  Analytic fits OCCT sampled are right too: a ball in a toroidal race was 0.010 for 0.050, a pin on a torus and nearly
  parallel cylinders read touches of 2.4e-5. A distance is proved to the deflection or a thousandth of it, whichever is
  more: compare clearances with that (the kernel's `DistanceResult.Allowance`).
- **`DistanceTo` from a point on an edge by its end is 0** (kernel decision 10715): it gave the vertex's distance, up to
  1e-7. A point past an edge's end is its distance from the end, within the vertex's tolerance too.
