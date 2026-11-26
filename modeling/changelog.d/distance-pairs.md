- **`Distance`, `DistanceTo` and `ClosestPoints` between shapes are right where a spline face is near another shape**
  (kernel decisions 10701 to 10707): a ball touching a revolved spline was 0.12 apart, a gap of 0.05 0.17. A distance the
  kernel can't prove to a thousandth raises `measurement.distance-unproven`.
