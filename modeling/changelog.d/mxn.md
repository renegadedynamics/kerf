### Changed (lane MXN)

- **`NetworkSurface` now builds networks of mixed weights exactly** (kernel decision 96101): polynomial sections with
  rational rails (or the reverse), and arcs of different spans such as great-circle arcs on a sphere, which it refused as
  inexact (`modeling.network-inexact`) or fitted only with `Fit = NetworkFit.ExactElseApproximate`, now come back exact, within rounding of
  every curve. The surface is of higher degree than an all-polynomial network's.
