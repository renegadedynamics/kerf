- **`Distance`, `DistanceTo`, `ClosestPoints`, `DistanceToWithClosestPoints` and `Distances` give a point's nearest on a
  face whose extrema OCCT samples** (kernel decisions 10601 to 10605): the reviewer's rational B-spline revolved about
  the axis it touches said 2.1429 to the face for a point 0.00046 from it. Where the kernel can't prove a distance the
  least, they raise its warning `measurement.distance-unproven` (`Warnings`), with the least it may be as `lower`.
