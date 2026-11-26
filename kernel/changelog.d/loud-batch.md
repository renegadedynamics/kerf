- **`meshing.deflection-exceeded` says whether the mesh is off or only may be, as a value** (decision 11301): `proven` is
  1 where a point is proven further from the surface than the deflection (the message's "is further") and 0 where only
  the bound couldn't confirm the mesh within it ("may be further"). The warning and its other values are unchanged.
- **Breaking: a point just inside a solid is no distance from it** (decision 11302). A vertex up to 0.001 inside a solid
  was given its distance to the boundary, up to 0.00099, as OCCT classifies with that tolerance; it is now 0, with
  `IsInnerSolution` true and the vertex as the solution (29 of 43 points just inside a rational revolution, and 4 of 6
  just inside a box, were given their depth). Where the classifier can't decide a vertex that near, the distance comes
  with `measurement.distance-unproven`, `lower` 0. **What a caller does:** nothing, unless it read a small distance or
  `IsInnerSolution` false as two shapes not overlapping: shapes overlapping by less than 0.001 are now inner at 0.
  Touching shapes are as before.
