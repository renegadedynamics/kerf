### Changed

- **Fixed: `Section` could lose material, or all of it, with no warning** where the plane's origin was far from the
  object, or where the object was away from the document's origin and the plane leaned (GitHub issue 103, kernel decision
  82801). A section is now whole wherever in the plane its origin lies.
- **Fixed: `Project` could lose part of a face with no warning**, or fail `modeling.nothing-projected`, where the
  workplane's origin was far from what was projected (kernel decision 82801).
- **Fixed: a `Spline` with a tangent changed shape when it was turned** (GitHub issue 104, kernel decision 82802). A
  tangent with no `Weight` now has the same length however the points and it are turned together. **This changes existing
  splines** whose tangent has no weight and lies along no axis, and most splines in space with one along an axis; flat
  splines with tangents along the axes, splines without tangents, and those whose tangents all have weights are the same.
  The tangent becomes one to two times as long, never shorter; the length of the curves tried changed by 1.6% in the
  middle case and 33% at most. A changed spline can bend tighter than before, so a shell or fillet that only just fitted
  may now be refused. To keep the old shape, set the tangent's `Weight` to the old curve's speed at that point, which
  0.12.1 gives as `Derivative(t, 1).Magnitude` on the edge's curve, `t` being the point's parameter.
- **Fixed: a `Spline` through two points with a `TangentTo` or `TangentToFace` condition** took its direction there from
  rounding, or failed with `modeling.spline-tangent-undefined`; it now starts from the line between the points (kernel
  decision 82802).
- **Fixed: `ReferencePoints.Intersections` and `Intersection` could give a crossing half-way round a closed edge**, off
  the face, where the edge crosses the face at its own start (GitHub issue 105, kernel decision 82803). A closed curve
  projected onto faces could also pass as lying on a face it leaves away from its start.
- **Fixed: `Fillet` on a sketch could fill in a hole with no warning, or fail**, where a smooth joint's edges both run
  backwards (GitHub issue 106, kernel decision 82804). A smooth joint is now left alone whichever way its edges run.
