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
- **An approximation kept further off than its tolerance is said** (decision 11303): where the engine keeps an
  approximation past its tolerance with no exact form to fall back on (an offset curve converted to a B-spline in
  healing, the last approximation of a surface conversion, a swept surface past the sweep's `Tolerance`), the operation
  (any that runs on the kernel's engine, and `Step.Write`) succeeds with the warning `geometry.conversion-inexact`, the
  worst's distance as `largest` and its tolerance as `tolerance`. Where an exact form exists (a conic, a Bézier, a joined
  curve, the surface before smoothing), the routines that kept OCCT's approximation whatever its error now keep it only
  within its tolerance, by its own error, and the exact form otherwise: OCCT's "done" is given when it stops cutting,
  within or not (an offset curve "done" 0.24 off when asked for 1e-7), which decision 3212's conic fixes relied on. No
  ordinary case tried meets the warning; results are the same where approximations were within.
- Tests only: the reliability tests' scenarios and the corpus's cases, each run in a process of its own, end when the
  test process that started them has gone, so a case that spins isn't left running after a killed run (decision 11304).
- **Breaking: `DistanceResult.Allowance` is what the method that settled the distance proves** (decision 11305): the
  deflection (1e-7 by default), or twice the classifier's margin (2e-7) where a solid is measured, where the near pairs
  are settled in closed form (planes, lines and circles but skew circles, spheres, cylinders by their axes, coaxial
  cylinders and cones, a point against a face), and up to a thousandth of the value where a search or an iteration
  proves only that share (free-form faces, spline edges, most pairs with a cone, two skew circles). It was a thousandth of the value whatever
  settled it, so a pin 0.2 inside a hole, exactly, was 0.2 give or take 0.0002. **What a caller does:** nothing, unless
  it relied on the allowance being at least a thousandth: a clearance compared with the allowance is now decided where
  it is exact.
- **A point on a cone's axis below its apex is inside the cone** (decision 11307): the solid classifier read it as
  outside, at any tolerance, so `Solid.IsInside` was false there and a vertex there was its distance to the side from the
  cone, not 0. Where every line the classifier tries from a point fails, it now tries lines in 40 fixed and spiral
  directions, each read only where its crossings enter and leave the solid in turn; where those disagree, or none can
  be read and the winding number of a mesh near enough to the point would be past its budget, the point is undecided
  (`measurement.classification-unknown`, saying why). A point is no longer read as outside because every line from it
  failed. The mesher's budget (`MeshOptions.MaxTriangles`) now stops a B-spline face's refinement as it grows, not after.
- **Breaking: an approximation is within its tolerance only where that is proved** (decision 11306): the kernel's
  approximators bound their fit's distance from what it stands for, by the fit's and a B-spline source's polynomial
  pieces, or by bounds on an analytic or offset source's derivatives, and keep it only where that bound is within the
  tolerance, falling back to the exact form where there is one; where there is none, the operation warns
  `geometry.conversion-inexact` with the bound as `largest`, or, for a source whose derivatives can't be bounded (a
  projection), that the fit couldn't be proved within its tolerance, without `largest`. A narrow bump that the measure
  before sampled past (a degree-5 B-spline's) is found. `GeometryOperations.ToBSpline` with its default options
  approximated an offset curve within a fixed 1e-4 whatever the tolerance asked (6.4e-5 off for 1e-7); it now comes
  within the tolerance or fails. Every public operation watches for these, so the warning always reaches the result.
  A line, a conic or an elementary surface is proved by the linear equation it satisfies, in milliseconds.
  **What a caller does:** expect the warning where a loss of accuracy was silent; the suites meet none.
- **A fillet's corner filling further from its edges than their tolerance is said** (decision 11306): the corner of
  three or four edges filled by OCCT's constrained filling has its distance from its boundaries proved, and the fillet
  warns `geometry.conversion-inexact` where it is past their tolerance or can't be proved within it.
