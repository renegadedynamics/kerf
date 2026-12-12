- **`Patch`: a surface across a closed loop** (decisions 87003 to 87006 and 87008 to 87016; the guide's section 3,
  "Patches: a surface across a closed loop"). `new Patch(boundary, options)` and `Patch.Make` span one closed loop of
  edges, wires or curves, in any order and either way round, with a face: a plane where the loop is planar, the sphere,
  cylinder, cone or torus itself where the loop lies on one (asked tangent all round to its faces, or on a sphere with
  nothing tangent; `PatchConstruction.Quadric`, its seam and poles allowed inside the region,
  `modeling.patch-region-ambiguous` only where faces lie on both sides of the loop or it halves its sphere, the Coons
  patch or the plate wherever else the surface can't be used; on it the loop is held to at least its edges' own
  tolerance), a Coons
  patch (its edges the loop's curves exactly) where it has four sides, a plate otherwise or where
  `PatchOptions.TangentTo` (G1 to faces) or `Points` are asked. `patch.Report` (`PatchReport`) names the construction,
  the sides, the tolerance applied (`AppliedTolerance`: `PatchOptions.Tolerance`, 1e-4 mm, at most 1e-5 times the
  loop's size), the deviation measured both ways (128 points an edge, each local largest refined), the tangent angle
  (0° to 180°, so a patch folded back onto its face reads 180°), each point's distance from the face, and per edge
  given the patch's edge, its deviation, its `TangentAngle` and how it was matched to a face asked tangent
  (`PatchTangentMatch.Same` or `Coincident`). A patch off its boundary past the tolerance fails
  (`modeling.patch-inexact`); within it but past the edges' own tolerance it warns, `modeling.patch-tolerance-raised`,
  with the figure and the patch's edges that carry it, because a grown tolerance carries into every later Boolean; on a
  plate with nothing asked tangent it also gives `inside`, 2.5 times the figure, an estimate of how far inside the plate
  may be from the plate of the exact loop. `patch.Report`'s edges and faces follow the patch as it moves and mirrors, its patch edges the moved patch's own.
  Edge ends meet within a tenth of the applied tolerance. A plate is of degree 3 where a face is asked tangent and of
  degree 2 otherwise, which its boundary determines (the kernel's degree 3 left a C0 plate's middle to rounding), so a
  loop with sharp corners or of three curved sides is often refused as off its boundary: patch it in four-sided parts.
  The face is checked inside against a far finer approximation of its plate (`modeling.patch-inexact` past the
  tolerance), and refused (`modeling.patch-unsettled`, with the figures) where its middle isn't settled: with no
  tangency, a slight bend of the boundary moves it more than 2.5 times as far; asked tangent, built again from finer
  samples, it moves by more than half the tolerance (a point a tangent cap doesn't pass through). `PatchOptions.Timeout`
  (no limit by default) bounds a patch, `modeling.patch-timed-out` past it. New codes: `modeling.patch-not-closed`,
  `-not-one-loop`, `-loop-crosses`, `-degenerate`, `-folds`, `-inexact`, `-unsettled`, `-point-outside`,
  `-not-tangent`, `-corner-overconstrained`, `-tangent-face`, `-failed`, `-timed-out`, `-region-ambiguous` and the warning
  `-tolerance-raised`.
- **`Operations.Enclose`: faces of any surface sewn into one solid** (decision 87007): patches and other faces within
  1e-6 mm, turned outward, and checked before the solid is returned: `modeling.enclose-open` (the free edges),
  `-not-manifold` (edges on three faces or more), `-self-intersects` (faces crossing away from their shared edges,
  which the validity check passes), `-invalid` and `-no-volume`. A closed surface of one face (a sphere, a torus)
  encloses its solid.
