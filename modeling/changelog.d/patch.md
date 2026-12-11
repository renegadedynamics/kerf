- **`Patch`: a surface across a closed loop** (decisions 87003 to 87006 and 87008 to 87011; the guide's section 3,
  "Patches: a surface across a closed loop"). `new Patch(boundary, options)` and `Patch.Make` span one closed loop of
  edges, wires or curves, in any order and either way round, with a face: a plane where the loop is planar, a Coons
  patch (its edges the loop's curves exactly) where it has four sides, a plate otherwise or where
  `PatchOptions.TangentTo` (G1 to faces) or `Points` are asked. `patch.Report` (`PatchReport`) names the construction,
  the sides, the tolerance applied (`AppliedTolerance`: `PatchOptions.Tolerance`, 1e-4 mm, at most 1e-5 times the
  loop's size), the deviation measured both ways (128 points an edge, each local largest refined), the tangent angle
  (0° to 180°, so a patch folded back onto its face reads 180°), each point's distance from the face, and per edge
  given the patch's edge, its deviation, its `TangentAngle` and how it was matched to a face asked tangent
  (`PatchTangentMatch.Same` or `Coincident`). A patch off its boundary past the tolerance fails
  (`modeling.patch-inexact`); within it but past the edges' own tolerance it warns, `modeling.patch-tolerance-raised`,
  with the figure and the patch's edges that carry it, because a grown tolerance carries into every later Boolean.
  Edge ends meet within a tenth of the applied tolerance. A plate is made at degree 2 where the loop lies near a conic
  (a ring) or has no corners, where the kernel's degree 3 leaves its inside to rounding, and is refused
  (`modeling.patch-unsettled`, with the figures) where its middle isn't settled by the boundary: built again from
  finer samples, it moves, or a slight bend of the boundary moves it more than 2.5 times as far. Waved rings, stars of
  bowed curves and caps of five sides or more are refused unless given `Points` or `TangentTo`. `PatchOptions.Timeout`
  (no limit by default) bounds a patch, `modeling.patch-timed-out` past it. New codes: `modeling.patch-not-closed`,
  `-not-one-loop`, `-loop-crosses`, `-degenerate`, `-folds`, `-inexact`, `-unsettled`, `-point-outside`,
  `-not-tangent`, `-corner-overconstrained`, `-tangent-face`, `-failed`, `-timed-out` and the warning
  `-tolerance-raised`.
- **`Operations.Enclose`: faces of any surface sewn into one solid** (decision 87007): patches and other faces within
  1e-6 mm, turned outward, and checked before the solid is returned: `modeling.enclose-open` (the free edges),
  `-not-manifold` (edges on three faces or more), `-self-intersects` (faces crossing away from their shared edges,
  which the validity check passes), `-invalid` and `-no-volume`. A closed surface of one face (a sphere, a torus)
  encloses its solid.
