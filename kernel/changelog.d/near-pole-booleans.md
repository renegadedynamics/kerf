- **Booleans of spheres crossing near their poles are right** (decision 5901; OCCT #1766). Two spheres of radius 100,
  1e-3 to 1e-5 apart along x: the cut was refused (decision 5602) and the common and fuse right only to a tolerance grown
  5000 times; along y every Boolean was refused or, at 1e-4 and 1e-5, the common was the whole first sphere; along
  (1, 1, 0) the common was the whole first sphere, passed because a vertex grew to 1.2e-3. The poles and seam of a sphere
  are only where its parameters close, and near the crossing of near-coincident surfaces they lay on the other surface
  within its tolerance, which OCCT took as part of the section. Such a Boolean, wrong, invalid, right only to a tolerance
  (an edge's or a vertex's) grown past ten times its inputs', or saying one input lies inside the other, where a pole lies
  on the other input within ten tolerances, is now made again with those spheres turned (the same solids, their poles and
  seam away from the crossing): right to the crescent's closed form, along x, y, (1, 1, 0) and posed, for whole spheres,
  caps and spheres cut by a plane, with the new warning `boolean.spheres-turned`
  (`BooleanOperations.BuiltWithSpheresTurned`) and the history from the inputs as given. `BooleanOperations.Turned` (new)
  does it for a result a caller made and checked itself. **What a caller sees:** the result's spherical faces lie on the
  turned spheres, so their seams and poles move: an edge on them may come back split where a new seam crosses it, and the
  old seams and poles are removed in the history. Ordinary Booleans cost the same.
- **A Boolean's claim that one input lies inside the other is judged by the inputs' tolerances** (decision 5903): a
  retry's grown tolerance or fuzzy value no longer excuses it. A filleted box moved 1e-5 along its diagonal, whose common
  was the whole box, and a ball on its corner patch moved 1e-5 out, cut to nothing, are now refused.
- **A Boolean's simplification never moves a valid result's boundary** (decision 5904): where merging faces would, the
  result is returned as made, with the new warning `boolean.not-simplified` (`BooleanOperations.NotSimplified`); a cap
  fused with its copy 1e-3 along y was simplified 1.46 short. **Breaking, narrowly:** `HealingOperations.Unify` that would
  move a shape's boundary fails `healing.unify-failed`, with what it made for `TryGetInvalid`.
- **A Boolean that ran for hours ends** (decision 5905): a hemisphere fused with its copy 1e-4 along (1, 1, 0) stepped
  the face classifier through 1.7e9 periods of its sphere, past any cancellation; it is now refused in 16 s.
