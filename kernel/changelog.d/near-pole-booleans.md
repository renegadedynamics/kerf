- **Booleans of spheres crossing near their poles are right** (decision 5901; OCCT #1766). Two spheres of radius 100,
  1e-3 to 1e-5 apart along x: the cut was refused (decision 5602) and the common and fuse right only to a tolerance grown
  5000 times; along y every Boolean was refused or, at 1e-4 and 1e-5, the common was the whole first sphere; along
  (1, 1, 0) the common was the whole first sphere, passed because a vertex grew to 1.2e-3. The poles and seam of a sphere
  are only where its parameters close, and near the crossing of near-coincident surfaces they lay on the other surface
  within its tolerance, which OCCT took as part of the section. Such a Boolean, wrong, invalid, or right only to a
  tolerance (an edge's or a vertex's) grown past ten times its inputs', where a pole lies on the other input within ten
  tolerances, is now made again with those spheres turned (the same solids, their poles and
  seam away from the crossing): right to the crescent's closed form, along x, y, (1, 1, 0) and posed, for whole spheres,
  caps and spheres cut by a plane, with the new warning `boolean.spheres-turned`
  (`BooleanOperations.BuiltWithSpheresTurned`) and the history from the inputs as given. `BooleanOperations.Turned` (new)
  does it for a result a caller made and checked itself. **What a caller sees:** the result's spherical faces lie on the
  turned spheres, so their seams and poles move: an edge on them may come back split where a new seam crosses it, and the
  old seams and poles are removed in the history. A result the check passes as made is returned untouched: ordinary
  Booleans, a ball inscribed in a box or a filleted box with its box among them, are made as before, at the same cost.
- **A Boolean's claim that one input lies inside the other, or that the inputs barely overlap, is judged by the inputs'
  tolerances where it's tested** (decision 5903): a retry's grown tolerance or fuzzy value, or one loose vertex far away,
  no longer excuses it, and near-coincident inputs are asked more finely. A filleted box moved 1e-5 along its diagonal,
  whose common was the whole box, a ball on its corner patch moved 1e-5 out, cut to nothing, and a common of two spheres a
  hair apart that was a sliver of 9e-10 are now refused or made right.
- **A result whose edges' tolerance the Boolean grew past a tenth of its size is refused** (decision 5902): a hemisphere fused
  with its copy 1e-4 along (1, 1, 1) succeeded with edges at 199, a third of it missing; a ball cut off a box's face 5e-6
  from it, right by volume with edges at two thirds of its size, took a hole that removed nothing. Each is made again or
  refused.
- **A Boolean's simplification never moves a valid result's boundary on near-coincident spheres** (decision 5904): where
  merging faces on a sphere made turned, or near-coincident with another of the shape's spheres, would, the result is returned as made, with the new warning `boolean.not-simplified`
  (`BooleanOperations.NotSimplified`); a cap fused with its copy 1e-3 along y was simplified 1.46 short. **Breaking,
  narrowly:** `HealingOperations.Unify` that would so move a shape's boundary fails `healing.unify-failed`, with what it
  made for `TryGetInvalid`. Other merges are not measured, and cost what they did.
- **A Boolean that ran for hours ends** (decision 5905): a hemisphere fused with its copy 1e-4 along (1, 1, 0) stepped
  the face classifier through 1.7e9 periods of its sphere, past any cancellation; it is now refused in 16 s, and the
  Boolean builder and the solid classifier look at the cancellation more often.
