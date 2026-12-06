- **Breaking (loud): a fillet past a convex arc in a plane beside its contour is refused, and `FilletLimit` says so**
  (decision 5804). OCCT built a fillet whose ball can't roll round such an arc: upstream's trefoil slab, lobes of radius
  10, its top loop filleted 10 to 17.75, came back valid and 68 to 1,363 mm³ low, and `MaxFillet` found 17.75. A radius
  past the tightest such arc (or a convex ellipse's tightest curvature) on the contour, by more than the shape's
  tolerance, now fails with `fillet.too-large`, saying the most that fits, each contour judged by its own radius (a
  varying one by its largest); a constant radius within that tolerance above it is taken as the limit, where the fillet
  is right. `FilletLimit` and `FilletSizeLimit` include it, rounded down, so the trefoil's limit is 9.999999645, which
  builds right. A B-spline outline isn't judged yet.
- **A corner shallower than 0.1 radians is rounded or chamfered** (decision 5803; upstream `3f3d32d9f3`). OCCT took
  faces within 0.1 radians as tangent, so such a corner was never rounded, and with other edges the result left it
  sharp without a word. Only an edge stored G1 or more, or tangent within 1e-6 radians, is smooth now, and for a
  fillet of radius r, one within √(8e-7/r) radians, whose fillet would differ from it by under 1e-7, is left out too. A prism or
  revolution codes a profile's corner G1 only within 1e-12 radians (it was 0.1 degree), which changes the smooth edges
  of their meshes and drawings where a profile has such a corner.
- **Breaking (loud): an edge a fillet or chamfer would leave as it is fails it, named** (decision 5802), with the new
  code `fillet.not-rounded` (`FilletOperations.NotRounded`): one that bounds one face only. A smooth
  edge asked for is still left out without a word.
- **A closed fillet's surface no longer carries a C0 knot inside it** where its loop's ends meet G1 but not G2
  (decision 5805; upstream `f2929057ea`).
- Upstream's fixes for a collapsed fillet normal and section (decision 5801, `3f3d32d9f3`) and for the two-corner
  fillet's check of its edge (decision 5806, `9065615d8f`) are taken.
