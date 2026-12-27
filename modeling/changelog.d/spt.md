### Fixed: Booleans refused, or wrong, by where a seam lay (lane SPT, issues 233, 234, 236, 241, 242, 244 and 248)

- **Fixed: `Add`, `Subtract` and `Intersect` of curved parts were often refused because a seam or a pole ran by the crossing**,
  and `Add` of several parts given together where one after another they were right (kernel decisions 87401, 87402 and 87405).
  The result then carries the warning `boolean.retried-with-seams-turned` or `boolean.retried-one-after-another`.
- **Fixed: `Subtract` and `Add` could lose part or all of a small tool with nothing said**, under an edge or a vertex of very
  large tolerance (kernel decisions 87403 and 87407), however large the body. It is now kept, or the operation fails, or, where very little
  is wrong or nothing can tell, the result carries the warning `boolean.tolerance-grown`, which says by about how much.
- **Fixed: `+` could lose whole solids with nothing said** where a part had several, as a ball that only touches a plate does
  (kernel decision 87406).
- **Fixed: `Intersect` could give a part with a negative volume** (issue 234; kernel decision 87404): an oval bar and a ring
  through its side came out at -2.07 for 96.62, spoilt by a second clean of a right result.
- **Fixed: distances to the wall of a hole drilled from a bore could be wrong with nothing said** (kernel decisions 87408
  and 87409): a point on the wall read as up to 0.56 off it, and points in the open hole as inside the part.
