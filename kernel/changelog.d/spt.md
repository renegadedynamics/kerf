### Fixed: Booleans refused, or wrong, by where a seam lay (lane SPT, issues 233, 234, 236, 241, 242, 244 and 248)

- **Fixed: many cuts, unions and commons of curved solids were refused (`boolean.section-edge-lost`, `kerf.invalid-result`)
  because a seam or a pole ran by the crossing** (decision 87401): a ball on an oval bar's end or half in a bar's side, a ring
  and a shank as thick as its tube, a ball by a cone's rim. Where every other way of making one again fails, it is now made
  with the seams of the inputs' curved faces moved away from where they cross, and given only where points in both inputs prove
  it right. **New warning `boolean.retried-with-seams-turned`** (`BooleanDiagnostics.RetriedWithSeamsTurned`): such a result's
  curved faces have their seams elsewhere.
- **Fixed: four ball feet joined to a drum together were refused, where one after another they were right** (issue 244;
  decision 87402). A cut or union of several tools that comes out wrong is made with half of them, then with the rest. **New
  warning `boolean.retried-one-after-another`** (`BooleanDiagnostics.RetriedOneAfterAnother`).
- **Fixed: a cut could lose part or all of its tool with nothing said, under an edge or a vertex of very large tolerance**
  (decision 87403): 8% of a small ball cut from a tube (now right), and all of a cone's tip on a
  ring's side (now refused). How loose is too loose is by the size of the smallest input
  or of the faces beside the edge, so a small tool on a large body is looked at too (decision 87407). Where points say such a
  result is wrong it is made again as above, and the better one given; or it fails (`kerf.invalid-result`). One wrong by very little beside what
  the operation changes is given with the warning `boolean.tolerance-grown`, which says by about how much.
- **Fixed: a union could lose whole solids with nothing said where one side held several** (decision 87406): a plate with a
  ball touching it, joined to a rod through the ball, lost the ball. Crossings between a union's tools are now looked at too,
  and unions, cuts and commons of several solids are checked at points on those solids' faces.
  Of 21,000 sums and cuts of 3 to 5 ordinary solids that often touch, 304 were silently wrong and 1,058 refused; now none
  is wrong and 22 are refused.
- **A Boolean whose solids couldn't be built, or that met a point it couldn't place, is made again** as other failed ones are
  (decision 87405), called from Kerf.Modeling too.
- **A Boolean that is refused after all takes longer to say so**, since more is tried first. One that is right as made
  costs what it did.
- **Fixed: `Distance` could say a point or an edge was off a round face it lies on**, by up to 0.56 on a hole's wall
  (decision 87408): where a face joined by a clean is more than one turn wide in its surface's parameters, as a hole from
  a tube's bore has.
- **Fixed: `Solid.Classify` could say a point in an open hole was inside the part** (decision 87409): up to 2.9% of the points about
  a hole's mouth, where the hole ran from a tube's bore along its x axis and the wall had been joined by a clean.
