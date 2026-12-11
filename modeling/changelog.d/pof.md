- **Breaking: a silent result made right. `Face.IsInside(point, tolerance)` is true where the point's distance from the
  face is at most the tolerance** (kernel decision 89201). It classified the face as a solid, whose ray walks only the faces
  of shells, so a point more than 1e-12 off the face was outside it whatever the tolerance: a point 1e-9 off a cylinder's
  side was outside it at a tolerance of 1e-3, and at sizes of 1e4 and more a face's own `PositionAt` points and centre
  could be outside it from rounding alone. A point within an edge's or vertex's own tolerance of it is inside, even where
  that is wider than the tolerance. A face wrapped in a shell of its own keeps the old test (`Shell.IsOnFace`), so it and
  the face alone can differ by up to the tolerance. build123d's `Face.is_inside` has the same fault and still has it:
  Kerf differs.
- `Operations.FullRound` on a face far from the origin no longer refuses it as lying outside the face: a 20 × 10
  rectangle turned 30° and 20° at (3e4, 2e4, 1e4) is rounded (area 189.26991), where it was refused with
  `modeling.no-solution` (kernel decision 89201). The same holds for the other checks that ask whether a point is on a
  face: a hole's start face, a full round's holes and boundary, and the history's test that a piece lies on what it came
  from, which may now keep a record it dropped (saying `Select.New` didn't know).
- An inward offset or shell whose flat faces meet says `offset.faces-meet` far from the origin too (kernel decision 89202).
