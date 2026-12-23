### New: curves on faces, and where faces meet

- **`ProjectedCurve`** (kernel decisions 94701 to 94705): a curve (an edge, a wire or a curve object) projected onto
  faces, along a direction (`ProjectionOptions.Direction`, both ways) or square to them (the default), as one edge.
  Where it leaves the faces the curve ends (`Report.Start`, `Report.End`); where it falls into separate curves (front
  and back of a cylinder, a gap) `Near` chooses one, or they are refused with each curve shown
  (`modeling.intersection-count`, value `branches`). The edge is a cubic B-spline, one piece per face and per edge
  given, measured afresh against the true projection (`Report.Deviation`): unless exact it warns
  `modeling.curve-approximate` with the figure, and past its tolerance it is refused (`modeling.curve-inexact`). Nothing
  on the faces is `modeling.projection-misses`. It never crosses a hole or gap longer than about twice the tolerance.
  About 13 ms for a circle onto a plane or a cylinder.
- **`SectionCurve`** (decisions 92502, 94701 to 94705): `SectionCurve.Make(faceA, faceB)` is the curve where two faces
  meet, its pieces joined, measured by its distance to the true curve; `Near` chooses among several. Faces that only
  touch, lie on each other, or meet too nearly tangent to place the curve are refused (`modeling.intersection-tangent`).
  `SectionCurve.FromViews(curveA, directionA, curveB, directionB)` makes the 3D curve that looks like a plan from one side
  and an elevation from the other; `Report.Start` and `End` say how much of the first view it covers. About 3 ms for a
  plane through a sphere and 14 ms for a plan circle with an elevation line.
- Both take a `Tolerance`; null for `max(1e-6, 1e-5 × size)`. **`modeling.curve-tolerance-unmet`** (97804, 98704): a curve
  asked tighter than it reaches, but within the default, is given as close as it reaches, with this warning.
- Far from the origin they are as accurate as at it; a tolerance finer than the coordinates can hold (1.1e-6 at 1e8) is
  refused `modeling.curve-inexact`, naming that floor (97901, 97902).
- The guide's **bridge surface** recipe, a `SurfaceLoft` with `Curvature` ends on two faces, is tested between curved
  faces: G2 to 1e-15.
