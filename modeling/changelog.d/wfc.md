### New

- **`ProjectedCurve`** (kernel decisions 94701 to 94705): a curve (an edge, a wire or a curve object) projected onto
  faces, along a direction (`ProjectionOptions.Direction`, both ways) or square to them (the default), as one edge. The
  projection is traced along the curve: where it leaves the faces the curve ends there (`Report.Start`, `Report.End`),
  and where it falls into separate curves (front and back of a cylinder, a gap) `Near` chooses one or they are refused
  with each curve shown (`modeling.intersection-count`, value `branches`). The edge is a cubic B-spline, one piece per
  face and per edge given, joined with corners where they meet, refined against the true projection and measured afresh
  (`Report.Deviation`); unless exact it warns `modeling.curve-approximate` with the figure, and past its tolerance it is
  refused (`modeling.curve-inexact`). Nothing on the faces is `modeling.projection-misses`. Each piece is checked on its face by the kernel's certified
  meetings, so it never crosses a hole or gap longer than about twice the tolerance. About 13 ms for a circle onto a
  plane or a cylinder.
- **`SectionCurve`** (decisions 92502, 94701 to 94705; the owner's name for what the design note called
  `IntersectionCurve`): `SectionCurve.Make(faceA, faceB)` is the curve where two faces meet, from the kernel's
  `BooleanOperations.SectionCurves`, its pieces joined, measured by its distance to the true curve (Newton onto both
  faces at once); `Near` chooses among several. Faces that only touch, lie on each other, meet too nearly tangent to
  place the curve, or are tangent along a curve the kernel doesn't give in closed form, are refused
  (`modeling.intersection-tangent`). `SectionCurve.FromViews(curveA, directionA, curveB, directionB)` is the two-view
  curve: a plan and an elevation make the 3D curve that looks like each; `Report.Start`/`End` say how much of the first
  view it covers. About 3 ms for a plane through a sphere and 14 ms for a plan circle with an elevation line.
- Both take `Tolerance` (default 1e-4 mm, or 1e-5 of the size if smaller) and `Timeout` (`modeling.curve-timed-out`).
- The **bridge surface** recipe in the guide (a `SurfaceLoft` with `Curvature` ends on two faces) is now tested between
  curved faces, measured independently: G2 to 1e-15.
