- **A shell, `Thicken`, `Sweep` of a face and a tapered `Extrude` now keep a record, so `Faces(Select.New)`,
  `Select.Last` and "made by" answer through them** (Swarf's request 27(a), the rest; decision 32710). Each failed
  with `modeling.no-history`, and "made by" through a shell (`Offset` with `Openings`) with `modeling.made-by-unknown`,
  because the kernel kept what it was given as copies it named nowhere. Now a shell's new faces are its inner walls
  and floor, a thickening's or a sweep's or a taper's all but the face it started from (the far face and the walls),
  as an extrusion's always were; through a shell, a face is its maker's (the walls it keeps, and those offset from them,
  as for a solid's `Offset`). A record that doesn't say where every vertex, edge and face of what the operation keeps
  went is dropped rather than kept, so the answer is still `modeling.no-history` where that happens: a face thickened
  both ways, a taper made by the loft it falls back on, a multi-section sweep or a sweep of curves.
- **`Selector.Step` has a step for each selection that takes plain values** (API review row 28; decision 32711): new
  `NotOfGeomType`, `OfConvexity`, `NotOfConvexity`, `NotParallelTo`, `ParallelToPlane`, `NotParallelToPlane`, `Between`,
  `WithValue`, `WithoutValue`, `OrderByAxis`, `OrderByKey`, `OrderByDistanceTo` and `GroupByConvexity`, so a selection
  such as `Edges().Where(Convexity.Concave).Between(Axis.Z, 0, 5)` can be kept as a value and applied again. Each writes
  itself as the C# of its call. New public API.
- **Breaking (small): `Selector.ParallelTo` gains `Tolerance`, and `Selector.GroupByAxis` and `Selector.GroupByKey`
  `Digits`**, each an optional last parameter defaulting to the selection's own default, so `new
  Selector.ParallelTo(Axis.Z)` and its text are unchanged; a caller that deconstructs one gets the extra value. An axis
  other than `Axis.X`, `Y` or `Z` is now written as C# (`new Axis(new Point3D(…), new Vector3D(…))`), where it was
  written as the axis's description.
- **A shell open on two faces side by side names the pieces of the edge between them** (decision 32712). The box's
  edge between a shell's two adjacent openings is left in pieces under the walls that cross it; they are now the
  box's edge, modified, where the record called them new and the shell's. A record of a shell, `Thicken`, `Sweep` or
  tapered `Extrude` that leaves any piece of what the operation was given unnamed is dropped, so the answer is
  `modeling.no-history` rather than a wrong list.
- **`Selector.Apply` fails with `modeling.selector-not-applicable` where a step's measure isn't written for a shape**
  (decision 32712), such as `OrderBy(ShapeKey.Length)` over a cylindrical face, which threw `NotImplementedException`.
  A group step past the groups selects nothing, where its text run as C# throws: said in `Selector.Step`'s remarks.
