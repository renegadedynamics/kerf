- **Breaking: a shape's checked box says whether it is known** (decision 5051). `CheckedBoundingBox()` returns a
  `ShapeBox` where it returned a `Result<BoundingBox>`: `Kind` is `Known` (the box), `Enclosure` (a finite box that holds
  the shape but may be larger by an amount not known: a face held by its loose box, or a tight box that isn't finite where
  the loose one is) or `Unknown` (no finite box is known to hold it: a damaged face, a spline continued through a zero of
  its weight, a face on a whole plane); `Reason` says why, with the code `measurement.box-fallback` (its value `faces` 0
  where no face fell back and the geometry itself reaches infinity). `Box` throws `measurement.box-unknown`
  (`MeasureOperations.BoxUnknown`, through `Diagnostic.FromException`) where the box isn't known, and `Enclosure` where
  no finite box is: an unknown box is never a figure. **What a caller does:** read `.Box` (or `TryGetBox`) where it read
  `.Value` as a size, `.Enclosure` (or `TryGetEnclosure`) where it needs only a box that holds the shape, and `.Reason`
  where it read `.Diagnostics`. The box is worked out once for a frozen shape at each placement and kept with its
  geometry, safely between threads, and reading it reports nothing to any scope open round it, so its reason reaches
  every reader, not the first. Where it is known it is `BoundingBox()`'s box to the bit.
- **Breaking: `Renderer.DefaultMeshOptions` returns a `Result<MeshOptions>`, and Kerf's mesh defaults cope with a box
  that isn't known** (decision 5052; Swarf's request 66). It took a thousandth of the shape's loose box's diagonal,
  so 3.5e97 for a damaged face whose box is the whole space, meshed with six triangles without a word. Where the box is
  known the figure is today's to the bit; where it is only an enclosure, a thousandth of that; where no finite box is
  known, a thousandth of the extent of the shape's edges, each by its tight box (a rational edge's loose box is its
  control polygon's, which may be far larger), leaving out any edge with no finite box (an infinite line beside a part),
  counted by the warning's `unbounded-edges`; each of the last two with the new warning `meshing.deflection-estimated`
  giving the figure and why, and carrying the box's reason's `faces`; and where no edge has a finite box either, a
  failure with the new `meshing.deflection-unknown`. `shape.Render(camera)` and `ModelNode.ToScene()` carry the warning and the failure.
  `Mesher.EstimatedDeflection` is the rule. **What a caller does:** read `.Value` of `DefaultMeshOptions`, or pass on its
  warning. **Meshes that move:** only those made with the defaults of a shape whose box isn't known; every other mesh is
  as it was.
- **A mesh export judges a part whose box isn't known by its mesh, and says what it wrote** (decision 5054). 3MF, glTF
  and OBJ refused a part whose box is the whole space (a damaged face) as reaching infinity from the origin, though its
  mesh fits; STL, which judges by the mesh, wrote it. Such a part is now judged by its points meshed as the writer meshes
  it, and written, with the box's reason (`measurement.box-fallback`, naming the part); a part that can't be meshed (a
  face on a whole plane) fails with its meshing's error rather than being refused as out of range. And the glTF, 3MF and
  OBJ writers now say a part's faces the mesher reports it couldn't mesh, `meshing.faces-not-meshed`, as STL's did: they
  wrote such a part with a face missing without a word, whatever its box. A face the mesher left without triangles
  without reporting it (the revolved offset of a cusp) is said since decision 5201. The triangles written are unchanged.
- **Every reader of an evaluated grid refuses an empty one** (decision 5053). A grid evaluator gives an empty grid where a
  point can't be evaluated (an offset whose normal isn't defined there); the extrema of a curve and a surface
  (`GenExtCS`), of two surfaces (`GenExtSS`) and of a point and a curve, the intersections' polyhedra and Gordon's
  fallback indexed past it, an index fault reported as a bug (`engine.fault`). Each now refuses with an undefined value,
  as the boxes and the projection of a point on a surface did (decision 12701).
