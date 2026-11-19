- **`Extrude`, `Revolve`, `Sweep` and `Thicken` of something with no faces fail, where they gave an empty part as a
  success** (Swarf's request 12). **A behaviour change:** a sketch holding only a point, extruded by 5, was a success of
  volume 0 with no diagnostic; it now fails with the new `modeling.no-faces` (`ModelingDiagnostics.NoFaces`): "There's
  nothing to extrude: no faces were given, only 1 vertex.", carrying the vertex. The same for a curve given to
  `Extrude` or `Thicken`, and for points given to `Revolve` or `Sweep` (a curve still sweeps into a face). `Loft` with
  such a section fails the same way ("There's nothing to loft through: section 2 of 2 has no faces, only 1 vertex."),
  where it threw `ArgumentException` "More than one wire is required". Nothing at all (an empty sketch, no faces in a
  list) still gives an empty part, and a sketch's faces with loose points beside them extrude as before, the points
  left out.
- **A fillet or chamfer of a shape that mixes dimensions fails, where it threw `ArgumentException` "Invalid object
  dimension"** (Swarf's request 12): the corners of a sketch's faces with a loose point beside them fail with the new
  `modeling.mixed-dimensions` (`ModelingDiagnostics.MixedDimensions`), "Can't fillet a shape that mixes 1 face with 1
  vertex: a fillet works on shapes of one dimension. Fillet the faces on their own.", carrying the point; a sketch of
  points alone fails with `modeling.no-faces`.
- **Edges or faces from another copy of the part fail with the new `modeling.foreign-selection`
  (`ModelingDiagnostics.ForeignSelection`), carrying them.** `Chamfer` threw `InvalidOperationException` "Sequence
  contains no elements"; it now fails with "The 12 edges to chamfer aren't the shape's own: they were taken from
  another shape, or from another copy of this one. Select them from the shape itself.", and the same for a reference
  face. **Behaviour changes:** `Fillet` failed with `kernel.invalid-argument`, "operation failed: An edge isn't one of
  the shape's.", and now fails with this code and message (the shape's own `Fillet` method throws `ModelingException`,
  an `InvalidOperationException`, where it threw an `ArgumentException`); `Draft` threw `ArgumentException` "All faces
  must share the same topological parent (a Solid)", and now fails; and `Offset` with an opening that isn't a face of
  the objects offset, which it left out without a word (a box offset by −1 came back closed, 512 where it should have
  been open, 424), now fails.
