- **What a step made, asked of an object made from it through any number of later steps: `FacesMadeBy`, `EdgesMadeBy`
  and `VerticesMadeBy`** (Swarf's request 27; decisions 32701 to 32706). New public API on every object
  (`ModelShape`), naming the step by the object it made, or several for a feature made by several operations:
  `rounded.FacesMadeBy([boss, joined])`. Each object now knows who made each of its faces, edges and vertices, worked
  out as its operation ran, so the answer needs none of the objects in between. The owner's rulings decide who made
  what: a face is credited to the step that made it, not to a Boolean that combined it; a join or an intersection makes
  only what it truly creates, whichever operand is which; a cut makes what its tool leaves (a pocket's walls and floor);
  an extrusion, revolution, loft, sweep or thickening makes all of its result; a mirror's or a pattern's copies are its
  own, each remembering what it copies. `MadeByIncluding` (flags) adds faces merged from two steps (`Shared`), faces a
  later step generated from what the step made (`Generated`, a fillet's rounds) and copies (`Copies`). A merged face
  left out is said, as the new warning `modeling.made-by-shared` (`ModelingDiagnostics.MadeByShared`) carrying it. An
  answer that can't be given is a failure, never an empty list: `modeling.no-history` where an object has no record,
  the new `modeling.made-by-unknown` (`MadeByUnknown`) where the way from the step passes an operation that recorded
  nothing or an object given as a kernel shape, carrying the sub-shapes that might be the step's, and the new
  `modeling.not-in-history` (`NotInHistory`) where the object isn't known to have been made through the step.
- **`ModelShape.Trace(subShape, maker)`: the sub-shape of an earlier object that a vertex, edge or face came from**
  (Swarf's requests 22 and 27). Through every step since, however the part has been moved or turned; tracing an edge's
  vertices says which end is which. A vertex, edge or face: a solid, shell, wire or compound throws
  `ArgumentException`. New public API.
- **`edge.MeetsSmoothly(other)`: whether two edges share an end and run on into each other without a corner, whichever
  way each runs** (Swarf's request 20; decision 32707). New public API. **A fix:** `ConnectedEdges(parent,
  ContinuityLevel.C1)` (and `C2`) graded continuity only of edges running one into the next, so two smooth edges that
  both ended at their vertex read as a corner and were quietly left out; it now finds them.
- **Breaking: `Faces(Select.New)`, `Edges(Select.Last)` and their kin return a `Result<ShapeList<T>>`, and an object
  with no record fails with `modeling.no-history`** (API review row 29, decided by the owner; decision 32705). It
  selected nothing and raised a warning into any open scope, so "unknown" read as "none". A caller adds `.Value` where
  the object is known to have a record (an object, a Boolean, an extrusion), or reads the result's `Error`.
  `Select.All` is gone: all of an object's faces are `Faces()`, with no argument. `Wires(Select)` on `ModelShape` and
  `Curve` follows suit.
- **Breaking: `Part.Add`, `Subtract` and `Common` (and `Sketch`'s and `Curve`'s) take `params IEnumerable<IShape>`,
  and `Part + Part`, `Part - Part` and `Part & Part` (and `Sketch`'s and `Curve`'s) have their own operators**
  (decision 32704). So an object given keeps who made its faces; a kernel shape still can be given, and brings no
  record. A caller passing a single object or shape needs no change; one passing an `IEnumerable<Shape>` to the
  `params` form calls the generic `Add<T>` instead, unchanged. A caller who wrote `part + (Shape)other` to reach the old
  operator gets the same shape, with what came from `other` unknown to `FacesMadeBy`.
- **Breaking, a behaviour change: `IEnumerable<Location> * part` (and `IEnumerable<Plane> * part`) make copies by one
  pattern step** (decision 32703): `FacesMadeBy` credits their faces to the pattern, each remembering what it copies,
  where they were the original's. The shapes are unchanged. `location * part` still moves it.
- **Breaking: `Fillet`, `Chamfer` and `Draft` take their explicit target as an `IShape`** (decision 32704), so a `Part`
  given keeps who made its faces whatever list of edges or faces is given with it. A caller passing a `Part` or a
  kernel shape needs no change.
- **`Part & IEnumerable<ModelShape>` (and Sketch's and Curve's), and `Curve & IEnumerable<Shape>`**: the forms `+` and
  `-` had. New public API.
- **Breaking: `default(Select)` throws `ArgumentOutOfRangeException`**, and **a behaviour change: `ToSplines` on an
  object drops its record** (decision 32705): it kept a record naming sub-shapes the new geometry doesn't have, so
  `Select.New` called everything new; it now fails with `modeling.no-history`, as for any new geometry.
- **A behaviour change: a sketch's or sheet's 2D `Fillet` and `Chamfer` record the face they edit** (decision 32709):
  `Select.New` on a filleted square gives its four arcs, where it gave all eight edges, and `FacesMadeBy` credits the
  trimmed sides and the face to the rectangle. An operation whose record doesn't account for all it was given is
  unknown to `FacesMadeBy`, never credited with the rest.
