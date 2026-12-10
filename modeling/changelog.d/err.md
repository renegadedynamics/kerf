### Objects carry their warnings; argument errors are the caller's (unit ERR)

An object now carries the warnings of the steps that made it (decision 60002). The ambient capture scope is gone: what
an operation warned of is on its result and on the object it made, the same warnings in the same order, and an object
made from warned objects carries theirs too, earlier steps first, each once.

```csharp
var offset = Operations.Offset(squares, -1.5);       // Result<ModelShape>
offset.Diagnostics;                                   // this step's warnings, as before
offset.Value.Warnings;                                // the same, after any its inputs carried
var hollowed = part - new Box(2, 2, 2);               // an operator's warnings are its object's
hollowed.Warnings;                                    // was: using var w = Warnings.Capture(); … w.Diagnostics
hollowed.WarningHistory.Own;                          // this step's own; .Inputs the steps before, as a tree
```

| Before 0.11 | Now |
| --- | --- |
| `using var w = Warnings.Capture(); …; w.Diagnostics` | `obj.Warnings`, or the operation's `Result.Diagnostics` |
| `WarningScope`, `Warnings.Warn`, `Warnings.Note` | gone (internal) |
| `part.Bounds()` gave a `BoundingBox` | a `Result<BoundingBox>`: `.Value` where the box is sure to be known; a box not known is a failure, `measurement.box-unknown` (decision 60006) |
| `part.Tessellate(…)` gave the vertices and triangles | a `Result<(Vertices, Triangles)>`, its warnings on it |
| `part.Triangulate(…)` | the same `ViewerMesh`, with `Warnings`; each `MeshNode` has its `Warnings` |
| `shape.Cut(tool)`, `shape.Fuse(…)`, `shape.Intersect(…)`, `a + b`, `a - b`, `a & b` on kernel `Shape`s, `Axis3D`/`Frame3D`/`Placement`/`Point3D.Intersect(Shape)`, `Shell.CutSheet` | internal: a kernel shape can't carry a warning. Use `Part`/`Sketch`/`Curve` (`Subtract`, `Add`, `Intersect`, `-`, `+`, `&`), or the kernel's `BooleanOperations.Cut`/`Fuse`/`Common`, which return a `Result` |
| `new Box(0, 1, 1)` threw `ModelingException` (`kerf.invalid-argument`); `Box.Make(0, 1, 1)` failed | throws the kernel's `ArgumentOutOfRangeException`, both (decision 60004) |
| `Diagnostic.IsKernelFailure`, `IsKernelArgumentError`, `FromException`, `IsKernelBug` | gone: `Diagnostic.Whose(exception)` (decision 60005) |

- **Breaking: a warning with nowhere to go is thrown** (decision 60001). A member whose value can't carry a warning (a
  measure, a point, a kernel shape, a selection) throws it as a `ModelingException` whose error is the warning (its code,
  words and shapes), where before it went to the trace alone: `stl.Volume` of a mesh with a triangle turned round throws
  `mesh.flipped`, `MeshOptions.For(shape)` throws `mesh.deflection-estimated` where the box it read fell back. Inside an
  operation that measures the same, it is that operation's warning. A kernel shape's `Fillet2D`, `Chamfer2D`, `Hollow`,
  `Fillet`, `Chamfer`, `Offset` and transformations run whole first, then throw every warning they raised, each an error.
- **Breaking: an argument out of range is an `ArgumentException`, from the constructor and `Make` alike** (decision
  60004): a size, a NaN, a null, a zero vector, a weight below zero, an angle past a turn. Whatever needs the geometry to
  decide is a failure or a warning: `PlacementAt` with its X direction along the tangent fails, `modeling.construction-failed`
  (it was an `ArgumentException`), `TangentAt` where a curve's speed falls to nothing fails,
  `modeling.not-measurable` (it was the kernel's `InvalidOperationException`), and a slot whose center separation is under twice the tolerance fails, said. A few
  kernel members still refuse as an argument what needs the geometry (an arc through three points in a line): those are
  argument exceptions until unit MOB makes them failures.
- **`Diagnostic.Whose(e)`** says whose an exception is: `Whose.Refusal` for a `ModelingException` (by its exact type,
  also inside a `TargetInvocationException` or an `AggregateException` of one) that isn't `kerf.engine-fault`; `Whose.Bug` for a fault Kerf met (`kerf.engine-fault`) or an
  exception it marked, or one of the kernel's own failures let out of a public member; `Whose.NotKerfs` for everything
  else, an argument exception among them (the caller's broken precondition).
- **`Operations.Split` keeps the Boolean's warnings** (K-15's gap G7): a box split by a shell carries the solid
  builder's unclassified-faces warning on the split's result and its object. Every kernel result the layer reads keeps
  its warnings (decision 60003): a fillet's, a chamfer's, a draft's, a clean's, `FindRegions`' among those that dropped
  them. The typed overloads (`Split(Part, …)`, `BoundingBox(Part)`) carry their object's earlier warnings, and
  `MeshToSolid`'s part carries the mesh's.
- **A sweep's frame warning has one code:** where the frame asked failed and another was used, the warning is
  `modeling.sweep-frame-changed`, with the kernel's words; the sweep's other warnings keep their own codes (every
  warning of a sweep's step was relabeled before).
- **A step that warned of nothing owns nothing:** `WarningHistory.Own` is empty, as its result's warnings are, and
  `Warnings` holds what its inputs carried.
- The importers' objects carry the reader's warnings, as their results do; the selections that return a `Result`
  (`Edges(Select)`, `EdgesMadeBy`, `EdgesDerivedFrom` and their kin, `Selector.Apply`) carry those met selecting.
- **A warning a step meets again is given once, counted:** alike warnings (the same code, words, ids and values) one
  step raised, as a Boolean's attempts each say theirs, are one diagnostic whose `Count` says how many and whose `Shapes`
  are every sub-shape any of them named. A cut that gave four alike `boolean.acquired-self-intersection` gives one,
  `Count` 4.
- **Warnings that were notes reach results now.** Before 0.11 some warnings went only to a capture scope (a note), never
  into a result's `Diagnostics`; each is now the step's warning, on its result and its object:

  | Warning | Met in | Before 0.11 |
  | --- | --- | --- |
  | `modeling.not-cleaned` | the algebra's `Add`, `Subtract`, `Intersect` and operators, `Clean`, the Booleans that leave a clean out | a note |
  | `measurement.box-measured`, `measurement.box-fallback` | a step that reads a box that was measured or fell back (`Bounds` inside an operation, an alignment) | a note |
  | the kernel's warnings on a value read through the layer's measures and results (`ValueOrFailure`; a fit kept past its tolerance) | any step | a note |
  | `construction.loft-knots-merged` and a loft's other warnings | a loft whose solid is recovered | a note |
  | `construction.non-manifold-wire` | a wire of edges that branch | a note |

- **A helix, circle or sweep path that can't be is the caller's argument error, said up front:** `new Helix(0, …)`
  (a pitch, or height, of 0 or less; a cylinder's radius of 0) and `new Circle(0)` throw `ArgumentOutOfRangeException`
  naming the parameter, as their `Make` does (they gave the kernel's "out of range" and `modeling.not-planar`), and a
  sweep along no edges throws `ArgumentException`.
- **`ControlledLoft`'s part carries the loft's warnings** (`LoftedPart.Part.Warnings`), as its result does; by arc length
  throughout, a first try kept warns once, and one that falls back leaves none of its own (decision 62105).
- Equality ignores warnings; a copy (`Moved`, `WithLabel`, `As<T>`) keeps them.
