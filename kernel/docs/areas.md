# Areas: which code may use which

`Kerf.Kernel.ModelingAlgorithms` (about 707,000 lines) and `Kerf.Modeling` (about 85,000) are one assembly each, so the
compiler lets any type in them use any other. To keep them from becoming one knot, each is divided into **areas** with an
order, and a test, `AreaMapTests`, checks the compiled code against it (decision 72001).

**The rule: an area may use itself and the areas that come before it in the order, never a later one.** The tables here and
the map files list the lowest area first, so what an area may use is what is listed above it. A map can narrow that
further: Drawing may use only three areas.

## The areas

`Kerf.Kernel.ModelingAlgorithms`, lowest first:

| Area | What it is for |
|---|---|
| Intersection | Curves and surfaces met with each other; hatching |
| Curves and surfaces | Making and fitting them, without topology |
| Core | Building, checking and measuring topology; meshing; what operations share |
| Text | Fonts and the outlines of text |
| Healing | Fixing, simplifying and converting shapes |
| Booleans | Fuse, cut, common, section |
| Fillets | Fillets and chamfers |
| Sweeps and lofts | Pipes, sweeps, lofts, filled faces |
| Offsets | Offsets, shells, thickening, draft |
| Features | Holes, ribs, prisms and the like, made on a shape |
| Drawing | Hidden lines and drawings. It may use only Core, Text and Intersection, and nothing here may use it |

Core's parts (topology tools, meshing, measurement, common operations) call each other for good reasons, so they are one
area and the test doesn't look inside it.

`Kerf.Modeling`, lowest first:

| Area | What it is for |
|---|---|
| Errors | Failures, exceptions and the layer's diagnostics |
| Geometry | Placements, points, axes, frames, boxes, colors, enums |
| Numerics | Ball arithmetic, Taylor models, Cholesky, convex hulls |
| History | What each shape was made from; tags |
| Selection | Selectors, the order of points, kinds of shape |
| Shapes | The shape types, their algebra and members, lists of shapes |
| Objects | Ready-made parts, sketches, curves and text |
| Assurance | Stated figures, the audit, warnings, tolerances |
| Sewing | Sewing, gaps, split sides, regions |
| Lofts | Lofts and their control, splines and proofs |
| Surfaces | Patches, curve networks, bridge, projected and section curves |
| Sweeps | Sweep types and checks |
| Tapers | Tapered extrusions and their outlines |
| Exchange | Importers, exporters, DXF, meshes |
| Operations | Generic, part, sketch and hole operations, and their options |
| Fillets and shells | Fillet and offset shorthands, wire fillets, shell checks, thickening |
| Build | Lists of placements |

Each is a folder of `modeling/src/Kerf.Modeling` (`FilletsAndShells` for Fillets and shells), and a new file goes in the
folder of its area; the namespace stays `Kerf.Modeling`.
The order is the one with the fewest links against it (140), but for Numerics, put low because everything may use
arithmetic (142).

## The files

| | ModelingAlgorithms | Kerf.Modeling |
|---|---|---|
| Folder | `kernel/tests/Kerf.Kernel.PublicApi.Tests/Areas/` | `modeling/tests/Kerf.Modeling.Tests/Areas/` |
| The map: areas in order (**lowest at the top**), and what is in each | `ModelingAlgorithms.areas.txt` | `Modeling.areas.txt` |
| Today's links against the order | `ModelingAlgorithms.wrong-links.txt` (21) | `Modeling.wrong-links.txt` (142) |

Under each `area` in a map:

- `folders:` names folders at the project's top level;
- `files:` names files without `.cs`, whatever folder they are in; `*` at the end stands for anything;
- `types:` names single types that belong elsewhere than their file, or whose files are in several areas;
- `may use only:` narrows what the area may use.

A type's own line wins over its file's, and a file's over its folder's. A type is named without its namespace, unless two
have the same name.

## When the test fails

The message says what to do. In short:

| It says | Do this |
|---|---|
| *A* uses *B*, and … may not use … | Change the code: move the method down, pass in a value, a delegate or an interface, or move the caller up. Don't add to the list |
| No area claims *file* | Move the file into a folder of the area it belongs to, or add its folder to that area's `folders:` line |
| … is written by a source generator | Name the type on the `types:` line of the area it was generated for |
| … is written in files of different areas | Name the type on one area's `types:` line |
| … is no longer a wrong link | Good. Delete that line of the list |
| No type is in … any more, or … is no longer in the assembly | Delete the name, or put the new one if it was renamed |

Run it alone, in seconds once built:

```
dotnet test kernel/tests/Kerf.Kernel.PublicApi.Tests -c Release --filter FullyQualifiedName~AreaMapTests
dotnet test modeling/tests/Kerf.Modeling.Tests -c Release --filter FullyQualifiedName~AreaMapTests
```

## Changing the map

- **Moving a type to another area** is right when it really belongs there, not to quieten the test. Say why in the pull
  request.
- **Moving a file in Kerf.Modeling** to another folder moves its types to that area: the map goes by folders. The one file
  it names is `ProofRounding`, the kernel's own source, compiled in there too.
- **A new area** is a new `area` line at its place in the order.

## What the test sees, and what it doesn't

It sees every type that compiled code names: in method bodies, signatures, fields, base types, interfaces, constraints,
attributes and generic arguments. It also sees the types in the signature of whatever a method calls or reads: `s.Assurance`
uses the type that property returns, though the code never names it. A lambda, iterator or nested type counts as the type it
is written in. A type written in several files counts whole, in one area.

It doesn't see:

- a use the compiler leaves no trace of: a constant, `nameof`, a comment, or code it removes as doing nothing;
- a new use between two types already on the list, which holds pairs of types;
- links inside one area;
- attributes on the assembly itself, which belong to no type;
- links between assemblies, which the project references govern.

Code from a source generator counts with the type it is generated for. A type only the generator wrote has no area, and has
to be given one only if it uses a type that has.
