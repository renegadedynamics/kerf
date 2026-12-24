# Areas: which code may use which

`Kerf.Kernel.ModelingAlgorithms` (about 707,000 lines) and `Kerf.Modeling` (about 85,000) are one assembly each, so the
compiler lets any type in them use any other. To keep them from becoming one knot, each is divided into **areas** with an
order, and a test, `AreaMapTests`, checks the compiled code against it (decision 72001).

**The rule: an area may use itself and the areas below it, never one above.**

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

`Kerf.Modeling`, lowest first: Errors, Geometry, Numerics, History, Selection, Shapes, Objects, Assurance, Sewing, Lofts,
Surfaces, Sweeps, Tapers, Exchange, Operations, Fillets and shells, Build. These are the folders its source will move into.
The order is the one with the fewest links against it (136), but for Numerics, put low because everything may use
arithmetic (138).

## The files

| | ModelingAlgorithms | Kerf.Modeling |
|---|---|---|
| Folder | `kernel/tests/Kerf.Kernel.PublicApi.Tests/Areas/` | `modeling/tests/Kerf.Modeling.Tests/Areas/` |
| The map: areas in order (**lowest at the top**), and what is in each | `ModelingAlgorithms.areas.txt` | `Modeling.areas.txt` |
| Today's links against the order | `ModelingAlgorithms.wrong-links.txt` (20) | `Modeling.wrong-links.txt` (138) |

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
| No area claims *file* | Add its folder or its name to the area it belongs to |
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
- **Moving files in Kerf.Modeling** needs no change, since its map goes by file names. Once an area has a folder of its own,
  `folders: Lofts` can replace the names.
- **A new area** is a new `area` line at its place in the order.

## What the test doesn't see

- Uses of only a constant or `nameof`: the compiler leaves no trace of them.
- A new use between two types already on the list, which holds pairs of types.
- Links inside one area, and links between assemblies, which the project references govern.
- A lambda, iterator or nested type counts as the type it is written in, and a type written in several files counts whole,
  in one area.
