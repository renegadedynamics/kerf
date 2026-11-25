- **Breaking: a loft is checked, and one that's wrong fails** (kernel decisions 10203 and 10204). `Solid.MakeLoft`,
  `Shell.MakeLoft` and `Operations.Loft` passed the kernel `CheckResult = false`, so a closed loft of three squares that
  folded back on itself came back valid with a third of its volume, and a loft from a square with two corners raised
  1 mm came back invalid, without a word. Now a loft that folds fails with `construction.loft-folds`, carrying it; a
  solid whose first or last section doesn't lie in one plane fails with `modeling.not-planar`, naming the section, as
  `Face.Make` refuses such a wire (a shell from it is built: it has no caps); and `Solid.MakeLoft` or `Shell.MakeLoft`
  of a loft that isn't valid otherwise fails with `result.invalid`, carrying it, where it returned it. `Operations.Loft`
  still recovers an invalid loft by capping it from the sections, and checks what it makes. **What a caller does:** catch
  `ModelingException` (or read the failed `Result`) and its code, where it took the solid; a section that isn't planar
  belongs between two that are, or in a shell. Ordinary lofts are the same; `Solid.MakeLoft` takes 1.1 to 1.75 times as
  long. A tapered `Extrude` whose loft folds is refused with `modeling.taper-inexact`, as one too far from its taper is,
  saying it folds (decision 10206).
- **An offset in the plane that is near its distance, not exact, warns** (kernel decision 10202): `Offset2D` raises the
  kernel's `offset.approximate` to `Warnings`, and `Operations.Offset` carries it in its result, where a polyline stood in
  for an edge bending tighter than the distance (text offset outwards, an ellipse inwards), with the furthest the offset
  is from its distance as the value `largest`. A tapered `Extrude` checked against such offsets of its outline says so,
  once, with the same code.
- **A mesh off its surface by more than its tolerance warns, whatever the surface** (kernel decision 10201): the exports,
  `Tessellate`, `Triangulate` and `TriangulateTree` pass on `meshing.deflection-exceeded` for any face, where only spheres'
  and tori's were measured, with `largest` and `tolerance` as its values. A B-spline extrusion meshed at 0.001 mm is
  0.0107 mm off and now says so.
