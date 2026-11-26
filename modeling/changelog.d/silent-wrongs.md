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
- **Breaking: an offset in the plane that is near its distance, not exact, warns** (kernel decision 10202): `Offset2D` raises the
  kernel's `offset.approximate` to `Warnings`, and `Operations.Offset` carries it in its result, where a polyline stood in
  for an edge bending tighter than the distance (text offset outwards, an ellipse inwards), with the furthest the offset
  is from its distance as the value `largest`. A tapered `Extrude` checked against such offsets of its outline says so,
  once, with the same code.
- **Breaking: a mesh off its surface by more than its tolerance warns, whatever the surface** (kernel decisions 10201, 10209, 10210): the exports,
  `Tessellate`, `Triangulate` and `TriangulateTree` pass on `meshing.deflection-exceeded` for any face, where only spheres'
  and tori's were measured, with `largest`, `measured` and `tolerance` as its values. A caller that showed no warning
  from these meets it now, on faces of any kind. A B-spline extrusion meshed at 0.001 mm is
  0.0107 mm off and now says so.
- **Breaking: sweeps are checked, a shell's too** (kernel decision 10207): `Solid.Sweep` (solid or not), `Shell.Sweep`
  and `Operations.Sweep` fail with `construction.sweep-folds` where the sweep folds or crosses itself (a circle of radius
  4.5 round a bend of radius 3), where a shell sweep wasn't checked at all and a solid's fold passed as valid.
- **Breaking: `Solid.SweepMulti` with `makeSolid: false` throws `ArgumentException`, and the new `Shell.SweepMulti` makes
  that shell** (it threw `InvalidCastException`, casting the shell to a solid). **What a caller does:** call
  `Shell.SweepMulti(profiles, path, isFrenet, binormal)`.
- **Breaking: `Face.Chamfer2D` and `Wire.Chamfer2D` refuse a chamfer longer than its edge** with `fillet.too-large` (kernel
  decision 10208), where a valid face of the wrong shape came back.
- **`Operations.Offset` of a face whose outline's offset comes out open fails with `modeling.offset-failed`**, where it
  threw `ArgumentException` out of an operation that returns a result (Liberation Sans's S offset by 0.7).
- **A loft whose end section is warped by less than its edges' tolerance (1e-7 to 5e-7) fails with `modeling.not-planar`**,
  where it failed with `result.invalid`.
