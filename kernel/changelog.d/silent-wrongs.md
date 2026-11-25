- **A mesh further from its surface than its deflection says so, whatever the surface** (decision 10201). Only spheres
  and tori were measured, so a B-spline extrusion meshed at 0.001 came out 0.0107 off (10.7 times) and a spline revolved
  at 0.01 1.037 times off, with no warning. Every face's mesh is now measured once made (a plane's, a cylinder's, a
  sphere's and a cone's triangles by a bound in closed form, any other surface's at seven points a triangle, never
  under the distance), and `meshing.deflection-exceeded` names the faces still over their deflection. New: the warning's
  values `largest` (the furthest distance) and `tolerance` (the deflection that face was kept to). Meshes are the same,
  triangle for triangle; a face over its deflection is left as it was and named. A fillet torus's figure can rise where
  the new measure finds a triangle's middle further than its guard's points did (1.005 to 1.021 times on Kerf.Modeling's
  test), and more faces can be named (data/occ's Bottom at a relative 0.005: thirteen, where three tori were). Meshing
  takes 5% to 10% longer.
- **A 2D offset that is near its distance, not exact, says so** (decision 10202). New: `OffsetOperations.Approximate`
  (`offset.approximate`), a warning from `Offset2D` where a polyline stood in for an edge (not a line or a circle) bending
  tighter than the distance on the side offset to (decision 1980): Liberation Sans's S offset by 0.705 is 7e-4 off.
  Its values: `largest`, the furthest a point of the offset was measured from its distance, `distance` and `deflection`
  (the polyline's: a thousandth of the distance, or a hundredth where that failed). The offset is the same.
- **Breaking: `Sweeps.Loft` fails, with the new `Sweeps.LoftFolds` (`construction.loft-folds`), where its surface folds
  back on itself** (decision 10203). A closed loft of three squares 9 wide at 120° on a radius of 30 was returned valid,
  holding 4,294.75 where its sections hold about 13,258. The check (`LoftOptions.CheckResult`, on by default) now samples
  each free-form face for normals that turn over, before validity and volume; the failure names the face and a point and
  carries the loft (`TryGetInvalid`). **What a caller does:** read the code; more sections, a ruled loft or sections
  turned alike may build such a loft. `CheckResult = false` builds it unchecked, as before. A checked loft takes up to
  about 1.75 times as long (closed lofts the most).
