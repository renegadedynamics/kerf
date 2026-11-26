- **Breaking: a mesh further from its surface than its deflection says so, whatever the surface** (decisions 10201,
  10209, 10210). Only spheres and tori were measured, so a B-spline extrusion meshed at 0.001 came out 0.0107 off (10.7
  times), a spline revolved at 0.01 1.037 times, a duct loft at 0.01 1.027 times, with no warning. Every face's mesh is
  now bounded once made: a plane's, a sphere's and a cylinder's triangles exactly, a cone's in closed form, any other
  surface's by its points' distances on a grid over each triangle plus the interpolation's error from the surface's
  second derivatives (in closed form on a torus, from the poles on B-splines, Béziers and their extrusions and
  revolutions, and sampled and doubled elsewhere, an offset surface among them, which the warning says isn't proven),
  and `meshing.deflection-exceeded` names the faces whose bound is past their deflection. New: the warning's values
  `largest` (the bound), `measured` (the furthest point measured) and `tolerance` (the deflection that face was kept to);
  its message gives the bound and the point, the point's distance exactly, as at least, or from its foot only, and a
  face "is" further only where a point is proven past its deflection, otherwise "may be". A guard's own figure for a
  sphere or a torus is no longer said: it was the mesh's before the guard's last pass. Meshes are the same, triangle for triangle. **What a caller does:** expect
  the warning on faces of any kind, and more faces in it (data/occ's Bottom at a relative 0.005: thirteen, where three
  tori were); a figure can rise where the bound finds a triangle further than a guard's points did (a fillet torus 1.005
  to about 1.02 times). Meshing takes longer: see decision 10209.
- **Breaking: a 2D offset that is near its distance, not exact, says so** (decision 10202). New: `OffsetOperations.Approximate`
  (`offset.approximate`), a warning from `Offset2D` where a polyline stood in for an edge (not a line or a circle) bending
  tighter than the distance on the side offset to (decision 1980): Liberation Sans's S offset by 0.705 is 7e-4 off.
  Its values: `largest`, the furthest a point of the offset was measured from its distance, `distance` and `deflection`
  (the polyline's: a thousandth of the distance, or a hundredth where that failed). The offset is the same. **What a
  caller does:** a caller that treated any warning as a problem, or showed none, now meets this one on text offset
  outwards and ellipses offset inwards.
- **Breaking: `Sweeps.Loft` fails, with the new `Sweeps.LoftFolds` (`construction.loft-folds`), where its surface folds
  back on itself** (decision 10203). A closed loft of three squares 9 wide at 120° on a radius of 30 was returned valid,
  holding 4,294.75 where its sections hold about 13,258. The check (`LoftOptions.CheckResult`, on by default) now samples
  each free-form face for normals that turn over, before validity and volume; the failure names the face and a point and
  carries the loft (`TryGetInvalid`). **What a caller does:** read the code; more sections, a ruled loft or sections
  turned alike may build such a loft. `CheckResult = false` builds it unchecked, as before. A checked loft takes up to
  about 1.75 times as long (closed lofts the most).
- **Breaking: `Sweeps.Sweep` fails, with the new `Sweeps.SweepFolds` (`construction.sweep-folds`), where its surface folds
  back on itself or crosses itself, or a solid's volume comes out below nothing** (decision 10207). A circle of radius 4.5
  swept round a bend of radius 3 was returned valid, of exactly the Pappus volume, passing through its own axis. The
  loft's check finds crossings and folds within short knot spans too, and refuses a solid of negative volume: a closed
  ring of five hexagons was valid at -2,670. **What a caller does:** read the code; a smaller profile or a gentler bend
  may build the sweep. `CheckResult = false` builds it unchecked. A checked loft through crossing wires now fails with
  `construction.loft-folds` where it failed with `result.invalid`, carrying the loft as before.
- **Breaking: `Face.Chamfer2D` refuses a chamfer longer than its edge with `fillet.too-large`, checked or not**
  (decision 10208), before it's built, naming the edge, with the most each chamfer could take of it as `limit`, where it built a valid face of the wrong shape (a 10
  by 2 rectangle chamfered 2.5 at both corners of a short side kept its area of 20) or failed with an internal error.
