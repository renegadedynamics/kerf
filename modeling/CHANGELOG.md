# Changelog

All notable changes to the Kerf.Modeling package (until 0.2.0 the build123d.NET packages). Versions follow [SemVer](https://semver.org); before
1.0 a minor version may break the API.

## Unreleased

## 0.9.0

- **Wrong results fixed:** a `Cut` of a long threaded part could keep material as a success (OCCT #1671); `Thicken`
  past a curved face's centre gave a wrong solid and now fails saying the most that fits (Swarf's request 11);
  `ProjectLines` drew some outlines doubling back (#1699) and some edges visible behind the part (#575).
- **`Select.New` and `Select.Last`** answer for extrusions, revolutions, offsets, mirrors and the objects.
- **Failures in place of throws or empty successes:** an extrusion of nothing, a fillet of mixed dimensions, edges of
  another copy, a loop touching itself, an offset the kernel can't make (Swarf's request 12), each with its own code.
- **Breaking:** `Select.New` and `Select.Last` on an object with no record select nothing with `modeling.no-history`,
  where they threw; `Extrude`, `Revolve`, `Sweep` and `Thicken` of nothing fail, where they gave an empty part.


- **Fillets and chamfers next to curved faces, and Booleans, allocate less,** with the same results: the shaft gauge's
  chamfer of 96 rims 54% less, the gauge built whole 4% less, the enclosure 1.5% less (kernel decisions 2570 to
  2573).
- **`Chamfer` at a limit builds at corners of three edges that aren't square, where OCCT fills the corner with a
  plane,** as below the limit: a hexagonal prism of radius 5 and height 8 chamfered at a top corner by 5 (333.364334) or
  on every edge by 2.5 (276.149726), a pentagonal prism likewise, a square pyramid's base corner, a tapered box's top
  corner and every edge. They failed, saying the case can't be built yet. A triangular prism's corner, which OCCT fills
  with a curved surface, still fails so (kernel decisions 2628 to 2630).
- **Fillets round a re-entrant corner build about a third quicker on 4 processors,** with the same results to the bit:
  where two straight edges meet round the inner corner of a plane (an L's top loop), Kerf builds the fillet itself
  (decision 2559), and its two Booleans now run in parallel. An L's top loop at 1 took 79 ms and now 51 on 4
  processors, for 2% to 5% more bytes; on 1 processor nothing changes. The same holds where Kerf builds corners and
  slanted ends once ChFi3d has failed (kernel decisions 2639 to 2642).
- **`MakeFace` on a loop that touches itself fails saying where, with the new `modeling.loop-touches-itself`**
  (`ModelingDiagnostics.LoopTouchesItself`). Two triangles meeting at a corner, given as one polyline or two, or a
  notch whose tip reaches the far side, failed with "fix face failed: The fixed face isn't valid: Bad orientation of
  subshape"; now "MakeFace makes one face from one closed loop, and this loop touches itself at (0, 0, 0), so it bounds
  no single face. Use MakeRegions for a face for each region it encloses.", the loop's edges as the error's shapes.
  `MakeRegions` gives the two triangles. A triangle inside a square sharing one of its corners is still one face, the
  square less the triangle (kernel decision 2631).
- **An `Offset` that the kernel leaves without a shape fails with `modeling.offset-failed`**, the kernel's
  `offset.failed` ("it made no shape") after it, where it failed with `engine.null-object` ("something needed is
  missing: the shape is null"): a cylinder offset inwards by its radius or more, a box with a hole offset outwards past
  the hole's radius (kernel decision 2634).
- **`Thicken` refuses a curved face thickened past the centre it curves about, saying the most that fits, where it
  gave a wrong solid without a word** (Swarf's request 11). A cylinder of radius 5, its round face thickened by −6, was
  the tube of −4, valid; now it fails with `modeling.thicken-failed` (the kernel's `offset.too-large` after it): "thicken
  failed: The thickness of 6 is too large for the cylindrical face of radius 5: the most that fits is less than 5, where
  it closes up on its axis." The same for a hole's wall thickened into the hole, spheres, a torus's tube (its minor
  radius) and inside (R − r, outwards), a cone towards its axis (past its narrow end's radius over the cosine of its
  half-angle), and freeform faces past the tightest bend found on them. `Offset` with `Openings` (a shell) or of a solid
  that keeps a face moved past its centre, as a cylinder hollowed inwards by 6 did (772.8, valid), fails with
  `offset.too-large`, carrying the shape; a rounded box offset inwards past its edges' radius builds as before. Within
  1e-7 of a cylinder's, sphere's or tube's radius is now at it, and refused (kernel decisions 2578 to 2584).
- **A `Cut` of a long threaded part no longer leaves material behind as a success** (OCCT #1671). A rod with a thread
  swept along 17 to 18 turns of a helix, its flats cut along it, could keep one flat's material, a success, with its
  `Common` half what it should be; at other phases it failed. The kernel's section of the rod's cylinder with the
  thread's flanks was walked with steps too long for so long a face, and now isn't, so every phase's cut and common are
  right (kernel decision 2653).
- **A Boolean's clean no longer leaves joined spline edges further from their faces than their tolerance**, which only
  `Validate` with `Exact` saw: each joined edge's tolerance now covers its distance from its faces (kernel decision
  2654).
- **A hidden-line outline no longer runs back on itself or leaves its face** (OCCT #1699): a spline the exact method
  fitted to an outline is now the polyline through the outline's walked points where the spline doubled back or left
  them (kernel decision 2647).
- **`DrawingOptions.CheckVisibility`** (off by default) checks a drawing from `ProjectLines` by sight lines and makes
  it a failure, `drawing.visibility-wrong`, carrying the drawing, where a line is drawn visible behind the part or
  hidden with nothing in front; the guide's drawing section says how (kernel decisions 2648 to 2652).
- **The kernel's distance between edges now gives each place the minimum is reached** (OCCT #305, kernel decision
  2643): two edges on offset ellipse arcs that cross twice had only one crossing among its solutions. `Distance`,
  `DistanceTo`, `ClosestPoints` and `DistanceToWithClosestPoints` read its value and first solution, which are as they
  were; the places that were missing come after it, in the kernel's `DistanceResult.Solutions`.
- **`Select.New` and `Select.Last` answer for extrusions, revolutions, a solid's offset, mirrors and the objects, and no
  longer throw** (Swarf's request for a "made by this operation" rule). `Extrude` (one way, both ways and up to a face),
  `Revolve`, `Offset` of a solid with no openings and `Mirror` now keep the kernel's record of what they did in
  `History`, as the Booleans, `Fillet`, `Chamfer`, `Draft` and `Loft` did: `Extrude(new Rectangle(10, 20), 5).Value
  .Faces(Select.New)` is the four sides and the top, not the profile; a revolution's start is a copy of its profile, so
  isn't new; a mirror makes nothing new, each face being one of its input's mirrored (`History.Modified`). The objects
  (`Box`, `Rectangle`, `Line` and the rest) record that everything in them is new.
- **Breaking: `Select.New` and `Select.Last` on an object with no record select nothing, with the new warning
  `modeling.no-history` (`ModelingDiagnostics.NoHistory`), where they threw `InvalidOperationException`.** The empty
  list then means "unknown", not "none": check `History`, which is null for those objects. A tapered `Extrude`,
  `Sweep`, `Thicken`, `Offset` with openings or of a sketch or curve, and a `Loft` with `clean: false` still record
  nothing, as their kernel algorithms keep parts of the input as copies they don't name, which would be called new.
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
## 0.8.0

- **`Fillet` and `Chamfer` at their limiting sizes,** as a novice expects: a cube filleted 5 on every edge is a ball, and
  chamfered 5 an octahedron; a cylinder's rims chamfered to its radius are a bicone. The limit a refusal states is the
  real one, and a size within tolerance of it is the limit.
- **Constrained sketches:** Kerf.Sketching 0.8.0, released with Kerf, solves sketches of points, lines, circles and
  arcs; the guide's new section 10 shows it, feeding `MakeFace` and `MakeRegions`.
- **Breaking:** the package carries IL only; a fillet round a re-entrant corner that was wrong now rolls round it, or
  fails.


- **The guide has a section on constrained sketches** (section 10; Common mistakes and Coming from build123d are now 11
  and 12): Kerf.Sketching, the 2D constraint solver in a package of its own, and how its solutions become faces with
  `MakeFace` and `MakeRegions`. build123d has no solver; `name-map.md` says so.
- **`Chamfer` at its limit, within tolerance either way, is the limit, as `Fillet` is:** a cylinder of 5 by 10 with its
  top rim chamfered 5 + 1e-9 is the same cone on a cylinder as at 5, where it failed, and 10 − 1e-9 on one edge of a
  10 mm cube is half the cube. A length a hair short of a limit that can't be built yet now fails as the limit does,
  where it built a sliver face 1e-9 wide (the kernel's decision 2523). **What a chamfer too large says fits is the real
  limit:** on a cylinder of 5 by 4, 20 on its top rim said 5, and then 4 at 5; it now says 4 at once, and 2 for both
  rims, as `Fillet` does (decision 2524). Guide: section 5.
- **Breaking: the package carries IL only,** in `lib/net10.0`, the same file on every platform, and no longer the
  ReadyToRun build for Windows x64 in `runtimes/win-x64/lib/net10.0`: the third change to its layout in three releases.
  No code changes, but a fresh process compiles Kerf with the JIT as it goes, so its first operations are slower on
  Windows x64. **An application that wants faster startup sets `PublishReadyToRun` when it publishes**
  (`dotnet publish -r win-x64 -p:PublishReadyToRun=true`), which compiles Kerf ahead of time with it. The kernel's
  CHANGELOG says more (its decision 2537).
- **`Chamfer` at its limit where faces close to a point or a line is built** on boxes, prisms and other convex solids
  of flat faces, one length on both faces: a 10 mm cube's every edge at 5 is an octahedron (166.667), its top loop at 5
  a pyramid on a box (666.667), two or three edges at a corner at 10 the rest past those planes, where all of these
  failed; checked by their volume, and the same within the tolerance either way (the kernel's decision 2554).
  **`MaxChamfer` and the limit a failure states are right on flat faces that aren't four-sided:** a hexagonal prism's top
  closes to its centre at its apothem, 4.330127019 for a radius of 5, where 8, its sides' height, was said; past it,
  `Chamfer` refuses at once, "the most that fits is 4.330127019, where its edge on a face beside them closes to a
  point" (decision 2555). Guide: section 5.
- **`Fillet` and `Chamfer` at their limits on prisms whose faces don't meet at right angles** (hexagonal, triangular,
  pentagonal prisms, wedges): the limit now counts a face that's a convex polygon, used up where the contact lines of the
  edges on it leave nothing of it, so a hexagonal prism's top loop says 4.330127019, its apothem, where it said 8, and a
  triangle's top its inradius; `MaxFillet`, `MaxChamfer` and the failures say so. At the limit they're built: the top loop
  to a point, every edge of a triangular prism to a capsule, three edges at a corner, one top edge, and chamfers on edges
  apart. **Changes a result that worked:** the hexagon's top at 4.4, built with no top face left, is refused (the kernel's
  decisions 2560 and 2561). Guide: section 5.
- **`Fillet` and `Chamfer` on two edges that meet at a corner at different angles** (an upright and a top edge of a
  hexagonal prism), where OCCT's corner comes out wrong, from 4.33 on a prism of radius 5: they returned a valid but wrong
  part, and now the chamfer is built from its planes and the fillet fails, saying so (the kernel's decision 2562).
- **`Chamfer` at a rim's limit is built, as `Fillet` is:** a cylinder of 5 by 4 with its top rim chamfered 4, or both rims
  at 2, both rims of a cylinder of 5 by 10 at 5 (two cones), a hole's or a boss's rims where they use up its wall, where
  each said it couldn't be built yet. **Convex and concave edges at a limit together** are built too, fillets and
  chamfers: a blind hole's top and floor, a boss's top and root, an L's upright edges; and **`Fillet` on a hole's rims
  with a plate's other edges**, every edge of a plate with a hole at half its thickness. Each is checked against its
  volume by Pappus or its section (the kernel's decision 2556). **An arm of a face that isn't four-sided is a width:**
  an L's top loop, its arms 6 wide, says the most that fits is 3, where it said 8, and builds at 3 (decision 2557). A
  chamfer past a face's width that came out broken says what fits (decision 2558). **Fixes a wrong result:** a fillet round a
  re-entrant corner, as an L's top loop at its inner corner, was valid and wrong in 0.7.0, mitred where the ball pivots:
  an L 20 by 20, arms 6 wide, 8 tall, its top loop at 1 was 1615.215334 and is now 1615.235908; such a corner costs some
  twenty times the bytes for now. Where Kerf can't build such a corner (radii that differ there), `Fillet` now fails
  naming it, where it returned the mitre (decision 2559). A hexagonal prism's top loop fillet fits its apothem, as its
  chamfer does (decision 2557). Guide: section 5.
## 0.7.0

- **New:** `MakeRegions`, a face for every bounded region of any curves in a plane, as Fusion's profiles;
  `Selector.For` for a set of picks, its suggestions ranked by total cost.
- **Wrong is loud:** `MakeFace` fails with `modeling.curves-left-out` where it kept the first loop and dropped the rest
  of the curves, whatever their order; a 1D fillet or chamfer of a curve of several pieces keeps them all; a chamfer
  that can't end where its faces meet smoothly says so (`fillet.tangent-end`).
- **Everywhere:** the package loads on Linux and macOS, runs under WebAssembly AOT, and uses threads in a browser that
  has them (see the kernel's CHANGELOG).
- **Breaking:** `MakeFace` throws where it silently dropped curves; `Selector.For` orders its suggestions by cost and
  refuses a `count` below 1.

- **Selectors for several picks:** `Selector.For(shape, picked)` takes a set of faces, edges or vertices, all of one
  kind, and finds selectors that select exactly that set, such as a box's four top edges giving
  `Edges().GroupBy(Axis.Z).Last()` (Swarf's request 7). Each is applied to the shape before it is returned.
- **`Selector.For` orders its suggestions differently:** by total cost rather than fewest steps first, each step costing
  4 plus its move's (0 for a group at an end of an axis, 1 for a filter, 2 for the smallest or largest of a measure, 5
  and more for a group further in, 12 for the distance from the origin; the API docs give the rule). So two end groups
  come before one inner group: a circle on a boss's top gives `Edges().GroupBy(Axis.Z).Last().GroupBy(Axis.X).First()`
  where it gave `Edges().GroupBy(Axis.X)[5]`, and the circle at a boss's foot
  `Edges().Where(GeomType.Circle).GroupBy(Axis.Z).First()` where it gave `Edges().GroupBy(ShapeKey.Distance).First()`.
  A `count` below 1 or a negative `maxSteps` now throws `ArgumentOutOfRangeException`, where a `count` of 0 returned
  every selector found.
- **The package loads on Linux and macOS:** from 0.3.0 to 0.6.0 its assembly, like the kernel's, was precompiled for
  Windows x64 alone and threw `BadImageFormatException` elsewhere. It now carries IL in `lib/net10.0` and the Windows
  x64 build in `runtimes/win-x64/lib/net10.0`; the kernel's CHANGELOG says more.
- **A chamfer of edges that run into fillets fails saying why, and no longer throws** (kernel decision 2467; Swarf's requests 4 and 5): `Chamfer` of a box's vertical edges after its top edges were filleted, where each chamfer runs on up the mitre between two fillets to where the faces meet smoothly, fails with `modeling.chamfer-failed`, naming the vertex and how many more, saying another length is unlikely to help and to chamfer before filleting, and the kernel's `fillet.tangent-end` among the diagnostics, where it said "try a smaller length"; at 0.2 it threw `InvalidOperationException: Sequence contains no elements`. The lengths that built (0.5 and 0.6 there) are unchanged.
- **Kerf.Modeling runs under WebAssembly AOT** (`RunAOTCompilation=true` on browser-wasm), with the desktop's results,
  about 4 to 7 times quicker than under the interpreter; 0.6.0 failed there at the first Boolean or fillet. See the
  kernel's CHANGELOG.
- **Breaking: `MakeFace` fails when a curve it was given isn't part of its face** (decision 2471; Swarf's request 8): a line across the loop, a tail, a second closed curve or a second loop were dropped silently, as build123d's `make_face` does; `MakeFace` now throws `ModelingException` with `modeling.curves-left-out` (`ModelingDiagnostics.CurvesLeftOut`), saying how many edges were left out and where the first is, the edges as the error's shapes. It makes one face from one closed loop: for faces from any set of curves use `MakeRegions`. The result no longer depends on the order the curves come in (a tail before the loop threw "Face can only be created with closed wires"), an edge given twice or lying along the loop isn't left out, and input with no closed loop still throws that `ArgumentException`. Where every edge is used, the face is as before.
- **A 1D fillet or chamfer of a curve of several pieces keeps them all** (decision 2471): `Fillet` and `Chamfer` of vertices of a `Curve` whose edges make more than one wire edited the first wire and dropped the rest, and failed for a vertex on another; each piece is now edited at its own vertices.
- **New: `MakeRegions(curves, plane)`,** a face for every bounded region of curves in one plane, as Fusion's profiles:
  curves open or closed, crossing, overlapping, dividing one another or with tails; closed curves inside a region as
  faces and holes; the faces in a stable order (by area, largest first, then position). Curves that enclose nothing are
  left out with the warning `modeling.curves-enclose-nothing`; curves off the plane fail with
  `modeling.regions-not-planar`, and curves that enclose nothing at all with `modeling.no-regions` (the guide's section 3;
  decision 2472).
- **Threads in the browser:** meshing and the Booleans use threads in a WebAssembly application built with
  `WasmEnableThreads`, found at run time, with the same results; a synchronous `[JSExport]` call runs them on its own
  thread. The guide's section 9 says what the page needs (decisions 2474 to 2478).

## 0.6.0

- **No silent wrong result Kerf knows of:** a Boolean proved wrong is made again before it fails, and one whose faces
  don't close fails; `Volume`, `Area`, `Center` and the moments are right to their precision on swept, offset and
  B-spline faces, or throw `ModelingException` with `measurement.unconfirmed`; a 2D offset that crosses itself, is open
  or lies on the wrong side fails; `ImportStep` warns of invalid faces and of entities it left out.
- **More fillets and chamfers build:** fillets whose radius changes along the edge, on the true rolling-ball surface;
  every edge of crossing cylinders and equal tees; chamfers on B-spline faces, at corners of mixed edges, and on lofts;
  `ChamferOptions.TimeLimit` per call.
- **Parallel volumes, as a caller chooses**, and `IsInside` reusing a part's classifier point by point.
- **Speed:** fillets and chamfers of every edge about a third quicker, Booleans a little quicker with 10% fewer bytes,
  a user's shaft gauges 36% quicker with half the bytes; the checks make the users' enclosures 14% slower than 0.5.0
  (2.2 to 2.5 s).
- **Breaking:** an assembly placed with a scale imports as its parts scaled, as the kernel's `Moved` and `Located` now
  refuse a scale; a measure that can't be confirmed throws; some operations that gave a wrong success now fail.

- **A 2D offset left open, or on the wrong side of its wire, fails** (kernel decisions 2442, 2443): `Offset2D` of a closed wire inwards that gave a wire left open at a vertex, marked closed, now fails, as does one whose loop lies on the other side of the wire than asked (a wire whose edges aren't in order, offset inwards past its width), with the kernel's `offset.wrong-side` and the point, where both were returned as successes.
- **A STEP import reports invalid slivers** (kernel decision 2427): faces bounded by two edges or fewer are among those an import checks, so invalid slivers come with `exchange.invalid-face`, where they came silently.
- **A 2D offset that crosses itself fails, saying where** (kernel decisions 2422, 2423): `Offset2D` of a wire or face whose parallel crosses itself, or one of whose loops crosses another, now fails, the kernel's `offset.crosses-itself` among its diagnostics with the point, where it returned the crossing wire; one not at its distance from the wire carries `offset.not-at-distance`.
- **A cut that removed nothing is no longer passed by its result's tolerance** (kernel decision 2433): the cuts of OCCT #1496's tubes bent at 24 and 24.5, a success that removed nothing, now fail with `The cut's result is wrong: it removed nothing, ...`.
- **The common of two swept tubes whose bends differ is right** (kernel decision 2429): OCCT #1496's tubes, an annulus swept along corners filleted at 24 and 30, had a common larger than either tube, a success; it's now 18541.24, matching both cuts, and several other commons, cuts and fuses of such tubes that failed or were wrong are right or fail. The two cuts of tubes bent at 24 and 24.5, which remove nothing, now fail (kernel decision 2433).
- **A point outside a part's thread is outside it, and an assembly placed with a scale imports as its parts scaled** (kernel decisions 2452, 2453): see the kernel's CHANGELOG. `ImportStep` of an assembly whose placement has a scale gives one shape of its parts, the scale made part of their geometry, where the kernel no longer takes a scaled placement.
- **STEP import, distances and exact outlines that were wrong and a success are right** (kernel decisions 2446 to 2448): see the kernel's CHANGELOG. A STEP patch on a sphere or a torus whose outer boundary runs clockwise is the patch, not the rest of the surface; the distance between disjoint solids is never 0 because a point outside one's box read inside it; an exact projection of a loft through splines of many points has both its silhouettes. Nothing to change in a caller.
- **`Volume`, `Area`, `Center` and the moments are right to their precision on swept, offset and B-spline faces, or fail saying so** (kernel decisions 2455 to 2458): they could be off by up to 1.5e-3 with no sign (an offset's volume; a thick sweep's area 3e-5). Each such face is now confirmed by a finer integration; a figure that can't be confirmed throws a `ModelingException` with `measurement.unconfirmed`, naming the face, and a Boolean whose check needs it fails with that code (kernel decision 2460). On swept and B-spline parts a measure costs up to about 2.8 times what it did, on the users' parts about 1.7 times.
- **`sweep` says why where it threw** (kernel decisions 2357, 2358): a sweep of a profile whose tolerance is larger than the profile (a FreeCAD file's vertex of tolerance 2e8) now fails naming the tolerance, and a right or round corner too tight for a thin profile fails naming the corner and saying the transformed transition can sweep it, where both reported only OCCT's internal error.
- **`Chamfer` along an edge that isn't smooth is at the distance asked on small parts too, and builds round a small solid with curved edges where it failed** (kernel decisions 2318 to 2326): OCCT keeps such a chamfer's distance from a smoothed copy of the edge, which on a part 0.3 across put a chamfer of 0.01 at 0.0104 to 0.0147, returned as a success, and it failed where such chamfers met. The chamfer is now built along the edge itself, or fails if it can't be held to its distance; where the chamfers meet, the kernel's own construction builds them and proves the solid by volume, in 11 to 15 s. A chamfer in which the chamfers have taken one of each other's contacts away is now always a failure.
- **A Boolean that lost part of an input, valid and inside every rule of volume, is caught and made again** (kernel decisions 2345 to 2348): see the kernel's CHANGELOG; nothing to change in a caller. A fuse like OCCT #344's, which returned a part 6% short, now returns the right one with the warning `boolean.other-way-round`.
- **A Boolean whose first result is wrong or invalid near a touch succeeds more often, and comes out closed more often** (kernel decisions 2361 to 2369): one proved wrong is also made with each crossing near a vertex given a vertex of its own (warning `boolean.crossings-apart`), and one that isn't valid is made again the same ways as a wrong one before it fails. Twelve Booleans of equal cylinders that failed within 3e-4 of a touch now succeed, each right; nothing that succeeded fails. The clean no longer opens a face's boundary inside a wide vertex.
- **`Chamfer` of an edge between two flat faces of a solid, ending where an earlier chamfer's face rises out of one of them, now builds** (kernel decisions 2235 to 2237): OCCT fails at that corner; the result is checked at its distances and by its volume.
- **`Fillet` on a rim whose arcs end on a rib, beside a bore or on a cone, and on edges that end on a seam running to a
  cone's apex, on a sphere or on a cylinder cut through its end, now builds where it failed or was wrong** (kernel
  decisions 2243 to 2248); a fillet that still fails on a seam says so.
- **Booleans of solids that nearly touch come out with closed faces far more often** (kernel decisions 2285 to 2290): see the kernel's CHANGELOG; nothing to change in a caller. A few that failed as invalid, a few parts in 1e11 of a large cylinder's radius past a touch, now succeed.
- **A clean can't make a wrong Boolean pass** (kernel decision 2277): the check of a Boolean's volume measures against the result's own tolerance, and the clean could raise it (to 236 on a cylinder of radius 50000) until nothing could be proved, so a cut that removed nothing was returned as a success, 74% out. Where the clean at least doubles the tolerance, the result as made is checked too.
- **Booleans of solids that nearly touch come out with closed faces more often** (kernel decision 2276): see the kernel's CHANGELOG; nothing to change in a caller.
- **A Boolean's clean merges faces of a sphere held on two frames turned about one axis** (kernel decision 2262; OCCT #1573): halves of a spherical cap from a sphere and the same sphere turned came out as three or four faces; they are now one.
- **`Volume` and `Area` are right across a gap that a vertex covers** (kernel decisions 2257, 2258): a Boolean of surfaces that nearly touch can leave one vertex over two crossing points, and each face's boundary open between them by the vertex's width. The part is valid, but its volume was read short or long by the gap: a cylinder less an equal one crossing 3e-7 from a touch was 1e-5 out at radius 500, 2e-4 at radius 5 and 6e-4 at radius 0.5, with no warning. Volumes, areas and centres of mass are now read across such a gap; over 2,034 such Booleans at radii 0.5 to 50,000 none is more than 8.2e-8 out. A Boolean whose faces are open only inside a vertex's tolerance no longer fails as one "whose faces don't close": 25 of those did, each right.
- **`Importers.ImportStep` warns of faces it read invalid** (the kernel's decisions 2313 to 2315): the kernel's reader checks the faces its healing changed and those with a vertex off its edge's curve, and an invalid one is a warning in the result's `Diagnostics`, `exchange.invalid-face` (the kernel's `Step.InvalidFace`), naming the STEP faces; the import still succeeds. Refuse a result with that warning if an invalid face is no use to you. A file that loses everything to entities that couldn't be read says, in `exchange.entity-skipped`'s message, that the model is empty.
- **`Importers.ImportStep` says when it had to leave entities out** (the kernel's decision 2308): a STEP file with a reference to something that isn't in it, or an entity that couldn't be translated, imported as a success with those parts missing and nothing said. The result's `Diagnostics` now carry the kernel's warning `exchange.entity-skipped`, with the entities' identifiers, from `ImportStep` and `ImportStepAsync`.
- **STEP imports that came back with invalid faces read right** (kernel decisions 2305, 2306, 2309): a cylinder's or cone's face whose bound has a step in it (two invalid faces for one), a strip 0.001 wide between two lines that share their vertices (a face of no area), and tessellated faces given as triangle strips or fans (wound inside out).
- **A Boolean whose result is scraps fails even where the scraps have large tolerances** (kernel decision 2311): the kernel's check of a result's volume let its own tolerances widen the margin without limit.
- **`Clean` merges faces of one curved surface whose shared edge has curves on them a little apart, inside its tolerance** (the kernel's decision 2292): three faces of one cone that stayed three, and merged after a STEP round trip, are now one.
- **A 2D offset whose medial axis loops fails over at once** (kernel decisions 2220 to 2222): `Offset` of a wire or
  face inwards past its curves' bends could spend seconds and gigabytes in the kernel before giving the same result (7.4
  s and 22.4 GB for a wire of 36 B-splines, now 0.05 s and 46 MB). Results are unchanged.
- **A Boolean whose result's faces don't close is made again, and fails if nothing closes it** (kernel decisions 2224 to 2226, 2228, 2229): the kernel's new checks of commons and cuts run on what comes out of the clean, as its other checks do. Where the faces of a near-touching result don't close, its volume depends on where it's measured from; the Boolean is made again (the other way round, then with a fuzzy value), and where that fails too it fails as any wrong result does (`Cut`, `Fuse`, `Intersect` and the operators throw; `Add`, `Subtract` and `Common` give the failure). A Boolean made again with a fuzzy value is now checked at the fuzzy value asked for, not the one it was made with, so a cut that removed nothing of a tool partly inside the part, which passed made again, now fails. Two cylinders of radius 5000 crossing just past a touch gave a common 1.4e-4 short; it now comes out right.
- **`Chamfer`'s time limit is set per call: `ChamferOptions.TimeLimit`** (kernel decisions 2185, 2186): the time the
  kernel's own construction may take where OCCT's chamfer fails, a `TimeSpan`, 20 s by default as before; any positive
  time up to 49 days raises or lowers it, and `Timeout.InfiniteTimeSpan` turns it off. Zero, a negative time or one over
  49 days is refused (`ArgumentOutOfRangeException`). It's wall-clock time, so the same chamfer can build on a quiet
  machine and fail at the limit on a busy one; the failure now says the limit used and how to change it (the guide's
  section 5).
- **`Fillet` of every edge of two crossing cylinders now builds** (kernel decisions 2193 to 2195): where a cylinder's rim is cut into arcs by a branch, OCCT fails at the four corners; Kerf rounds the rim first and then the branch's edges, which run on over the rim's rounding, and checks the result by the ball, failing it if that doesn't hold. 401 of 401 branch radii from 0.5 to 4.9 build, where none did.
- **`Chamfer` at a corner of convex and concave edges, where a chamfer along a wall's foot runs on past the walls' convex edge, now builds** (kernel decisions 2198, 2199): the chamfer ends against the other wall and the chamfer made before at its foot; OCCT fails there.
- **`Fillet` across a cylinder of exactly its radius, as a block's rounded corners with its foot filleted at their
  radius, now builds** (kernel decisions 2166 to 2168): the ball can't roll there, so the fillet is a piece of a
  sphere, which OCCT can't build; Kerf builds it and checks it by the ball and its volume, failing it if they don't hold.
- **A chamfer OCCT can't build on B-spline faces is now built, in about 14 s, with a limit of 20 s** (kernel decisions 2175 to 2179): the loft from a square to a circle with every edge chamfered, now builds at 544 of the 1,006 lengths it failed at, in 12 s on average; 227 (all those below about 0.016 among them) stop at the limit. Past the limit `Chamfer` fails with `modeling.chamfer-failed`, saying it couldn't be built within its time limit, with the kernel's `fillet.time-limit` and OCCT's own failure among its diagnostics. Chamfers that worked are unchanged.
- **`Chamfer` on a loft's B-spline faces now builds at lengths near 0.01 too, in about 11 s** (kernel decisions 2182, 2183): the loft from a square to a circle, every edge chamfered, at 0.01 to 0.014, where it failed at the 20 s limit. A Boolean with an edge lying close beside a B-spline face, without touching it, no longer takes seconds or minutes over that edge.
- **`Fillet` of constant radius now lies on the true rolling-ball surface** (kernel decisions 2156, 2158, 2162):
  OCCT's sections put it off by up to 2.4% of the radius, so volumes and areas move slightly (most by under 1e-4,
  fillets on a cone's sector by about 1.4%). A fillet no ball of its radius fits now fails rather than returning a
  surface off the ball.
- **`Fillet` where two cylinders meet and turn tangent, as in an equal tee, now builds** (kernel decision 2133):
  a branch of the same radius through a cylinder, filleted where they meet, failed at about one radius in five,
  mostly below 0.1; it now builds at every radius tried, each result checked by rolling the ball over it.
- **`Offset` of a loft from a square to a circle, outwards, now works** (kernel decision 2129): it failed at every
  distance, "Bad orientation of subshape", as round joins made a face of no area at each corner where the side faces are
  tangent, through `Offset` and `Offset3D` alike.
- **A fillet whose face narrows to a point between two of its edges is built** (kernel decision 2131): a fillet
  whose line just reaches a notch's deepest point, or along an edge whose faces are tangent at a point, was a
  `fillet.self-intersecting` failure, at some radii only in the second case; it's now built, its face in two meeting
  at that point.
- **A fillet or chamfer whose edges meet, or run along each other, fails** (kernel decision 2125): `Fillet` and `Chamfer`
  return the kernel's `fillet.self-intersecting` error, carrying the shape (`TryGetInvalid`) and naming the edges, the
  shorthand throws it with the advice to try a smaller radius, and `MaxFillet` stops below such a radius. OCCT #1570's
  part filleted at 5.5 is the case; at 5 it's clean.
- **`IsInside` classifies a point once, not twice, and asked point by point of one part reuses its classifier** (kernel
  decisions 2110 and 2111): the same answers, a fraction of the time and memory when many points are asked.
- **A Boolean proved wrong is made again before it fails,** as the kernel's are: with its inputs the other way round, then
  with a small fuzzy value (warnings `boolean.other-way-round` and `boolean.fuzzy-value`). OCCT #1629's thread cut, which
  failed, and its common, which failed too, are now right, through `Cut`, `Intersect`, `-`, `&`, `Subtract` and `Common`;
  `Add`, `Subtract` and `Common` give the kernel's warnings in their results' `Diagnostics` (kernel decisions 2103, 2104
  and 2115). OCCT #245's cut and common, of a sphere whose seam lies in a flat face, are right too, at a fuzzy value of
  a thousand tolerances (kernel decision 2117).
- **Parallel volumes, as a caller chooses** (kernel decision 2092): `using (ParallelVolumes.Use()) { … }` integrates the
  volumes that Booleans check, `Volume` and the mass properties measure on several threads, where a shape has 16 faces
  or more that aren't flat, with the same results to the bit; `Cut`, `Fuse`, `Intersect` and `ComputeVolume` take
  `parallelVolumes` for one call. Off by default: for one large part on an idle processor, not for parts built side by
  side (guide, section 9).

## 0.5.1

- **`Export3mf` writes closed meshes** (kernel decision 2191). In 0.5.0 a part whose faces had been placed by a move
  and a turn, such as a plate with a pocket cut by a moved and turned box, cylinder or text, came out with its mesh open
  along those faces' edges in slicers: each face had its own copies of its edges' vertices, some differing from the
  neighbouring face's in the last digits, and Bambu Studio and PrusaSlicer sliced it with stray fill. Faces now share
  their edges' vertices, so a closed part's 3MF is a closed mesh, with the same triangles and fewer vertices.
- **`ExportGltf` and `ExportStl`:** a vertex shared by faces has the same coordinates in each, so readers that join
  identical vertices join them; glTF also shares the vertex itself where the faces' normals agree.

## 0.5.0

- **`Text`, DXF export and drawing sheets:** build123d's `Text` and `ExportDXF`, and notes and sheets with a title block
  in SVG and DXF.
- **Quicker:** fusing small parts and collapsing chamfers are fast again (0.4.0's two slowdowns), and a user's enclosure
  builds about a third quicker than on 0.4.0. Guidance for building parts in parallel, and async import and export.
- **Failures you can catch:** every object that can't be made from its values throws `ModelingException`, and each has a
  `Make…` operation returning a `Result`.
- **Breaking:** `ModelingException` in place of the several types objects threw; no mutable collections handed out;
  `PageSize` moved to `Kerf.Drawing`.
- **A mesh further from its surfaces than the deflection says so,** with the kernel's warning
  `meshing.deflection-exceeded`, naming the faces and the furthest one's distance: `ExportStl`, `ExportGltf` and
  `Export3mf` give it in their results, and `Triangulate`, `Tessellate` and `TriangulateTree` raise it to `Warnings`,
  where `Triangulate` and `Tessellate` dropped the mesh's warnings (`meshing.faces-not-meshed` too). It's met at relative
  deflections (the exports' default) on small fillet tori, up to 1.14 times out; the meshes are unchanged (kernel
  decision 2071; the guide's section 7).
- **The guide's section 9 on building parts in parallel and the runtime's settings** (unit 14F): parts built with
  `Parallel.For` came out the same in 1.5 to 1.7 times less wall time on 4 processors; `TieredPGO` off and
  `CallCountingDelayMs` 0 cut a parallel run's processor time by 35% to 45%; the server collector suits an application
  that owns its machine, and the workstation collector a shared one (kernel decisions 2078 and 2080).
- **`Warnings.Capture` and `SkipClean` last until they are disposed, wherever that happens** (unit 14F): a scope disposed
  in another task ends on the flow that opened it too, where it stayed open (that flow went on skipping the clean, or
  collecting warnings); a task that outlives a scope no longer uses it, so its later warnings go to the enclosing scope
  still open, and its Booleans clean again; and `Cancellation.Use` likewise. Within one flow, nested and disposed with
  `using`, nothing changes. The guide's section 9 now says what may be shared between threads, Kerf's kept volumes and
  checks included (kernel decision 2076).
- **`TightCorners.Collapse` builds more of what it refused:** a tight arc beside a convex arc, corners of several arcs
  together, sides drafted by one angle, and corners that are B-splines, ellipses or Béziers where the collapse swallows
  them whole; a tight arc beside a concave arc, a curve swallowed only in part, and sides drafted by different angles
  are still refused, saying why (kernel decisions 2048 to 2050; the guide's section 5).
- **`MaxChamfer` and `MaxFillet` give the proved limit, less twice the shape's tolerance, where the limit itself can't be
  built and that can:** 1.6999998 for the guide's rounded box, whose corners close to a point at 1.7, where the search
  gave 1.594, and 9.9999998 for a fillet using up a face beside a slanted end, where it gave 9.944. Where the limit
  builds, or none is proved, the answers are as they were (kernel decision 2047).
- **STEP export copies less:** the header's FILE_NAME is rewritten in place, where the whole file was turned into a
  string and back; 13% to 18% fewer bytes on an enclosure's parts, the same files (kernel decision 2053).
- **A mesh at relative tolerances** (`MeshTolerances` with `Relative`) keeps spheres and tori within the deflection worked out for each face, where they could be several times out; some small fillet tori stay up to 1.14 times out beside a long boundary edge (kernel decisions 2056 and 2057).
- **A sketch object narrower than the tolerance fails, carrying its face,** where it was a valid face of no area returned
  as a success: `Ellipse(1, 1e-12)`, a `Trapezoid` or `Rectangle` 1e-8 high, `Circle(1e-12)`. A face whose mean width
  (twice its area over its perimeter) is under 1e-7 fails with `modeling.object-failed`, as a `ModelingException` from
  the constructor or a failure from `Operations.Make…` (`TryGetInvalid` gives the face). From 2e-7 they are valid as
  before (kernel decision 2059).
- **Async import and export** (unit 14G): `Importers.ImportBrepAsync`, `ImportStepAsync`, `ImportStlAsync` and
  `ImportGltfAsync`, `Exporters3D.ExportBrepAsync`, `ExportStepAsync`, `ExportStlAsync`, `ExportGltfAsync` and
  `Export3mfAsync`, by stream and by file, and `ExportDxf.WriteAsync`: the data read into memory asynchronously and
  then parsed, or made in memory and then written asynchronously, with the same results and bytes as the synchronous
  forms. A missing file or folder throws before the task starts. There are no async modelling operations: they're CPU
  work, run on the threads the caller chooses (kernel decision 2061).
- **The guide's section 9, "Running operations in parallel":** shapes and parts shared between threads, operations on
  many threads at once giving what they give on one (a new test builds, meshes, draws and exports parts on several
  threads against one), and how `Cancellation.Use`, `Warnings.Capture` and `SkipClean` follow threads and `await`s,
  with a `Parallel.ForEach` and a `Task.WhenAll` example. Its later sections are now 10 and 11 (kernel decision 2062).
- **A Boolean whose result nearly touched is checked at points** (the kernel's decision 2066): a result with a tolerance
  over 1e-5 and at most 64 faces that points prove wrong now throws, as a wrong volume does; a fuse of cylinders of radius
  5000 nearly crossing, 16.5% short, was a success. Checking results also costs less: ordinary parts' Booleans allocate
  about 10% less (decisions 2063 to 2068).
- **Notes as outlines are filled in DXF 2013:** each letter's contours (outer and holes) are a solid `HATCH` in the
  notes' layer and colour, under the contours, which stay, so a viewer such as LibreCAD draws the text filled as the
  SVG does, where it drew it hollow. `new ExportDxf(fillOutlines: false)` writes the contours alone, as before (for a
  laser cutter engraving outlines, say). R12 has no `HATCH` and is unchanged (kernel decision 2042).
- **Breaking: no mutable collections handed out** (unit 13P, kernel decision 2044): `edge.ConnectedFaces(parent)` and
  `ElementsOfType<T>()` return a `ShapeList` (they returned a `List`), `ModelHistory.Modified` and `Generated` an
  `ImmutableArray<Shape>` (an array), and `MatrixOfInertia` an `ImmutableArray<ImmutableArray<double>>` (a
  `double[][]`). Indexing, `Count` or `Length`, `foreach` and LINQ work as before, with the same values in the same
  order; code that added to or wrote into the result copies it first (`[.. result]`). The modelling layer's public
  API is listed in docs/public-api.txt, which a test keeps current.
- **Text in DXF:** `ExportDxf` writes a drawing's notes (`Kerf.Drawing.DrawingNote`) on a `"notes"` layer, as closed
  polylines of their outlines by default or as TEXT with a text style for each font (`textOutput: TextOutput.Text`;
  R12's text is ASCII, so other notes stay outlines there, with the warning `modeling.dxf-text-as-outlines`), and
  `AddNotes` adds notes alone. A drawing sheet (`Kerf.Drawing.Sheet`) is written as any drawing is; the guide's
  section 8 has one (kernel decisions 2030 to 2033).
- **Breaking:** Kerf.Modeling's unused `PageSize` enum has gone; `Kerf.Drawing.PageSize` has its values, and ANSI C to E.
- **DXF export:** `ExportDxf`, build123d's `ExportDXF`, writes sketches, faces, wires, edges and line drawings to DXF
  for other CAD programs and laser cutters: layers with colours, line types and weights, units in the header, lines,
  arcs, circles, ellipses and splines exactly (rational ones with their weights, where build123d approximates), and the
  hidden lines of a drawing on their own layer. DXF 2013 by default, R12 for older programs (kernel decisions 2009
  to 2011).
- **Breaking: an object that can't be made from its values throws `ModelingException`,** one type carrying the error a
  `Result` would (`Error`, with its code, and `Diagnostics`), where it threw `ArgumentException`,
  `InvalidOperationException` or, from a few, the kernel's own exceptions. **Each object has a `Make…` operation
  returning a `Result`** instead (`Operations.MakeTriangle`, `MakeSpline`, `MakeConstrainedArcs`, …, as
  `MakeConvexPolyhedron` was). New codes: `modeling.no-solution`, `modeling.limit-not-reached` and
  `modeling.object-failed`. `ModelingException` is an `InvalidOperationException`, and the operators' and topological
  methods' failures are one too; code catching `ArgumentException` for an object's geometric failure must catch
  `ModelingException` (kernel decision 2013). An argument wrong on its own (a null, too few points, a missing angle)
  is still an `ArgumentException`.
- **`RectangleRounded` of radius 0 is the rectangle,** where it threw; a negative radius is an `ArgumentException`.
  **A large `Triangle`** (sides of 1e10, whose lengths come out 8e-6 from the solver's) finds its edges, where it
  threw. **`Rectangle` of a size 0** fails as `Box` does, where it returned a face that isn't valid as a success. **A
  closed `FilletPolyline` of two points** fails saying so, where it threw an index error. **`SlotCenterToCenter`
  and `SlotOverall` too short to have a side** fail as `ModelingException`, where the kernel's internal exception
  escaped. **`ConstrainedArcs` and `ConstrainedLines` with no solution** say so (`modeling.no-solution`), where
  they said the selector returned nothing (kernel decision 2013).
- **An operation reports the kernel's refusal of a value as a failure every time,** `kernel.invalid-argument` in context
  ("box 0 × 1 × 1 failed: …"), where after many calls the JIT's optimisation could make one throw `ArgumentException`
  or lose its context (an extrusion along a zero vector, a box of size 0, and a cone, sphere, torus, circle or Bezier
  curve refused; kernel decisions 2014 and 2028).
- **`Text`** (unit 13E): build123d's text, a sketch of a string's faces with holes in letters as holes, to emboss or
  engrave, with its font, style, alignment, text on a path, single-line width and rotation; `Operations.MakeText` gives
  it as a `Result`. On the same font file it gives build123d's faces, areas and bounding boxes to 1e-13. Fonts are found
  among the installed ones, or read from a file, by the kernel's own reader; where one isn't installed, Kerf's own
  Liberation Sans stands in, which has Arial's widths, with a warning. A character the font has no glyph for fails,
  naming it (the kernel's decisions 2018 to 2024). **Breaking:** the unused `FontStyle` and `TextAlign` enums of
  Kerf.Modeling are the kernel's `Kerf.Fonts.FontStyle` and `TextAlign`, with the same members.
- **A `Cylinder`, `Hole`, `Sphere`, `Torus` or `Wedge` too small to be valid fails, and a `Rectangle` 1e-9 wide,**
  where each returned a shape that isn't valid as a success; **a `Superellipse` about 1.5e-7 wide and a `Triangle`
  with a side under the tolerance** fail as `ModelingException`, where they threw `InvalidCastException` and
  `InvalidOperationException` (kernel decision 2029).
- **Fusing a small part onto a large one is quick again:** a detent bump on an enclosure's door now takes less time than in 0.3.0 (0.4.0 took 4 to 5 times as long). A screw boss inside the door takes 1.3 to 1.4 times 0.3.0's time, against 4 to 5 in 0.4.0. The results are the same (the kernel's decisions 2034 to 2038).

## 0.4.0

- **Silent wrong answers found and fixed,** and failures that say why: a chamfer or fillet too large says what fits,
  2D offsets are within 0.1% of the distance, and `ConvexPolyhedron` builds from any points whose hull has volume. New:
  chamfers past tight corners, see-through parts in pictures, and `Operations.MakeConvexPolyhedron` giving a `Result`.
- **A part built by many cuts and fuses is about a sixth quicker,** at 0.94 times build123d's time on native OCCT for
  ordinary extrude-and-cut parts (the kernel's decisions 2000 and 2001).
- **Breaking:** `Kind.Tangent` and `MeshTolerances.ControlAllSurfaces` have gone.
- **`Chamfer` refuses a length past the tightest convex arc in a face beside its edges, saying what fits,** as `Fillet` does for a radius: "the most that fits is 1.7, the radius of the tightest convex arc in a face beside them", `modeling.chamfer-failed`, where it built a broken shape and failed with `result.invalid`. A chamfer by a length and an angle past it came back valid but wrong, and now fails (kernel decision 1985). **A chamfer that's built broken says it couldn't be built at that length**, after the faults (1986). **`MaxChamfer`**, beside `MaxFillet`, finds the largest length that builds, not trying past what the geometry allows (1987).
- **Chamfer past tight corners:** `Chamfer(…, options: new ChamferOptions { TightCorners = TightCorners.Collapse })` chamfers a rounded prism's end, or a housing's, by more than its corners' radius, letting each corner collapse to a point, where it was refused and needed a hull or loft by hand (kernel decision 1988). Off by default; below the corners' radius it changes nothing. A Kerf addition: build123d has nothing like it.
- **Pictures can show see-through parts:** give a `SceneItem` a colour with an opacity under 1 (kernel decision 1998).
- **`Wire.MakeConvexHull` and `MakeHull` are 100 to 5,000 times quicker and touch curves exactly:** a section of lines and arcs in about a millisecond, where 120 lines took 29 s and 4.6 GB. Areas agree with before to 1e-4 or better, closer to the exact hull (kernel decision 1997).
- **`ConvexPolyhedron` gives a valid solid for any points whose hull has volume, with one face for each flat side,** where points 1e-7 to 1e-6 apart, or a side with a run of close points, threw. It's about 50 times quicker on a few hundred points, and no longer crashes on a few thousand. Points closer than 1e-6 count as one. A set with no volume throws `ArgumentException` saying why; **`Operations.MakeConvexPolyhedron`** returns the same as a `Result<Part>`, failing with `modeling.hull-failed` (kernel decisions 1993 and 1996).
- **`Wire.MakePolygon(…, close: true)` closes a polygon whose ends are within 1e-6,** where ends 1e-7 to 1e-6 apart gave an open wire (kernel decision 1994).
- **A part built by many cuts and fuses spends about a third less on its Booleans' checks,** with the same results: the volume check no longer measures each result twice, and fusing a second boss or rib onto a part allocates about a third less (kernel decisions 2000 and 2001). On eight ordinary parts, the Booleans now take about as long as native OCCT's.
- **`Kind.Tangent` has gone** (a breaking change): an offset's kind is `Kind.Arc` or `Kind.Intersection`. In a 2D offset the tangent join gave the intersection join's result or nothing at all, and `Offset3D`, `Hollow` and a solid's `Offset` threw on it (kernel decision 1982). Use `Kind.Intersection`.
- **An ellipse or spline offset inwards past its sharpest bend is within 0.1% of the distance,** where it was up to 1% off, silently (kernel decision 1980). **A closed curve whose offset comes out open fails** as `modeling.offset-failed`, where `Operations.Offset` threw (decision 1981).
- **`Importers.ImportStep` past `ImportLimits.MaxBytes` or `MaxEntities` fails as `exchange.limit-exceeded`,** as documented and as BREP does, where it was `exchange.failed` (kernel decision 1965).
- **A 2D offset that closes up now fails, saying so, instead of throwing out of `Operations.Offset`** ("leaves nothing: the shape closes up at that distance", `modeling.offset-failed`), and a face that closes up is no longer an empty success. **A shape offset inwards past a waist gives each piece,** a dumbbell its two discs, where it threw. A face of several that closes up is left out with a warning. **A hole whose offset fails now fails the offset,** where it was silently left out (kernel decisions 1956 and 1957; the kernel's `docs/offset2d-survey.md`).
- **`Offset3D` and `Hollow` of a cone with its apex, inwards with round joins, now give the right solid,** made with mitres, with a warning that `Operations.Offset` returns as `offset.join-changed`; before, `Offset3D` gave a shape with no solid in it, and `Hollow` failed. **An offset or hollow solid that comes out nonsense now fails, holding the shape,** where it gave a volume of 2e100, or a repair that filled the wall, as a success (decisions 1947 and 1948).
- **`MeshTolerances.ControlAllSurfaces` has gone** (a breaking change): a mesh keeps to `Linear` on every kind of surface without it, by default, with no more triangles (kernel decision 1954). Remove it from a constructor or `with`; nothing else changes.
- **`Solid.Extrude` along the profile's plane and `Solid.MakeLoft` of sections in one plane now fail,** where they gave a solid of no volume.
- **A loft whose recovery runs out of memory says so,** rather than that it couldn't be recovered (kernel decision 1943).
- **Round all of a cube's edges to half its side and get a sphere, all of a bar's for a capsule,** and likewise slanted ends, a chain round a top, and an L's top. `MaxFillet` gives the radius that just fits, where it gave a little less.

- **Round a disc's rim to its full height, make a full round, a hemisphere or a sphere from a short cylinder:** these used to fail, and now give exact tori and spheres.

- **A fillet too large for a circular edge, such as a cylinder's rim, says what fits,** and `MaxFillet` doesn't try above it.

- **`Center` and `Plane(face)` are exact for a planar face bounded by lines and circles,** and far quicker, so the last digits of what's built on one can change.
- **An extrusion with nothing to merge skips its clean,** with the same shape and order, for a quarter to a half fewer bytes (the kernel's `docs/performance.md`).
- **A fillet that can't fit fails at once and says what does,** where it could take seconds; a radius a hair from the limit, either way, is the limit. `MaxFillet` gives the same answers with fewer tries (the kernel's `CHANGELOG`).

## 0.3.0

- **Bento's examples recalculate about 4.6 times as fast as at 0.2.0, with 72% fewer bytes:** 265 ms from 1,211 ms, and 126 MB from 450 MB, with ReadyToRun (the kernel's `docs/performance.md`).
- **Recalculation and a parallel round are about a fifth quicker, with about a fifth fewer bytes,** on Bento's examples, with the same shapes and meshes (a loaded machine). `Volume` and `Area` are exact on planar faces, so they can differ from before in their last digits.
- **`Volume` of a compound counts its solids at any depth,** and a compsolid's; a box in three nested compounds had a volume of 0.
- **`&` no longer returns an invalid solid** when a clean would spoil its good result.
- **Equal cylinders that nearly cross are right,** and a failing fillet fails sooner (the kernel's `CHANGELOG`).
- **Fillets and chamfers that just fit work:** radius 10 on one edge of a 10 mm cube gives the quarter cylinder it should, as do two fillets that meet on a face and a chamfer of a face's whole width, on straight edges between planes. A radius that's too large says so and says what fits, in place of "no starting solution". `MaxFillet` finds such a limit exactly, and no longer throws on a cylinder's rim when its last try fails (decisions 1847 to 1850).
- **A modelling call can be stopped:** inside `using (Kerf.Cancellation.Use(token))` every operation obeys the token, operators and constructors included (`docs/11t-bento.md`).
- **What used to end the process is a failure:** an assembly or compound nested more than 64 levels, which died at 300 to 3,000; a long loop of moves, which now also stays linear; and files nested too deep.
- **Requests too large to be meant fail at once:** a pattern of more than `LocationList.MaxCount` (10 million) locations, a tessellation of more than 10 million triangles.
- **A Boolean whose result is proved wrong fails, carrying the shape:** a cut larger than its object, a fuse smaller than its larger input, a solid inside out in the result, an empty common of solids that overlap, and the like, which used to be a valid shape with the wrong answer. As for an invalid result, `#VALUE!` in a cell and `ModelingDiagnostics.TryGetInvalid` for the shape (kernel decisions 1860 to 1868).
- **Areas and volumes are integrated precisely (a bug fix; results change):** `Area`, `Volume`, `ComputeVolume`, and sorting and grouping by them, to a millionth of each face's contribution, and the moments of inertia to 1e-9. OCCT's default of a fixed number of points was 6.5e-5 out on an introductory example, and can be 3.7% out on swept and B-spline faces. Over Bento's eleven examples this costs no more. `Center()` and `new Plane(face)`'s origin are on the precise path too, at 1e-9: a curved wall's centre was a whole unit out on a part 100 across.
- **A partial torus is a slice of the tube (a bug fix; results change):** `new Torus(…, minorStartAngle, minorEndAngle)` and `Solid.MakeTorus` close the arc of the section with a straight line. They used to make OCCT's solid under the arc, closed by flat discs to the axis: 210.6 and not 53.5 for the outer half with R = 5, r = 1.
- **A default sweep that fails tries another frame:** the Frenet frame, then the discrete one, as long as the result is valid (OCCT #1630). The operation's result carries a warning (`ModelingDiagnostics.SweepWarning`) naming the frame used; a shape's own `Solid.Sweep`, `Face.Sweep` and `Shell.Sweep` raise it through `Warnings`.
- **A sweep that encloses no volume fails and says why:** a `SweepMode` direction square to the path, or a path in the section's plane, gave a "valid" solid of no volume.
- **`OneD` and `TwoD` have gone from the public API:** `edge.ConnectedEdges(parent)`, `edge.ConnectedFaces(parent)` and `Wire.Combine(edges, tolerance)` replace them (its default tolerance is 1e-9, not 1e-6); `SortWiresByBuildOrder` is internal.
- **Typed parameters where there were `object`s:** a small `SweepMode` for `Solid.Sweep` and `SweepMulti` (a `Vector3D`, `Direction3D`, `Wire` or `Edge` converts to one), `CurveLimit` for `edge.TrimToOther`, `CurveLimit` for `shape.Intersect` too, and overloads of `FindIntersections`, `FindIntersectionPoints` and `ShapeOf`. The wrong type now fails to compile.
- What Bento has to change: [docs/answers-bento.md](docs/answers-bento.md).
- **Lengths are true (a bug fix; results change):** `Length`, `PositionAt` and the kernel's `LengthBetween` and `ParameterAtLength` were up to 1.5% out on uneven curves, as OCCT's are: an ellipse of 10 by 1 measured 41.24 for 40.64, and half way along a symmetric curve wasn't its middle (decision 1768).
- **Bugs that tests of their own found (unit 11J):** `BoundingBox` of a sketch off XY stays where the sketch is; `ProjectPoints` accepts a plane's own origin; `ParseNaca4` refuses five-digit and malformed codes; `(Solid)new Box(...)` works. **These now throw `ArgumentException`:** a scale by zero, unless the shape has no extent on that axis (was a collapsed shape); `Revolve` with an arc of 0 (was a full turn); `Torus` with a minor circle reaching its axis (was a solid through itself). Decisions 1769 to 1774.
- **No operation reports success for an invalid result (breaking).** A Boolean, sweep, loft, offset, fillet or chamfer whose result isn't valid fails
  with `result.invalid`, and the message says why; a sweep's "invalid solid" warning and `modeling.fillet-failed` for an invalid fillet are now this.
  `TryGetInvalid` on a result, or `ModelingDiagnostics.TryGetInvalid` on what a shorthand threw, gives the shape. A clean that would spoil a good Boolean is
  left out, with a warning. `docs/11r-bento.md` says what this means for a cell (decisions 1742, 1791 to 1796).
- **Names, cleaned up (no results change; `docs/clean-up-bento.md` lists what Bento changes):** every object's height is `Height` (was `BoxHeight`,
  `RectangleHeight`, `ConeHeight`, `CylinderHeight`, `TrapezoidHeight`, `SlotHeight`). `Polygon.Pts` is `Points`. `StlExportOptions` says
  `LinearDeflection` and `AngularDeflection`, as the glTF and 3MF options do. `DPrism` is `DraftPrism`. `GeomAdaptor()` is `AsCurve()` on edges and
  wires and `AsSurface()` on faces. `Triangle`'s parameters are `sideA` to `sideC` and `angleA` to `angleC`, as its properties are, and
  a few other parameters have full names (`trsf` → `transform`, `lefthand` → `leftHanded`).
- **Gone:** `SlotArc`, deprecated: use `SlotCurve`. `TopologyUtils` and `OneD.OffsetTopodsFace` are internal.
- **Quicker to open:** the first use in a process takes about a third less time (745 ms to 509 on Bento's examples), for packages about 20% larger. Results don't change. Grouping by a measure no longer boxes its keys.
- **`MeshTolerances.ControlAllSurfaces`,** off by default, and its documentation no longer promises a maximum deflection: a long fillet can stray from it.

- **`shape.BoundBox()` is now `shape.Bounds()`,** beside the kernel's `BoundingBox()`, which has a different default. Its `tolerance`
  argument, which did nothing, has gone.
- **STEP's header names Kerf:** `Kerf.Modeling` as the originating system, and the kernel's other changes.
- **Messages in Kerf's terms:** `Plane`'s and the shapes' messages no longer name OCCT's types.
- **`StepExportOptions.CleanDuplicates`** merges exactly equal entities when writing STEP. Off by default.
- **Faster recalculation:** `Extrude` until a surface no longer measures exact distances when bounds settle which surface it is, and
  `MeshTolerances.For` is about ten times quicker on filleted parts. Results don't change.
- What Bento has to change: [docs/11l-bento.md](docs/11l-bento.md).

## 0.2.0

The first release as Kerf.Modeling, replacing `Build123d` and `Build123d.OcctNet`. Every name and most signatures changed from the `OcctNet.*` and `Build123d` packages, and there's no compatibility
layer. Before 1.0 a minor version may break the API again.

- **One set of shapes and values:** shapes are the kernel's structs, with build123d's conveniences as extension members;
  `Part`, `Sketch`, `Curve` and `Assembly` are the modelling objects; points, vectors and boxes are the kernel's
  (`docs/one-set-of-shapes.md`).
- **A .NET API:** no Python conventions, typed options, and selectors in .NET's terms.
- **Results:** operations, importers and exporters return `Result`; operators throw.
- **Managed only:** it runs on Kerf.Kernel's public API, with no native backend and no Schematiq.Collections.
- **Images:** SVG and PNG through the kernel.

The units, oldest first:

- Kerf's unit 10B: `Build123d` calls OCCT.NET's types directly, under OCCT's names: OCCT.NET's structs, nothing
  disposed. `Build123d.OcctNet` (the generated layer that gave OCCT.NET the native binding's API) is gone, and so is the
  native backend (`Build123d.Occt`, its shim, bindings, generator and native build, `tools/pack.ps1`,
  `-p:Build123dBackend`). `Build123d` builds against the repository's kernel only: `UseOcctNetPackages` and
  `OcctNetVersion` are gone, as it uses kernel members the published packages don't make public.
- Kerf's unit 10E: the package and assembly are `Kerf.Modeling`, the namespace `Kerf.Modeling` (was `Build123d`), over the
  renamed kernel (`Kerf.Kernel.*`): the kernel types it shows are the kernel's new names (`Kerf.Geometry.Point3D`,
  `Kerf.Topology.Shape`…). Its own classes keep their names (`Shape`, `Edge`, `Box`…) until unit 10M merges its shapes
  onto the kernel's. No behaviour changes.
- Kerf's unit 10F: a failure in the kernel says what was being done again, as it did before 10B: the primitives,
  lofts, extrusions, revolutions, sweeps, thickening, triangulation and Booleans throw a `Kerf.KerfException` whose
  message starts with the operation ("box 0.0 × 1.0 × 1.0 failed: …", "extrude until / extrude failed: …"), whose
  diagnostics are the kernel's (a failed Boolean's alerts, with their codes and shapes) and whose inner exception is the
  kernel's own (OCCT.NET's exception type before). A STEP file that can't be read keeps its `ArgumentException`, with
  the exchange status's message. The 2D chamfer's history is read without an exception per vertex.
- Kerf's unit 10H4: `Fix`, the 2D chamfer and `FixDegenerateEdges` hand the shape to ShapeFix directly instead of a
  private copy: the kernel's healing no longer writes into its input, so the results share what wasn't fixed. Results
  are otherwise as before.

- Kerf's unit 10J: the kernel's `NCollection_Map` is `HashSet<T>`; the two places the layer used it (`ShapeHistory`,
  `Wire`) follow. No behaviour changes.
- Kerf's unit 10H3: the kernel's extrusions, revolutions, sweeps and lofts no longer copy their inputs. Results are
  as before: extruding a face taken from another part gives a solid that shares the face, its edges and vertices with
  the part, which stays unchanged (new tests: `ConstructionInputsUnchangedTests`).
- Kerf's unit 10H5: fillets, chamfers, offsets, shells, thickenings and drafts no longer copy the part at the kernel's
  entry: the results share the faces the operation left alone, and the part is never written. Results are otherwise as
  before.
- Kerf's unit 10K1: `Face.MakeSurfacePatch` with `ContinuityLevel.C2` constraints works (the kernel's MakeFilling threw
  on G2), and `C1` keeps meaning tangent continuity.
- Kerf's unit 10H6: triangulating a part no longer copies it in the kernel: the mesh is written in a working overlay,
  and copying it out allocates less than half what it did (the normals go straight into the buffer).
  `ShapeMeshTests.ABigMeshComesOutQuickly` checks the allocation and the best of five runs instead of one timing, which
  failed on loaded machines. Results are as before.
- Kerf's unit 10J2: the kernel's `NCollection_DataMap`, `NCollection_DynamicArray` and indexed maps are `Dictionary`,
  `List`, `IndexedSet` and `IndexedMap`; the layer's uses (`Vertex`, `OneD`, among others) follow. No behaviour changes.
- Kerf's unit 10K2: `Face.Chamfer2D` chamfers the face with the kernel's MakeFillet2d again, as build123d did before it
  worked around OCCT's merging of a holed face's wires into one (the kernel keeps them apart now): a chamfer on a face
  with holes is one operation, and its history comes from the kernel. `Face.Fillet2D` keeps build123d's wire-by-wire
  fillet.
- Kerf's unit 10L1: the kernel's geometry and topology getters became properties (`X`, `Direction`, `Type`,
  `Placement`…) and `Distance`/`Angle` became `DistanceTo`/`AngleTo`; the layer's call sites follow, rewritten by
  the same tool. The layer reaches the kernel's now-internal engine through `InternalsVisibleTo` until 10M. No
  behaviour changes.
- Kerf's unit 10L2: the kernel's `GlueMode`, `FilletShape`, `OffsetMode`, `TransitionMode` and `ParametrizationType`
  moved into its public namespaces (`GlueMode.GlueOff` is `GlueMode.Off`); the layer's call sites follow, rewritten by
  kerf-rename. No behaviour changes.
- Kerf's unit 10L3: STEP is written and read, and STL, glTF and 3MF written, through the kernel's public
  `Kerf.Exchange` (`Step`, `Stl`, `Gltf`, `ThreeMf`, `ModelNode`), and `Triangulate` meshes through `Kerf.Meshing`'s
  `Mesher`, which meshes in a working overlay instead of a private copy. The files are byte for byte as before (the STEP
  native references pass unchanged). The STL and glTF readers and BREP import keep their glue until 10M.
- Kerf's unit 10K4: the kernel's 2D constraint solvers are right, so the constrained arcs and lines use their
  tangency points as given: no parameter offset for enclosed solutions, no re-intersection for tangent and oriented
  lines. Constrained arcs tangent to three curves now work on free-form curves (the third tangency threw). Two
  identical circles raise "Unable to find common tangent line(s)" (they gave no lines).
- Kerf's unit 10M1: the layer calls the kernel's public API alone (the kernel gives it no `InternalsVisibleTo`), and
  its public API shows no engine type: `Vector(Xyz)`, `ToGpXyz`, `Color(ColorWithAlpha)`, `ToQuantityColorRgba`,
  `BoundBox.FromBndBox`, `OrientedBoundBox.FromBndObb`, `ShapeHistory.FromBoolean`, `FromUnify`, `FromSewing` and
  `FromAlgorithm(MakeShape)` are gone or take the kernel's public types (`ToKerfColor`, `FromBoundingBox`,
  `FromOrientedBox`, `FromHistory(Kerf.Topology.ShapeHistory)`); `Edge.GeomAdaptor()` and `Wire.GeomAdaptor()` return
  the kernel's `EdgeCurve` and `WireCurve`. `Meshed` is gone (the kernel never stores a mesh on a shape). Numbers print
  as .NET's invariant text ("1", not Python's "1.0") and `ToString(format)` takes .NET formats ("G6", "F2"); `Repr()`
  is gone. A kernel failure is still a `KerfException` in context; an argument the kernel refuses first is one too
  (`kernel.invalid-argument`), and BREP data that isn't BREP is `exchange.malformed`. STL, glTF and BREP are read
  through `Kerf.Exchange`. Results are unchanged: volumes, face counts, the STEP references byte for byte, the
  Python-reference tests at their level. `docs/10m1-bento.md` lists the members Bento sees renamed or removed.
- Kerf's unit 10M2: the public API is redesigned for .NET; `docs/10m2-bento.md` lists every member renamed, removed or
  retyped, and `docs/name-map.md` maps Python build123d to the new names. Selections are typed extension methods on any
  sequence of shapes, beside LINQ (`Where(GeomType.Plane)`, `ParallelTo(Axis.Z)`, `OrderBy(Axis.Z)`,
  `GroupBy(ShapeKey.Area)`, LINQ's `Last()`); the string selectors, the list operators and `First`/`Last` properties
  went. A Part, Sketch or Curve combines into its own class (`Part + Shape` is a `Part`; `Add`, `Subtract`, `Common`),
  and `Mirror`, `Scale`, `Split`, `Offset` and `Sweep` are typed for them. `Extrude`, `Sweep`, `Offset` and `Thicken`
  take options records (`Operations.ExtrudeOptions`…), and an extrusion up to a target is its own overload. Expected
  failures are `KerfException`s with codes (`ModelingDiagnostics`), or `Result<T>` from the `Try` forms
  (`TryFillet`, `part.TrySubtract`…); `DraftAngleError` went; null inputs throw `ArgumentNullException`; messages are
  .NET sentences. `Mode`, the tuple conversions (`new Vector(1, 2, 3)`, `new Alignment(x, y)`, `new Tangent(edge,
  tangency)`), `%`, `^` and `&` on geometry went. `PySet`, `PyComparer` and `PyMath` are .NET (`PointOrder`,
  `KeyComparer`, `Numerics`) with the same results. `ToGp…` are `ToPoint3D` and the kernel's other names, `Wrapped` is
  `KernelShape`. Results are unchanged: volumes, face counts, the STEP references, the Python-reference tests.
- Kerf's unit 10M3: no `KerfException`. `Operations`' `Fillet`, `Chamfer`, `Extrude`, `Loft`, `Revolve`, `Sweep`,
  `Offset`, `Thicken` and `Draft`, the `Add`, `Subtract` and `Common` of a Part, Sketch or Curve, and the importers
  return `Result<T>`; the `Try` forms went. The operators, the objects' constructors and the topological shapes' own
  methods return the value, as the shorthand for inputs known to work, and throw `InvalidOperationException` with the
  same message on failure. A failed thickening, solid offset or unrecoverable loft is a failure with a code
  (`modeling.thicken-failed`, new; `offset-failed`; `loft-failed`), and data an importer can't read the exchange's
  diagnostic, where they were exceptions. Results are unchanged. `docs/10m3-bento.md` lists what changed for Bento.

Phase 10 (part): no Schematiq.Collections (unit 10P1).
- `ShapeList<T>` holds an `ImmutableArray<T>`, and the package no longer depends on Schematiq.Collections. No public signature
  changed, and results are the same; `Add` and `AddRange` now copy the list. `docs/10p-bento.md` lists what changed for Bento.
- Kerf's unit 10P2: the exporters return `Result` with the exchange's diagnostics, where they returned `bool` and threw,
  and take options records (`StepExportOptions`, `StlExportOptions`, `GltfExportOptions`, `ThreeMfExportOptions`). The
  kernel's values refuse misuse with .NET's exceptions, which the layer reports as before. KERF0003 now covers the layer,
  and finds nothing. Results are unchanged. `docs/10p2-bento.md` lists what changed for Bento.
**Tests (unit 10P3).** Every public member runs in a test (`PublicMemberTests`). The packaging test is `ExtensionLoadTests`, reading `KERF_MODELING_LIB`.

**One set of shapes (unit 10Q, question 56).** The layer uses the kernel's shapes: no `Shape`, `Vertex`, `Edge`, `Wire`, `Face`, `Shell`, `Solid`, `Compound` or `ShapeType` of its own, and its conveniences are extension members on the kernel's structs. `Part`, `Sketch`, `Curve` and the new `Assembly` derive from `ModelShape`, which carries the label, colour, construction flag and history. A list remembers what it was selected from (`Origin`); what needed a parent reads that or takes it as an argument. `Color` is the kernel's (`ColorExtensions`: `Color.Parse`, `FromCode`, `Rgb`). `ShapeHistory` is `ModelHistory`. `Shape.ProjectFaces` no longer throws where a projection is a shell. Results are unchanged. `docs/one-set-of-shapes.md` is the design, and `docs/10q-bento.md` lists every change. `Vector`, `BoundBox` and `Matrix` are still the layer's, for the reasons there.

**One set of values (unit 10Q2).** `Vector`, `BoundBox`, `Matrix` and `Tangency` went, for the kernel's `Point3D`, `Vector3D`, `Direction3D`, `BoundingBox`, `GeneralTransform3D` and `Tangency`, with extension members. A position is a point, an offset a vector; the tolerance is `IsNear` and `PointComparer`. On a struct, `Edges()` and the rest are the selection, as on a `Part`, and `IsClosed` means closed. `IsUnbounded` is `IsInfinite`. A file importing every namespace qualifies nothing common. Results are unchanged, to the byte on Bento's examples. `docs/10q2-bento.md` lists what changed for Bento.

## 0.1.0

- OCCT's failures reach the caller as OCCT.NET's exceptions (`Standard_Failure` and its subclasses, with `OcctType`),
  until results replace them: `OcctException`, `OcctContext` and the "… failed:" prefix are gone. No more native
  faults or memory pressure (`Extras.AddMemoryPressure`, `MemoryPressureOf`).
- A wire's `Triangulate` and `TriangulateTree` work: they threw `InvalidCastException`.
- `Wire.Fillet2D`'s history matches native's on OCCT.NET: the fillet records the finished wire's edges, not each edge
  MakeWire returned on the way, which OCCT.NET may since have replaced in a copy (`Fillet2DTests.FilletRecord`).
- `ShapeList<T>` is over Schematiq.Collections (`ISchematiqList<T>`, 1.0.0-beta.1 from nuget.org), the version Bento
  ships, in place of Bento.Collections 0.4.0; the local feed and `tools/pack-bento.ps1` are gone.
- OCCT.NET is the default backend, from its packages on nuget.org (`OcctNetVersion`, 0.1.0-preview.3), or from an
  OCCT.NET checkout's projects with `-p:OcctNetRoot=<checkout>/`. A fresh clone builds and tests with `dotnet test`.
  Native OCCT is opt-in with `-p:Build123dBackend=Native` (into `bin-native`, `obj-native`), kept as the reference
  OCCT.NET's oracle compares against, and no longer published; `tools/pack.ps1` packs it locally, as `0.1.0-native`,
  for its load-context test only. `Build123dNativeRoot` takes the native build from another checkout.
- A shape log for the differential run (OCCT.NET's unit 9D2): with `BUILD123D_SHAPE_LOG` naming a folder, every new
  kernel shape a `Shape` wraps is written there as BRep text, one file per test, with the build123d call that made it
  and a digest of its vertices' exact points. Off, it costs one static field read; on, it only reads the shapes. Run
  the suite one test at a time with it (`-- xUnit.ParallelizeTestCollections=false`); OCCT.NET's
  `tools/b3d-differential.ps1` runs it on both backends and compares the logs.
- A spike: `-p:Build123dBackend=OcctNet` builds `Build123d` on OCCT.NET, the managed port of OCCT, with no native
  libraries (`src/Build123d.OcctNet`, generated by `tools/generate-occtnet.ps1`). Native OCCT stays the default.
  On OCCT.NET's phase 7, 3D fillets, chamfers, offsets, thickening, drafts and `BRepFeat` (extrusion until, split by
  perimeter) are forwarded too; what OCCT.NET hasn't ported (STEP) throws `NotSupportedException`.
- Import and export, as build123d's `importers.py` and `exporters3d.py`: `Importers.ImportBrep`, `ImportStep`,
  `ImportStl`, `ImportGltf` and `Exporters3D.ExportBrep`, `ExportStep`, `ExportStl`, `ExportGltf`, `Export3mf`. Streams
  first, file paths on top; `ImportLimits` for hostile data; cancellation. STEP on both backends, written byte for byte
  as native OCCT writes it and read to the same shapes, without names, colours or assemblies yet. STL, glTF and 3MF
  on the OCCT.NET backend only, over OCCT.NET's writers and readers.
- The OCCT.NET backend forwards `STEPControl_Reader` and `Writer` (OCCT.NET's phase 8): no class throws "not yet
  ported" any more. It references `OcctNet.DataExchange`.
- STEP's names, colours and assemblies on the OCCT.NET backend, as build123d's `import_step` and `export_step`, through
  OCCT.NET's STEPCAFControl and its assembly tree (`Extras.ReadStep`, `WriteStep`, `StepKeepsAssemblies`). A STEP
  stream that refers to other files is refused. Natively STEP stays shapes alone (XCAF isn't bound).
- `BoundingBox()` bounds faces holding only triangles (STL, glTF) by their triangles, rather than giving an empty box.
- `IntroductoryExamplesTests`: the 37 introductory examples that need no text, in algebra mode, checked against
  native OCCT's volumes and face counts.
- The native `TopoDS_Iterator` keeps the shape it iterates alive. OCCT 8's iterator holds no reference to it, so a
  shape reachable only through its iterator could be finalized, and its children freed, mid-iteration.

- Licensed under Apache-2.0.

The first packages, for Bento's 3D-models extension.

- Geometry: Vector, Axis, Plane, Location, Rotation, Matrix, Color, BoundBox.
- Topology: Shape, ShapeList and Vertex through Compound, with selectors and history.
- Objects and operations in algebra mode: the part, sketch and curve objects, location lists, and the
  generic, part and sketch operations (not yet `insert`, `add`, `make_brake_formed` or text).
- Native libraries for Windows x64 only.
- Operations no longer change their inputs or the geometry those inputs share, and can run concurrently
  on shared shapes:
  - meshing works on copies (`Shape.Mesh` is replaced by `Meshed`, which returns a meshed copy);
  - booleans run non-destructive;
  - ShapeFix, loft and tapered extrusion work on copies.
- Warnings are collected by `Warnings.Capture()` scopes, which replace the static `Warnings.Raised` event.
- `Shape.Triangulate` gives a structured, immutable `ShapeMesh` for viewers and picking:
  - face meshes, with nodes shared within each face, surface normals, outward winding and the surface type;
  - edge polylines, taken from the face meshes, with the curve type;
  - vertices.
  Each list is in the order of `Faces()`, `Edges()` and `Vertices()`, and the whole mesh is copied out of
  the kernel in bulk. `MeshTolerances.For(shape)` gives tolerances in proportion to the shape.
  `TriangulateTree` gives the assembly tree, with labels, colours and locations, meshing each instanced
  geometry once.
- Native faults on Windows come back as typed `OcctException`s on any thread (`IsFault`). OCCT failures
  say what was being done (`OcctContext.Doing`, `OcctException.Operation`). Failed booleans name OCCT's
  alerts.
- New results tell the GC about their native memory (`GC.AddMemoryPressure`). Triangulation frees its
  temporary native mesh at once.
- Reading BRep data rejects truncated, garbled and overlong input instead of hanging or overrunning a
  buffer.
- Selectors take build123d's `property` arguments by name (`FilterBy("IsClosed")`, `FilterByValue("Radius", 5)`,
  `SortBy("Length")`, `GroupBy("Area")`), and `FilterByValue(SortBy, value)` takes a measure.
- `Selector`: a selection as plain values that can be kept and applied again. `Selector.For` finds the
  simplest selectors for a picked face, edge or vertex.
