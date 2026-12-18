## Speed: edge/face intersection on rational B-spline faces (lane BFI, branch perf/edge-face-knots; placeholders 95301+)

The review of lane LOC (one-face lofts) found Booleans on a joined loft face 14 to 22 times slower than on the same
surface split at its knot. The knot was not the cause: the joined face has three knots each way, so
IntTools_BeanFaceIntersector localises the edge on it (OCCT runs the localisation only on a B-spline with more than two
knots in both directions and a degree above 2), while each split half has two U knots and goes straight to the exact
intersection. The localisation on that face kept thousands of pairs of samples, each costing an extremum.

95301. **The localisation tells a piece of an edge apart from a piece of a rational B-spline face by the convex hull of the
piece's poles** (`SampleSeparation.HullApart`; Kerf's own, a deviation from OCCT's localisation, which keeps every pair
whose boxes meet). **What was slow:** the surface boxes of the localisation are all enlarged by one deflection estimated
from a coarse grid of the whole face (degree-many samples per knot span), several units on a loft through ellipses, so
down to the finest samples every piece of the face within that distance of the edge overlapped the edge's box. Decision
2282 tells such pairs apart along their own directions with a proved bound on the bulge, but only for polynomial
surfaces; a loft or sweep through circles and ellipses is rational, so every pair was kept: 14,428 extrema for the
twelve edges of a 6 mm box against the "ellipse square ends" loft (in four runs), and 12 of the 48 runs went past the
2,000-pair limit of decision 2183 and fell back to the exact intersection after paying for the pairs. **Now:** a rational
B-spline surface that isn't periodic is bounded cell by cell (a cell is one knot span each way, as Bezier patches from
`BSplineSurfaceToBezierSurface`, placed by the face's location, made when first asked for). A piece of a cell is the
rational Bezier patch whose poles are the cell's cut down to the piece by de Casteljau's algorithm on the weighted poles,
and with positive weights it lies in the convex hull of those poles; along each direction decision 2282 tries, the piece
of the surface lies between its poles' least and greatest projection, and the curve's piece is bounded as there. A pair
proved further apart than twice the criteria is dropped, as decision 2282 drops it. The same bound answers decision
2283's `RestIsApart` (whether what's left of a sample of the curve beside a touch already found is apart from a sample of
the surface), which on a rational face now passes over pairs it used to run an extremum for. The cells are found by
their knots' values among the converter's patches: the converter cuts the spline to its parameter bounds first, so on
knots that aren't clamped its first patch starts at the bounds' first knot, and a cell outside the bounds has no patch
and is not bounded (review 1: taken by index, the wrong patch was used, and crossings were missed or the index was out
of range). Nothing is bounded, and the
localisation goes on as before, for a cell with a weight that isn't positive, a range beyond the knots, more than 16 cells,
a periodic or rational curve, or when the separation is carried out to the ends for the exact intersection (decision
2282's `AllApart`, unit 15AS: weights there needn't stay positive). Polynomial surfaces take the path they took.
**Equivalent:** a dropped pair is at least twice the criteria apart, so its extremum could find no point within the
criteria; the edges whose runs had gone past the pair limit are now localised instead of falling back, and give the same
common parts. On the LOC repros (seven lofts, cut, fuse and common with a box at three places, 63 Booleans) the faces,
edges and vertices are the same and the volumes agree to 3e-16 relative; the Boolean, BOPAlgo, IntTools, BOPTools, BOPDS
and BRepAlgoAPI suites give the same outcome test by test, and the Draw-lite Boolean corpus the same status case by
case. **Measured** (Release, twelve box edges against the face, median of four): "ellipse square ends" 640 ms to 15 ms,
"seven ellipses square" 1,006 ms to 39 ms; the split halves take 32 ms and 88 ms. Tests: `SampleSeparationTests`
(random pieces of two rational surfaces with weights from 0.1 to 10 and lines, circles, ellipses and a spline through,
over and beside them, placed and not: none called apart comes within the clearance, most far ones are; a rational
surface is told apart from a far edge, and not beyond its knots or carried to its ends).
