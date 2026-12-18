## Swarf speed, round 3: Booleans on many-faced parts (lane PRF3, branch perf/booleans-r3; placeholders 94101+)

The owner's ruling for this round: identical results only, and no reuse of untouched faces' volume integrals. Each change
below removes work whose answer was already in hand; volumes, sub-shape order, diagnostics and lineage are the same, bit
for bit (base 44f5b91d9 against the branch: every cut of the 81-cut plate, `kerf-tools`' harness `cutdump`).

94101. **The volume proof's classifier trees are not shared between parallel workers: the workers don't run in Swarf or by
default** (`BooleanVolumes.InParallel`; no code change). The round 2 profile read one SolidExplorer tree of the plate per
parallel worker. Measured again at 44f5b91d9, the proof's parallel classification never ran on the 81-cut plate: it runs
only inside a `ParallelVolumes` scope, which is off unless a caller opens one (decision 2092), and neither Kerf.Modeling's
defaults nor Swarf open one. The two trees each cut builds (the argument's and the result's, 4.3% of the 81 cuts) are of
different shapes, on one thread. Sharing them across operations would keep classifiers past their check, which the owner
ruled out for the bottle lane (decision 3029). So option (1) has nothing to save where Swarf runs, and was not made.

94102. **One step's lineage explores each shape's tracked sub-shapes once** (`ModelHistory.TrackedMemo`,
`ModelHistory.TrackedSubshapes(shapes, memo)`, `ModelHistory.Unaccounted`, `Lineage.Of`'s `tracked`). A cut's lineage
asked for the target's vertices, edges, faces and solids five times (the record's inputs, `Unaccounted`'s inputs, the
credits read from the target, the consumed set, the walk of the record's inputs) and for the result's twice, each a fresh
exploration giving the same sub-shapes in the same order. `ModelShape.LineageOf` now makes a memo, keyed by the shape
(TShape, placement and orientation: `Shape.Equals`), and hands it to each of those questions. Several shapes are read
from it one after another with the same set as before, so the order is the same: a shape's vertices, edges, faces and
solids, the kinds in `TrackedTypes`' order, which is what the kinds one at a time gave (decision 92202). The memo lives for
the one call, on its thread, and its arrays are only read. Tests: `TrackedSubshapesTests` (the memo against the general way
for single shapes, pairs, the same shape twice, reversed, a null among them; `Unaccounted` with and without).

94103. **A result's planes parallel to a normal are found once per normal in a check** (`BooleanVolumes.ResultBoundary.ParallelTo`).
`Near` asked `Parallel` afresh for each input face: the cells of the normal, the candidates sorted, each tested with
`IsParallel`. What it finds depends only on the normal and the result's planes, which are fixed when the boundary is
made, so the list is now kept by the normal's bits (x, y and z as `DoubleToInt64Bits`) and given again to every face with
that normal. A normal a bit apart is another key, found afresh. On the perforated plate the 330 faces have a handful of
normals and each found a long list of parallel planes. `Here` only reads the list. The scan of every plane the tests use
(`s_scanAllPlanes`) is unchanged. Tests: `ResultBoundaryCellsTests.Faces_with_the_same_normal_are_given_the_planes_found_for_it`, and the
existing cells-against-scan tests, which now read the kept lists.

94104. **The wire check's seam search returns at once on a planar face with no triangulation** (`WireCheck.IsClosed2dForPeriodicFace`,
`Tool.IsPlane` now internal). For each wire of a face, the closure check in 2D explored every edge of the face to collect
its seams, asking `Tool.IsClosed(edge, face)` of each. That asks the face's surface first, false for a plane (OCCT's own
`IsPlane` test, plain, trimmed or offset), then the face's triangulation, false where there is none. So on such a face no
edge is a seam, the search's list stays empty and it says true; it now says true without the search. Its only other work
was building the sets, with no effect outside it. A face with a triangulation, or on any other surface, takes the search
as before. On the perforated plate the top and bottom faces are touched by every cut, so their 82 wires each explored their
328 edges: quadratic in the holes per cut. This removes no check: the closure distance in 2D is still measured, and the
seam test it skipped could only have found nothing.
