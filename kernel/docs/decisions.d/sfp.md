## A proof that one face neither folds nor crosses itself (lane SFP of 0.13.0, branch feature/face-fold-proof; placeholders 93001+)

93001. **`Surfaces.Folds(Face)` and `Surfaces.Folds(Surface, bounds)` prove a face's surface free of folds and self-crossings over its parameter box, or say loudly that they can't** (`Construction/FaceFoldProof.cs`, `FaceFoldProof.Piece.cs`, `Surfaces.Folds.cs`). The result is `Result<SurfaceFoldProof>`: an outcome (`SurfaceFoldOutcome`), a point `At` in the face's placement, and a `Reason`. The outcome is one of:
- `Proved`;
- `Folds`: the normal is seen to vanish inside the face and to turn back across that point;
- `CrossesItself`: one point is found, to 5e-14 of the size, at two parameters shown to be two points of the face (93002);
- `NotProved`: where and why.

The facade never fails: an engine failure and a face with no surface are `NotProved`.

**Why.** NetworkSurface's reviews beat its sampled checks twice. First, a pinch lay exactly on a sample row: the bow-tie's row v = 1/2 collapses to one point, and the rows either side face opposite ways but are never compared. Second, a sheet crossing itself beside its boundary section built silently: two spirals with rulings, crossing at height 10f for f = 0.05 and 0.02. The kernel's `SurfaceFolds` (decisions 1742, 2862, 2866) misses both classes, and also a flat bow-tie, whose triangles never pass through each other. Two strikes, so a design instead: the method of the 0.12.1 loft proof (decisions 2714, 3252, 3422), proved sound in its reviews (rational faces included), made general for any single face.

**The proof.**
(1) **Bézier patches.** A copy of the B-spline is segmented to the box (`Segment`, which also makes a periodic side non-periodic, a range across its seam included). Every inner knot is raised to the degree.
(2) **Folds and leaves.** Each patch is halved, u and v in turn, until its cones hold. The control vectors of the numerators of S_u and S_v, A_d·w − A·w_d (exact Bézier products; the differences alone where all weights are equal), are each widened by the angle their rounding can turn them through. That is 0.12.1's bound, a thousand times the rounding of the poles, differences, products and the de Casteljau steps of knot insertion and cutting. The cones must be narrower than a right angle. No direction of one may be along or against a direction of the other: the angle between the axes, less both spreads, must be above zero, and the angle plus both spreads must be under π. A vector too short for its direction to be known fails.

   S_u lies in its cone and S_v in its, so the normal never vanishes. Over the patch's rectangle, which is convex, S(q) − S(p) = Δu·Ā + Δv·B̄ with Ā and B̄ nonzero and not parallel, so the patch is also one-to-one (decision 3422's argument).

   Halved six times each way, a patch still not proved is sampled at nine points:
   - a vanishing normal inside the face (S_u and S_v parallel to 1e-9 rad at the sample, or either 1e-9 of its own fastest over the samples, each measured at its own sample, since a rational patch's speed may vary by millions within it) is `Folds` only where the normal turns back across it: the normals 1e-6 of a side either way, along u, v or a diagonal, each derivative above rounding, point within 1e-3 rad of opposite ways. Across a fold or a pinch the normal is ±δ·its gradient to δ², so it does. Where it doesn't, as at a derivative stalling at a crease (a doubled pole), it is `NotProved`;
   - one on the face's boundary, or a normal that turns over, is `NotProved`. These may be a bend too sharp to tell from a fold, or a valid corner where two sides meet tangent.

   A patch halved 18 times in all and still not proved is `NotProved`.
(3) **Pairs.** Every two leaves whose pole boxes meet (by more than 1e-9 of the size) are shown to share no point. A pair whose boxes don't meet is disjoint: the patch lies in its poles' box, as the weights are positive.
   - **Neighbors.** These are leaves whose rectangles touch, directly, across a closed side, or both on one pole's row. Each pair is proved by the joined proof over the rectangle that holds both, unwrapped across a seam. First the leaves' own cones are held in one cone each way (axis the sum of the axes, spread the largest of angle-to-axis plus spread: sound by the triangle inequality on the sphere, as a whole leaf's cone holds a cut piece's). Then, cut to the rectangle, their control vectors are spanned together as in 0.12.1. Two pieces on one pole may instead be parted by their directions from it: Hh's control vectors, 0.12.1's `ApartFromTip`.

     Where neither holds, the larger piece is halved, u and v in turn, and each half is tried again. A half that still touches the other is a neighbor; one that no longer does is apart. At depth 24 the pair is `NotProved`.
   - **Apart.** For the remaining pairs, the joined proof is tried first over the rectangle holding both, which settles pieces near in parameters. Then the pieces are halved until one of these parts them: their boxes; the plane square to the line between their middles; or a slab along either's normal or square to a side of each, which parts two skew rulings of a sheet a turn apart. Each piece is halved in turn, across the way its poles bend more, since halving a ruled piece along its rulings would only multiply the pairs. At depth 8 the joined proof is tried once over the whole pair.

     A crossing is looked for every six halvings (see 93002). At depth 24 the pair is `NotProved` ("too near to tell apart").
(4) **Seams.** A side is closed if its first and last rows of poles are equal to 1e-13 of the size and their weights are in one ratio to 1e-13: a row's weights scaled together leave its curve as it is. The last row is then snapped to the first times that ratio (exactly the first where the weights are equal), so the surface is continuous across the seam. Pieces either side of a closed side touch, and the joined proof runs across it. A rectangle wider than a period is never proved.

   **The rectangle asked about.** A span wider than a period, beyond 1e-9 of it (a face box's rounding), is `NotProved` ("wider than a period"): it covers the surface more than once, and a trimmed surface would fold it back into one period. So is a range outside a non-periodic surface, beyond 1e-9 of its range: it is not cut back to the surface. Within that rounding, the span is brought back to the period or the surface. Both are checked on the surface as given, before a trimmed surface is made of it, and again on the B-spline.
(5) **Poles.** A pole is a boundary row whose poles are all one point T to 1e-13 of the size; the row is snapped to T, keeping its weights. A patch may reach both poles (a lemon in one span): it keeps each pole's own point, snapped on its own row, and is proved only once halved across. Pole rows along u are handled by exchanging u and v; poles along both directions are `NotProved`. On a pole's row, S − T = v·Hh/w, so S_u = v·(Hh_u·w − Hh·w_u)/w². The tip numerator's control vectors bound S_u's direction off the pole and its limit on it (0.12.1's `ProvedAtTip`).

   In a joined rectangle that reaches the pole's row:
   - two points off the row are joined by a segment off the row, where that bound holds;
   - a point off the row lies away from T, since S − T is the integral of S_v from the row, inside S_v's cone.

   The pole's row is one point. A row collapsed inside the box is never a pole: it is a pinch (the bow-tie).
(6) **Why it is sound.** Take two distinct points of the face (seam and pole rows identified) and the leaves A and B that hold them.
   - If A = B, A's own cones prove them apart.
   - If the boxes of A and B don't meet, the points are apart.
   - Otherwise every pair in the halving tree that covers A × B was parted by a direction (any direction is a sound test), proved one-to-one over a convex rectangle holding lifts of both, or parted at a pole by direction cones.

   Every leaf is proved free of folds.
(7) **Budgets.** The budgets are 40,000 leaf halvings and 200,000 pair halvings. Once something is `NotProved`, the search goes on for 20,000 more pair halvings only, looking for a crossing, and tries a crossing at most 4,096 times. Cancellation is checked every 256 steps. Each budget gives `NotProved` with the place.

**Measured.**
- The size of NetworkSurface's 6×6 network (271×271 poles at degree 9, 900 patches) is proved in about 20 ms warm, against the network's ~900 ms build.
- The worst `NotProved` in the tests, two sheets 1e-9 apart, takes about 0.8 s.

**What it doesn't prove** (all `NotProved`, never `Proved`):
- an interior crease (a C0 knot) sharper than the cones allow;
- two parts of the face closer than the halvings can part (coil turns 1e-8 apart);
- poles along both directions;
- a near-closed side whose rows differ by more than 1e-13 of the size (never `CrossesItself` either: see 93002);
- a row collapsed nearly to a point, but not to 1e-13 of the size (as a revolved cap's apex ring of 1e-9);
- a crease where a derivative stalls (its normal vanishes without turning back);
- a span wider than a period, or a range outside a non-periodic surface;
- a surface of a kind other than B-spline, Bézier, plane, cylinder, cone, sphere or torus;
- a face trimmed inside its box, which is proved over the whole box.

**Not done here.** The loft's own proof (Kerf.Modeling's `ControlledLoft.Folds`) is unchanged: it works on Modeling's types, with its columns, ring, caps, creases, tips and slivers, and its results and poles hashes must not move. A shared engine is a follow-up. The kernel's sampled `SurfaceFolds` stays the check of kernel lofts and sweeps (`Sweeps.cs` ~606, ~843), so the flat bow-tie and the crossing beside a face's boundary remain gaps there. Replacing it needs proofs between faces and a measured lane of its own.

93002. **`CrossesItself` is said only for a crossing confirmed to rounding, never from sampling.** Each try runs Newton's method from guesses:
- the two nearest of the two pieces' 4 × 4 samples, along a line of one's parameters each way;
- each sampled segment of one passing through a sampled triangle of the other, edges included (a crossing on the pieces' own edges is still one).

The unknowns are a point along the line of one piece's parameters and the other's (u, v). It runs on the face's own patches, not the pieces, so a crossing just across a piece's edge or a sliver of a span is still found. A crossing is said only where the two points agree to 5e-14 of the size, under the 1e-13 to which seams and poles are identified (rounding's, not a tolerance's: two sheets 1e-9 apart are `NotProved`), and the two parameter pairs are shown to be two points of the face:
- more than 1e-7 of a side apart round a closed side, and not both on a pole's row (else one point: Newton's method came to one place twice);
- not on or beside (1e-6 of the side) opposite rows of an open side;
- the surface leaving the point by more than 1e-7 of the size along the straight way between them.

That is a point the surface passes through twice. The last two keep a seam open by a little more than 1e-13, or a row collapsed nearly to a point, from being taken for a crossing of its own two sides (review 1: an octagonal tube open by 5e-12, a cap whose apex was a ring of 1e-9). A meeting that fails them is `NotProved` there ("may be one point of the face"), and that crossing search ends; the pair is still halved by the parting tests (with the crossing tried again every six levels), which can only part it soundly, and the proof's final answer is NotProved. Anything less is `NotProved`. The tests check every crossing independently:
- the spiral's point is found by a fine search of the sheet's first turn and of its second;
- the rational loop's crossing is at (10, 0.27) by its formula;
- a crease's crossing is at x = 7.5 by its lines.

93003. **One public name per concept (the owner's ruling for 0.13.0): this is the kernel's one `Surfaces.Folds`.** NetworkSurface's unmerged branch added a sampled `Surfaces.Folds(Face) → Result<SurfaceFold>` with `SurfaceFoldKind`. On rebasing, it drops those and uses this. The result type is `SurfaceFoldProof`, not `SurfaceFolds`, because that name is the internal sampled check, `Kerf.Construction.SurfaceFolds`, in the same namespace.
