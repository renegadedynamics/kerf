- **Results change: were wrong. A fillet or chamfer on a straight convex edge between planes, wider than a wall beside it,
  is the edge's round (or chamfer) cut through the wall, with a warning, `fillet.through-wall`** (decisions 90601,
  90604, 90605). A box 104 x 64 x 42 shelled 2 thick, rounded 7 on an outer top edge, was a quarter cylinder running
  through the cavity: valid, 0.507 low, without a word (9 gave 83.8 low; a wall of 1 at 7, 244.4 low; chamfers 12.5 to
  1275 low). It is now 38458.896, the exact body broken through. The most that keeps a wall of t closed is (2 + √2) t.
- **Results change: were wrong. A fillet on a straight convex edge between planes whose round runs over a hole in a face
  beside the edge is the round, the hole cutting through it** (decision 90603). ChFi3d rested its ball on the hole's rim,
  a B-spline patch that kept the rim and a lip under it: a block's R4 over a hole of radius 3 was 2.237 high (1.6 % of
  the round), others 0.095 to 0.761 high. Every face of such a fillet is now its cylinder; one that isn't, where the round
  can't be cut and checked in its place, fails `fillet.off-round`.
- **Results change: were wrong. A fillet or chamfer whose face passes through another part of the result fails
  `fillet.self-intersecting`**, naming the face and an edge it crosses, where the edges' check (decision 2123) found no
  two edges crossing (decision 90601). It is asked where an edge the operation left alone, off the faces it changed (a
  cavity's edge, a hole's rim), is within reach of a face it made; otherwise it costs two walks over the result.
- **`fillet.off-round`** (an error) and **`fillet.through-wall`** (a warning) are new in `FilletDiagnostics` (decision 90606).
