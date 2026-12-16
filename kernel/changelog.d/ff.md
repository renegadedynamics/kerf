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
- **Results change: were refused. A fillet or chamfer on a straight convex edge between planes, or on a whole circle's rim,
  that runs past the end of one face beside the edge, where the next face turns away, is built: the edge's round (or
  chamfer) as if the face went on, cut where the part is, with a warning, `fillet.past-face-end`** (decisions 90609,
  90613, superseding 1898 there). A fin 2 thick rounded 4 on its top edge, a pocket's rim chamfered 6, a disc 2 high
  rounded 2.5 on its rim were refused with what fits; each is now exact, checked by a second Boolean, a test that what's
  taken lies inside the corner, the volume identity and validity. The warning carries the size that fits
  (`DiagnosticValue.Limit`). Past both faces beside the edge (a cube's edge above its side), or where the next face
  doesn't turn away, it's still refused with what fits.
- **Results change: were failures. A chamfer or fillet ChFi3d fails, or makes invalid, on edges the cut of 90604 takes is
  built as that cut** (decision 90614): a bar's chamfer whose contact touches or crosses a pin's hole is (bar chamfered)
  ∪ (pin), as the operations commute.
- **Results change: were wrong. A fillet or chamfer that ChFi3d builds by deleting a hole or bore beside the edge (one
  the round doesn't wholly take) is built as the round cut through, or fails `fillet.off-round`** (decision 90615); a
  disc's rim round whose reseamed surface leaves the round over a hole (+0.633, silent) is caught the same way.
- **Results change: were wrong. A boss beside the edge no longer turns a right fillet into a `fillet.off-round` failure**
  (decision 90612): where the cut finds material standing proud of the faces, ChFi3d's result stands.
- **`fillet.past-face-end`** (a warning) is new in `FilletDiagnostics` (decision 90613).
- **Results change: were wrong. A fillet on a straight edge whose contact crosses a hole breaking out through the end of a
  face beside it is the round, the hole cutting through it** (decision 90620): a 10 cube less a hole r3 breaking out
  through an end, rounded 2.5, was 0.1868 high, silent; it's 734.8319 now. **A contact tangent to a hole no longer warns
  `fillet.through-wall`** on a right result (decision 90620). **A chamfer by two lengths, or a length and an angle,
  past one face's end is built as one length's is, with `fillet.past-face-end`** (decision 90609).
- **The face check costs less where a made face is an exact cylinder:** a straight or circular edge is settled by a bound
  before the intersector (decision 90621), a straight edge exactly, and the check reuses the edges' check's boxes
  (decision 90624).
- **Results change: were wrong. A chamfer by two lengths measured from a curved face beside a plane is measured from the
  plane** (decision 90622): on a knife edge, 5 on its cylindrical wall and 62 on its flat gave 179.5, the piece taken,
  for 9411.9, silent.
- **Results change: were wrong. A fillet over a shallow notch beside the edge (a blind hole breaking out through the end
  face, its floor within the corner's depth) fails `fillet.off-round`** (decision 90623): a 10 cube's edge rounded 2.5 over
  such a notch was 0.1868 high, silent. A notch as deep as the corner's region is still the round less the hole, exact.
- **Results change: were wrong. A chamfer by a distance and an angle whose distance runs off its reference face onto a
  face tangent to it (a round beyond a flat) fails `fillet.too-large`, with how far from the edge the face meets it as
  `DiagnosticValue.Limit`** (decision 90626): its angle was measured from the round, a 45° chamfer of 1.5 on a fin
  25.7 mm³ off, without a word. Exact along a straight edge or a whole circle (a tube's inner rim beside its rounded outer
  rim, 1.5 at 45° set back 0.542; a slanted rounded far edge leaving between points); other edges are refused where a
  tangent edge comes within the length. A face with no tangent neighbour costs nothing more.
- **Results change: were wrong or silent. A fillet or chamfer past the end of a face whose far edge isn't straight along
  the edge (tapered in plan, an arc) is built as if the face went on, with `fillet.past-face-end`, or refused past both
  faces** (decision 90623): a contact is over a notch only where the face's outline comes back round beyond it. A fin
  whose far edge is a concave arc rounded 2 and 2.5 was 0.67 and 3.22 high, silent; a hole in a tapered fin's top under a
  chamfer of 2 past its far edge was deleted (base, 2.11 of symmetric difference, silent): now the chamfer less the hole.
- **A chamfer's distance is documented as a chord** (decision 90625): the straight-line distance from the edge, which
  past a flat onto a tangent round follows the round.
- **Results change: were wrong. A chamfer by a distance and an angle over a blind pocket or hole beside its edge keeps
  it** (decision 90615): ChFi3d filled it in, valid and silent (a block's 2 @ 45° over a blind slot 3920.0 for 3860.6);
  the angle is its two lengths on two planes for the lost-feature check and the cut, which builds the chamfer less the
  pocket. Where ChFi3d fails, such a chamfer is cut in its place, as one by two lengths is.
- **`fillet.past-face-end` gives `DiagnosticValue.Limit` only where it's what fits** (decision 90623): past a far edge
  that isn't straight along the edge, the least width found is in the message, not a limit.
- **Results change: were wrong. A fillet or chamfer whose contact leaves its face only between the points checked is
  seen** (decision 90623): where the contact line leaves its face is found exactly, and onto a tangent face the cut never
  stands in (a chamfer by an angle onto a rounded notch's rim was built as if the face went on, silent); past a V notch's
  tip it's warned `fillet.past-face-end`, past both faces refused.
- **Results change: were wrong. A face away from the edges that the fillet or chamfer deleted, where its cut isn't known
  (a curved, concave or unsquare-ended edge), fails `fillet.off-round` unless no part of it lies in the result** (decision 90615),
  not taken as kept; a shallow dimple wholly inside the round or chamfer is built as before.
- **Results change: were wrong. A contact that is off its face partly over a notch and partly past the face's end is warned
  `fillet.past-face-end`, or refused where it runs past both faces' ends** (decision 90623); it was built silent.
- A fillet or chamfer refused for running past both faces' ends now says so, not that it ran into a feature (decision 90615).
- **History fixed: a face a fillet or chamfer keeps whole, but whose vertex tolerance it raises, is now reported as
  modified into its copy, not deleted** (decision 90627). This happens on parts whose edges are looser than their
  vertices. It also ends a false refusal of a right fillet on a loft pinched near its top, which was read as having
  removed a feature beside the edge.
