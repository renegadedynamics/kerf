### Added: a chamfer on a face too narrow for it says so (lane CRN2)

- **`fillet.past-face-end` is now given wherever a chamfer is built past the end of a face beside its edge** (decisions 89621 and 89622), as along a top
  that tapers from 8 to 2, chamfered 6. These were built without a word. The warning names the edge, the face, where along the edge the face runs out and
  the most that fits. The shapes built are the same. Edges the chamfer runs on to are
  judged too, also for two unequal lengths or an angle. An acute corner has room; a corner that is broken has it too where the side beyond the break turns away from the
  edge by 45 degrees or more, and a sharper corner, broken, has run out.
- **A slot or a hole that breaks out through the end of the part beside the edge is warned of too**, where the chamfer runs over it.
- **Not judged**, and so without that warning: modes other than `ByDistances`, `CheckResult` off, edges other than lines, circles and arcs, faces other than planes, cylinders
  and cones, some chamfers by an angle, and what lies past a seam that a face carries on smoothly over (decision 89621).
- **`fillet.through-wall` is now given where a chamfer goes through the wall of a tray or a pocket beside its edge** (decision 89623).
