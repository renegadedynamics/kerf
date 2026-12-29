### Added: a chamfer on a face too narrow for it says so (lane CRN2)

- **`fillet.past-face-end` is now given wherever a chamfer is built past the end of a face beside its edge** (decisions 89621 and 89622), as along a top
  that tapers from 8 to 2, chamfered 6. These were built without a word. The warning names the edge, the face, where along the edge the face runs out and
  the most that fits. The shapes built are the same.
- **A slot or a hole that breaks out through the end of the part beside the edge is warned of too**, where the chamfer runs over it.
- **`fillet.through-wall` is now given where a chamfer goes through the wall of a tray or a pocket beside its edge** (decision 89623).
