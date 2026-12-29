### Changed: a chamfer on a face too narrow for it is refused by default (lane CRN2; breaking)

- **A chamfer is refused with `fillet.too-large` where a face beside its edge is too narrow for it anywhere along the edge** (decisions 89621 and 89624), as 6
  along a top 4 wide, or one that tapers from 8 to 2. These were built past the face's end, some without a word. The error names the edge and the face, says from
  where to where along the edge it runs out, and gives the most that fits as `DiagnosticValue.Limit` where that builds. **`ChamferOptions.NarrowFaces =
  NarrowFaceChamfer.Continue`** builds them as before, with the warning `fillet.past-face-end`, which says the same.
- A face is judged along the edge itself, not past its ends. An acute corner has room; a corner that is broken has it too where the side beyond the break turns
  away from the edge by 45 degrees or more, and a sharper corner, broken, has run out. At a hole the face has run out only where the chamfer's contact is off it for
  more than half of its length.
- **A slot or a hole that breaks out through the end of the part beside the edge** runs the face out too, but where a hole's side turns away from the edge by 45 degrees or more there.
- **With `Continue`, chamfers of two lengths that meet, on ends that lean and on faces shared by two of them go on past a face's end too**, which were refused.
- **Past a face that ends at a concave edge within its reach a chamfer is refused whatever the option says**, as past a pocket's floor. 0.13.1 built two such without
  a word, which 0.14.0 refuses with the most that fits: along a top that narrows towards a wall at its far edge (8 to 2, chamfered 3 or 6), and OCCT's `chamfer` A5, down
  an upright edge whose foot stands beside the slope of an earlier chamfer.
- **`fillet.through-wall` is now given where a chamfer goes through the wall of a tray or a pocket beside its edge** (decision 89623).
