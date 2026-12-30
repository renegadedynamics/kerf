### Changed: a chamfer on a face too narrow for it is refused by default (lane CRN2; breaking)

- **A chamfer is refused with `fillet.too-large` where a face beside its edge is too narrow for it anywhere along the edge** (decisions 89621 and 89624), as 6
  along a top 4 wide, or one that tapers from 8 to 2. These were built past the face's end, some without a word. The error names the edge and the face, says from
  where to where along the edge it runs out, and gives the most that fits as `DiagnosticValue.Limit` where a length just under it builds. **`ChamferOptions.NarrowFaces =
  NarrowFaceChamfer.Continue`** builds them as before, with the warning `fillet.past-face-end`, which says the same.
  **An example:** a plate 48 by 30 by 12, its corners square, with a slot 36 long, 6 wide and 7 deep, 4 behind its front edge, that edge chamfered 6.5. 0.13.1 built it, taking 901.5,
  with `fillet.past-face-end`; now it's refused by default with most 4, and `Continue` builds the same 901.5 with that warning, and with `fillet.through-wall`.
- **Inside edges are refused too**, as the foot of a boss of radius 8 on a bar 17 wide, chamfered 2 where the land beside it is 0.5. 0.13.1 built many of these right and without a word;
  `Continue` builds them with the warning, also over a wall that stands beside the land.
- A face is judged along the edge itself, not past its ends. An acute corner has room; a corner that is broken has it too where the side beyond the break turns
  away from the edge by 45 degrees or more, and a sharper corner, broken, has run out. At a hole the face has run out only where the chamfer's contact is off it for
  more than half of its length, also at a hole by the edge's end, if its rim is closed inside the face. Edges that go on smoothly, as round a rounded corner, are one run for
  that, but a straight edge is judged by the half of its own contact, so a tray's thin wall counts whether the tray's outer corners are rounded or not.
- **Holes by a plate's rounded corner no longer make its chamfer fail** where they take less than half of the whole run's contact: 0.13.1 failed them (`fillet.failed`).
- A chamfer past the radius of an arc beside it names `ChamferOptions.TightCorners` in its message.
- Edges the chamfer runs on to are judged with those asked, also for two unequal lengths or an angle. **Not judged**, and built or refused as before: modes other than
  `ByDistances`, `CheckResult` off, edges other than lines, circles and arcs, faces other than planes, cylinders and cones, some chamfers by an angle, and what lies past a
  seam that a face carries on smoothly over (decision 89621).
- **A slot or a hole that breaks out through the side of the part at the edge's end** counts by the half as well: the chamfer is built where it's off the face there for no more than
  half of the edge, some that 0.13.1 failed among them, and over more than half it's refused.
- **With `Continue`, chamfers of two lengths that meet, on ends that lean and on faces shared by two of them go on past a face's end too**, which were refused.
- **Past a face that ends at a concave edge within its reach an outside edge's chamfer is refused whatever the option says**, with the most that fits. 0.13.1 built these, cut off at
  the plane of what stands there, and 0.14.0 doesn't: along a top that narrows towards a wall at its far edge (8 to 2, chamfered 3 or 6); OCCT's `chamfer` A5, down an
  upright edge whose foot stands beside the slope of an earlier chamfer; down a pocket's wall past a floor that slopes (5 deep to 8, chamfered 7), all three without a word;
  and, with `fillet.past-face-end`, past a floor that steps, or against a block at the edge's end. Chamfer first and add the wall, the
  block or the pocket after, or chamfer by the most that fits.
- **`fillet.through-wall` is now given where a chamfer goes through the wall of a tray or a pocket beside its edge** (decision 89623).
