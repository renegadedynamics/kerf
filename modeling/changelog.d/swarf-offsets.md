- **An `Offset` or shell that left out a face's offset fails, where it was a quiet success** (the kernel's new
  `offset.face-left-out`; decision 7601). **Behaviour changes:** `Offset(new Box(40, 30, 20) - new Pos(0, 0, -4) *
  new Rotation(0, 90, 0) * new Cylinder(1.5, 60), -9)` gave a 22 × 12 × 2 box of 528, the hole left out, where nothing is
  left past about −7.88; it now fails with `offset.face-left-out`, naming the hole's face. The same at −7.9 and −8, and
  with `Kind.Intersection` at −8 and −9 (5460.69 and 7091.93, a repair of an invalid result, which is now checked too:
  a repair that is valid but left a face out fails with this first, where it failed with the unrepaired result's
  `result.invalid`). A plate 100 × 20 × 5 with 50 fins 1 thick shrunk by 2.6 (48 slivers, 88.3), a box with a pocket
  shrunk by 9 (the bare shrunk box, 528) and a box with a boss shrunk by 5.1 (a lens of 32.86 where about 1.7 is right)
  now fail too, `offset.faces-meet` first where two flat faces have met. `Hollow` throws the failure as a
  `ModelingException`, as for `offset.faces-meet`. A plate 60 × 40 × 5 with four holes of 3.2 near its corners, offset
  by −2 with `Kind.Intersection`, gave one corner sliver of 0.44 where 1866.1 in five solids is right, and now fails the
  same way. Results the check passes are unchanged. Where nothing could be checked (a distance no more than about 120
  times the faces' tolerance) an `Offset`, shell or thickening succeeds with the kernel's warning `offset.unverified`,
  raised in the warnings scope; `Solid.Thicken` (and so `Operations.Thicken`) now raises the kernel's warnings too.
- **`offset.faces-meet` names the pair that leaves nothing once it has met** (decision 7602): the L of an arm 2 high and
  a block 20 high, offset by −11, names the block's faces with a `bound` of 10, where it named the arm's.
