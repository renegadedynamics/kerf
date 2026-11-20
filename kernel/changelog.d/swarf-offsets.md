- **An offset, shell or thickening whose result is wrong in a way its volume and validity didn't show fails with the new
  `offset.face-left-out` (`OffsetOperations.FaceLeftOut`), naming the faces and edges of the input concerned**
  (decision 7601). **Behaviour changes, each a success that is now a failure carrying what was made:** a box
  40 × 30 × 20 with a hole of radius 1.5 along it, 4 below the middle, offset (`ThickSolid` with no openings, as
  Kerf.Modeling offsets) by −7.9, −8 or −9, gave the box shrunk without its hole (1344 at −8, 528 at −9), where nothing
  is left from about −7.88; it now fails, "The thick solid is wrong: it keeps material 4.5 from a cylindrical face of
  radius 1.5, nearer than the 9 it was moved inwards, so that face's offset was left out.", naming the hole's face. A
  plate with 50 fins shrunk by 2.6 (48 slivers where nothing is left), a box with a pocket shrunk until the pocket covers
  it, and a box with a boss shrunk until only a sliver under the boss is left (a lens 20 times too big) fail the same
  way, `offset.faces-meet` first where two flat faces have met. A plate 60 × 40 × 5 with four holes of 3.2 near its
  corners, shrunk by 2 with mitred joins, gave one corner sliver of 0.44 where 1866.1 in five solids is right; it now
  fails, "…it lacks material 2.08 in from 10 of the input's faces, …, so material an offset keeps is missing."
  **What is checked:** each face of the input is tried at up to nine points, and each edge between two faces of an
  offset at three, along the normal from just behind the face to 2% short of the distance. Moved inwards the result may
  have no face that near, nor hold the point just behind the face, and must hold a point a little past the distance
  wherever that point is shown to be further than the distance from every face (with mitred joins only on a solid with
  no concave edge, where a mitre rightly takes more); moved outwards it may have no face that near and must hold the
  point behind the face; a wall or a thickened face or shell must have faces along that way where the input has them and
  nowhere else, and not hold the point behind the face. Every point found on the wrong side is classified again first,
  so a failure is a proof; a pass is not: a feature between the points tried, material missing near a freeform face or
  within the distance of a face, and material kept further than the distance outside an offset outwards can still pass.
  A face that rightly goes (a rounded edge past its radius, a fin thinner than twice the distance) passes. Every
  `OffsetMode` is checked by the same rules: the engine builds the skin whatever mode is asked (as OCCT does), which
  tests show for `Pipe` and `RectoVerso`. It costs, on
  success in the cases measured, 1.3% to 11.8% of the operation's time and 0.8% to 54.7% more allocation (54.7% on a
  plate with 64 holes offset outwards by 1, a box's shell 11.8% of the time).
- **A result that couldn't be checked so says, with the new warning `offset.unverified` (`OffsetOperations.Unverified`)**
  (decision 7601): a distance no more than about 120 times the largest tolerance of the faces, or no point of any face
  that could be tried. The faces' tolerances are used, not the edges', which a repair can make far larger.
- **`OffsetVolumes.CheckFaces(input, distance, join, result, openings, what)`**, new public API: the same check of a
  result made another way, for Kerf.Modeling's repair of an invalid offset. It returns the error, null where nothing was
  found, or the `offset.unverified` warning where nothing could be tried (as for an input or result with no solid).
- **`offset.faces-meet` names the pair that leaves nothing once it has met** (decision 7602). **A behaviour change:** an
  L (an arm 2 high beside a block 20 high) offset by −11 named the arm's faces, 2 apart, with no size; it now names the
  block's faces 20 apart, which hold the whole L between them, carrying 10 as its `bound`.
