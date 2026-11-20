- **An offset, shell or thickening that left out a face's offset fails with the new `offset.face-left-out`
  (`OffsetOperations.FaceLeftOut`), naming the faces and edges of the input concerned** (decision 7601). **Behaviour
  changes, each a success that is now a failure carrying what was made:** a box 40 × 30 × 20 with a hole of radius 1.5
  along it, 4 below the middle, offset (`ThickSolid` with no openings, as Kerf.Modeling offsets) by −7.9, −8 or −9,
  gave the box shrunk without its hole (1344 at −8, 528 at −9), where nothing is left from about −7.88; it now fails,
  "The thick solid is wrong: it keeps material 1.5 from a cylindrical face of radius 1.5, nearer than the 9 it was moved
  inwards, so that face's offset was left out.", naming the hole's face. A plate with 50 fins shrunk by 2.6 (48 slivers
  where nothing is left), a box with a pocket shrunk until the pocket covers it, and a box with a boss shrunk until
  only a sliver under the boss is left (a lens 20 times too big) fail the same way, `offset.faces-meet` first where
  two flat faces have met. The check carries points of each face, and of each edge between two faces, along the
  normal by just under the distance; no face of a right result crosses that way, so a face that rightly goes (a rounded
  edge past its radius, a fin thinner than twice the distance) passes. A pass proves nothing beyond those points. It
  costs 1% to 12% of a successful offset's time in the cases measured (a box's shell 10%, a small outward offset 12%).
- **`OffsetVolumes.CheckFaces(input, distance, result, openings, what)`**, new public API: the same check of a result
  made another way, for Kerf.Modeling's repair of an invalid offset.
- **`offset.faces-meet` names the pair that leaves nothing once it has met** (decision 7602). **A behaviour change:** an
  L (an arm 2 high beside a block 20 high) offset by −11 named the arm's faces, 2 apart, with no size; it now names the
  block's faces 20 apart, which hold the whole L between them, carrying 10 as its `bound`.
