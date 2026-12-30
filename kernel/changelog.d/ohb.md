### Fixed: offsets past the radius of a hollow bend folded over themselves (lane OHB)

- **Fixed: `Offset`, `ThickSolid` and `Hollow` of a solid by more than the radius of a hollow bend in a freeform face gave a
  valid solid that folded over itself**, with points nearer the input than asked and no word of it (decisions 87501 and
  87502). The fold is now cut away along its crease, for extruded, revolved and doubly curved faces, also where it runs on into
  the round join beside the face. The result is at the distance asked everywhere, with a sharp crease where the sides meet.
- **What can't be cut away is refused** with `offset.too-large`, naming the face, the place and the bend's radius (values
  `radius`, `distance`, `nearest`): a dish round both ways alike, two folds that run into each other, most mitred joins. An amount
  under the radius doesn't fold.
- **Fixed: a block with a boss, moved in by a little to half as much again more than the boss's radius with round joins, could come out too large in
  silence**, by 0.004 to 2.4 in volume, where the join along the boss's foot went past the boss's axis. It is refused with
  `offset.too-large`; a distance under the boss's radius doesn't fold. Where the piece holds next to nothing (5e-6 of the distance cubed, or less) the
  part is made with that code as a warning, which says how much. A boss with a rounded foot can still be up to 0.2 too large.
  A result the modelling layer repaired isn't asked for such pieces, and with bosses that overlap can still be up to 5.5 too large, as in 0.13.1. A piece
  can also go unsaid where the same result has a fold no deeper than the engine's fit.
- **No bend is too narrow to be seen:** each face is bounded, not sampled. Where a face's bends can't be bounded the result
  carries the warning `offset.unverified`, naming it.
- **A face or shell offset past a bend in it** has its fold cut away too, so a face can come back as two faces that meet at the
  crease. Where the fold can't be cut away it is still made, with the warning `offset.too-large`.
- **Fixed: some faces cut at a crease had no area** (`measurement` said it couldn't be confirmed), where one finer integration
  missed its precision by a few parts in a hundred (decision 87503).
- **An offset that fails outright** where a face bends tighter than the distance says so, as a note after the failure.
- **Cost:** an offset with no fold takes as long as before (0.98 times at the median of 270, 1.22 at the 95th percentile). One whose
  fold is cut away takes 1.8 times at the median of 74 and 9 at the 95th percentile: mostly 0.3 to 1.5 s, the longest 4.7 s from 1.4 s.
