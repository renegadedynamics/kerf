### Fixed: offsets past the radius of a hollow bend folded over themselves (lane OHB)

- **Fixed: `Offset`, `ThickSolid` and `Hollow` of a solid by more than the radius of a hollow bend in a freeform face gave a
  valid solid that folded over itself**, with points nearer the input than asked and no word of it (decisions 87501 and
  87502). The fold is now cut away along its crease, for extruded, revolved and doubly curved faces, also where it runs on into
  the round join beside the face. The result is at the distance asked everywhere, with a sharp crease where the sides meet.
- **What can't be cut away is refused** with `offset.too-large`, naming the face, the place and the bend's radius (values
  `radius`, `distance`, `nearest`): a dish round both ways alike, two folds that run into each other, most mitred joins. An amount
  under the radius doesn't fold.
- **A face or shell offset past a bend in it is still made, and now warns** with the same code.
- **An offset that fails outright** where a face bends tighter than the distance says so, as a note after the failure.
- **Cost:** an offset with no fold takes 0.99 to 1.22 times as long on splined blocks. One whose fold is cut away takes 1.6 to 9 times: 0.6 to
  3.1 s, where the folded result took 0.1 to 1.8 s.
