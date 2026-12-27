### Fixed: offsets past the radius of a hollow bend folded over themselves (lane OHB)

- **Fixed: `Offset` and `Hollow` of a part by more than the radius of a hollow bend** (a dip in a spline's side, a freeform top)
  gave a valid part that folded over itself, nearer than asked and without a word (kernel decisions 87501 and 87502). The fold
  is now cut away, leaving a crease where the two sides of the bend meet. Extruded, revolved and doubly curved shapes work.
- **What can't be cut away is refused** with `offset.too-large`, naming the face, the place and the bend's radius: a dish round
  both ways alike, two folds that run into each other, most mitred joins.
- **`Face.Offset` and `Shell.Offset` past a bend warn** with the same code; the folded face is made as before.
- **Cost:** an offset with no fold takes 0.99 to 1.22 times as long on splined blocks. One whose fold is cut away takes 1.6 to 9 times: 0.6 to
  3.1 s, where the folded result took 0.1 to 1.8 s.
