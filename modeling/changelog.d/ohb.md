### Fixed: offsets past the radius of a hollow bend folded over themselves (lane OHB)

- **Fixed: `Offset` and `Hollow` of a part by more than the radius of a hollow bend** (a dip in a spline's side, a freeform top)
  gave a valid part that folded over itself, nearer than asked and without a word (kernel decisions 87501 and 87502). The fold
  is now cut away, leaving a crease where the two sides of the bend meet. Extruded, revolved and doubly curved shapes work.
- **What can't be cut away is refused** with `offset.too-large`, naming the face, the place and the bend's radius: a dish round
  both ways alike, two folds that run into each other, most mitred joins.
- **`Hollow` inwards by exactly a rounding's radius** could throw `InvalidCastException`; it now fails with `modeling.offset-failed`,
  saying that a thickness a little more or less may work.
- **`Shell.Offset` past a bend** gives the shell with its fold cut away. **`Face.Offset` past a bend fails** (`ModelingException`):
  the crease parts the face in two, which one `Face` can't be, and it returned a folded face before. The message names the
  kernel's `Offset(distance, options)` of `Kerf.Offsets`, which returns both as a `Result`.
- **An opened `Hollow` that can't be built past a bend** says which bend, its radius, and that up to it nothing folds, where it
  said "An alternative kind may resolve this error."
- **Cost:** an offset with no fold takes as long as before (0.98 times at the median of 270, 1.22 at the 95th percentile). One whose
  fold is cut away takes 1.8 times at the median of 74 and 9 at the 95th percentile: mostly 0.3 to 1.5 s, the longest 4.7 s from 1.4 s.
