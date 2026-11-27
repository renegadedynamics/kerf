- **New: rounded corners for tapers, `TaperCorners.Rounded`** (`ExtrudeOptions.TaperCorners`, with
  `ExtrudeOptions.RoundedCorners` to name the vertices to round; `corners:` and `roundedAt:` on `Solid.ExtrudeTaper`;
  kernel decision 3226). The section is then the outline's true offset: each corner the taper opens out (a convex corner
  widening, a concave one narrowing) is rounded about the face's vertex at the distance moved, its round a cone from the
  vertex at the taper's angle, tangent to both its sides whatever their curves; a corner the taper closes stays sharp.
  No side is carried on past its end at a rounded corner, so such a corner never fails `modeling.taper-corner-unmet`:
  Liberation Sans's y and 4 at 0.5° to 2°, the p at 0.5°, the B drawn in, the & widened and a spike's tip widened, all
  refused with sharp corners, are built rounded, their sides within 1e-7 mm of the true offset and their volumes within
  1e-8 of Green's theorem on it. The p at 1° and 2° is refused `modeling.taper-changes-shape` where a tight curve of it
  folds (0.618 along at 1°). Each round is made from its vertex, in the record. A rounded taper is never drafted or
  lofted: where its sides can't be ruled, it fails with `modeling.taper-not-offset`. A corner is kept sharp only where
  its sharp corner lies within 1e-7 mm of its round at the far end; past that it is rounded, and where the round would be
  too small to be an edge (a spike's tip widened by a few millionths of a degree) the taper fails `taper-not-offset`,
  saying so. A rounded taper is followed in closed form where its wires are of lines and arcs, and shelled exactly, as any
  taper is, with a cap left open; offset whole, or shelled outwards with the arc join, it is the kernel's offset's, which
  can't move a cone at its apex.
  Sharp corners stay the default, and a taper that doesn't ask for rounded corners is built exactly as before.
- **`modeling.taper-corner-unmet`'s words suggest rounded corners** ("with rounded corners
  (ExtrudeOptions.TaperCorners = TaperCorners.Rounded), the true offset, the corner is rounded about its vertex as it
  opens and may be tapered"), where they said "drawn with the corner rounded".
- **Breaking: `Solid.ExtrudeTaper` takes two more optional parameters, `corners` and `roundedAt`.** Source that calls it
  builds as before; a caller compiled against the old signature is rebuilt.
- **An offset of a whole solid with a cone's apex among its points is checked, and its failure says why** (kernel decision
  3228, amended): the kernel's 3D offset can't move a cone at its apex with either join (a `MakeCone(5, 0, 5)`, or a
  rounded taper's rounds), and where it fails `Offset` and `Hollow` now say so rather than that another join may work;
  where it builds, its faces are checked at the thickness as a shell's are (decision 3225), and refused
  `modeling.offset-failed` where they aren't. **Behaviour change:** such an offset that was returned unchecked may now be
  refused; no other solid's offset changes.
