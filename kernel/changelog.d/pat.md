### Coons patches of arcs: the exact patch, off until agreed (lane PAT)

- **Nothing changes yet.** `Surfaces.Coons` fills four sides as before. The exact Coons patch of sides that are arcs is
  written and tested behind an internal switch that is off (decision 84301): it ends the jump in area as a wide arc
  passes 150° or 300° (issue 137), but moves the inside of ordinary patches with arcs, so turning it on is the owner's
  to decide. Loops all of splines, or of splines and lines, whose opposite sides have unlike knots are blended by control
  points with the switch on too, and still aren't the Coons formula (up to 1.3 mm off, 13 of 102 random loops of mixed
  sides).
