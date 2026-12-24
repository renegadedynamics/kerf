### Coons patches of arcs: the exact patch, off until agreed (lane PAT)

- **Nothing changes yet.** `Surfaces.Coons` fills four sides as before. The exact Coons patch of sides that are arcs is
  written and tested behind an internal switch that is off (decision 84301): it ends the jump in area as a wide arc
  passes 150° or 300° (issue 137), but moves the inside of ordinary patches with arcs, so turning it on is the owner's
  to decide.
