### Fixed (lane SW3)

- **Fixed: a smooth loft whose surface pinches or folds exactly on a row of the fold check's samples was made, valid, with
  no diagnostic** (decision 93801). An example is a square lofted to the same square turned 180° with
  `CheckCompatibility = false`: a double pyramid pinched at mid-height. Another is a loft side that is a flat bow-tie. Its
  ruled twin was already refused. Each is now refused with `construction.loft-folds`. The check is shared with sweeps
  (not where corners were transformed, which warn as before, decision 3385). It runs last, so results refused for another
  reason keep it.
- **Fixed: a smooth loft that overshoots past its own cap and back through it was made silently** (decision 93802): 12 or
  14 closely spaced uneven rings dipped to z = -1.5 or -3.1 below the first and crossed back through the cap. A side
  sampled past a planar face it meets is now proved exactly within a small work budget, and refused
  (`construction.loft-folds`, `construction.sweep-folds`) where the proof confirms it crosses itself. A sweep ending
  edge-on to its last section that folded through itself (6.981 held where 23.862 was right) is refused the same way.
  Ordinary lofts and sweeps cost 1.02x.
- **Fixed: a sweep through a closed section and a point (a vertex section at its start or end) returned an open shell
  as a success**, with half the cone's volume and no cap, though a solid was asked (decision 93804). It is now the solid
  cone. `MakeSolid = false` still gives the shell.
