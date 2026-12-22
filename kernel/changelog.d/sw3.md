### Fixed (lane SW3)

- **Fixed: a smooth loft whose surface pinches or folds exactly on a row of the fold check's samples was made, valid, with
  no diagnostic** (decision 93801). An example is a square lofted to the same square turned 180° with
  `CheckCompatibility = false`: a double pyramid pinched at mid-height. Another is a loft side that is a flat bow-tie. Its
  ruled twin was already refused. Each is now refused with `construction.loft-folds`. The check is shared with sweeps
  (not where corners were transformed, which warn as before, decision 3385). It runs last, so results refused for another
  reason keep it.
- **Fixed: a loft or sweep whose side passes through one of its own planar caps was made, valid, with no diagnostic**
  (decision 93802). A smooth loft through closely spaced uneven rings, coaxial ones included, dipped below its first ring
  and came back up through the cap. A side crossing a planar face of the result inside its outline (clear of its rim by a
  thousandth of the shape's size) is now refused with `construction.loft-folds` or `construction.sweep-folds`, saying
  what to do: space the sections near that end further apart, use fewer, or join them with straight (ruled) sides.
  Ordinary lofts and sweeps cost 1.03x to 1.07x, a disc swept along a helix 1.04x to 1.07x. A side that crosses itself without passing through a cap is still not seen.
- **Fixed: a sweep through a closed section and a point (a vertex section at its start or end) returned an open shell
  as a success**, with half the cone's volume and no cap, though a solid was asked (decision 93804). It is now the solid
  cone. `MakeSolid = false` still gives the shell.
