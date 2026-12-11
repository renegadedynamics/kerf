- An ordinary split by a face or shell (`Operations.Split`, as Swarf's Up to a face makes it) no longer warns
  `boolean.solid-builder-unused-faces`. From 0.11.0 every such split, right as it was, carried it: it came from sorting
  the pieces against the splitter's half-space, not from the split (kernel decision 82001). A split still carries every
  warning its own Boolean gives.
- `Operations.Split` by a face or shell with `Keep.Top`, `Keep.Bottom` or `Keep.Both` now proves its pieces as
  `Keep.All` does: a piece that isn't valid, or pieces whose volumes don't sum to the solid's, fail with
  `kerf.invalid-result` rather than being returned (a split that gave an invalid piece succeeded before). It costs up
  to about 60% more on a split of a holed plate, mostly the validity check (decision 82002).
- Results change: were wrong. A split by a face or shell (`Operations.Split`, the shape's `Split` and `SplitBoth`) now
  tells which side of the splitter each solid piece lies on from the piece's own faces on the splitter: on top where they
  face against the splitter's normal. The half-space it used before put its reference point a unit off the splitter at any
  scale, so a splitter folding back over the object (an S or spiral shell, a smooth S face at scale 1, any of them at a
  small scale) could put a piece on the wrong side with no warning. A piece against the splitter from both sides (a
  sheet twisted through the solid, a shell whose faces' normals disagree) is on neither: `Keep.Top`, `Keep.Bottom` and
  `Keep.Both` fail with the new `modeling.split-no-side`, and `Keep.All` returns it last with that warning; a piece
  whose side couldn't be read (no point found inside its face on the splitter) is treated alike under its own code,
  `modeling.split-side-unknown`, never given a guessed side. A closed
  splitter now has sides: a sphere's face keeps its inside beneath its outward normal, where `Keep.Top`, `Keep.Bottom`
  and `Keep.Both` failed `modeling.not-split`. Sorting costs about 0.1 ms a piece where the half-space cost 2 to 20 ms;
  with the check above, a split by a face costs less than in 0.11.0 on every case measured (decision 82004).
