- An ordinary split by a face or shell (`Operations.Split`, as Swarf's Up to a face makes it) no longer warns
  `boolean.solid-builder-unused-faces`. From 0.11.0 every such split, right as it was, carried it: it came from sorting
  the pieces against the splitter's half-space, not from the split (kernel decision 82001). A split still carries every
  warning its own Boolean gives.
- `Operations.Split` by a face or shell with `Keep.Top`, `Keep.Bottom` or `Keep.Both` now proves its pieces as
  `Keep.All` does: a piece that isn't valid, or pieces whose volumes don't sum to the solid's, fail with
  `kerf.invalid-result` rather than being returned (a split that gave an invalid piece succeeded before). It costs up
  to about 60% more on a split of a holed plate, mostly the validity check (decision 82002).
- A split by a face or shell sorts its pieces into top and bottom by a point of each against the splitter's normal where
  that is unambiguous, and by its half-space as before otherwise (closed splitters, shells not oriented as one, any
  doubt): the same sides, measured on every piece of the split's test sweep, at about a third of the cost with a
  B-spline splitter. With the check above, a split by a face costs from 8% more to 23% less than in 0.11.0 on the cases
  measured (decision 82003).
