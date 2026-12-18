### Fixed (lane SW3)

- **Fixed: a smooth loft (or sweep) whose surface pinches or folds exactly on a row of the fold check's samples was made,
  valid, with no diagnostic** (decision 93801). An example is a square lofted to the same square turned 180° with
  `CheckCompatibility = false`: a double pyramid pinched at mid-height. Another is a loft side that is a flat bow-tie. Its
  ruled twin was already refused. Each is now refused with `construction.loft-folds`. It is checked last, so results
  refused for another reason keep it; ordinary lofts and sweeps cost about the same (1.02x). Not for a sweep with
  `Transition = Transformed`, whose corners pinch by design and warn (decision 3385).
- **Known limit** (decision 93802): a smooth loft through many closely spaced, uneven sections can overshoot below its
  first section and back through its own cap. It is still made silently; `Surfaces.Folds` on its side face says
  `CrossesItself`.
