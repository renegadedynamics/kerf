- An ordinary split by a face or shell (`Operations.Split`, as Swarf's Up to a face makes it) no longer warns
  `boolean.solid-builder-unused-faces`. From 0.11.0 every such split, right as it was, carried it: it came from sorting
  the pieces against the splitter's half-space, not from the split (kernel decision 82001). A split still carries every
  warning its own Boolean gives.
