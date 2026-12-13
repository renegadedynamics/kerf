- **Results change: were wrong. `Volume`, `Area`, `Center` and the moments of a part whose edges' tolerances grew are
  right** (Kerf decisions 90401 and 90402). The pieces of a plate of 20 by 20 holes at a scale of 1e-3, split by a tilted
  plane, measured 5e-4 to 9e-4 low, as did its `Subtract` and `Intersect` with a half space.
- **Results change: were wrong. `Split` by a plane fails `kerf.invalid-result` where a piece whose edges grew past 1e-7
  isn't valid, as `Split` by a face or shell and the Booleans do; and `Split` of a shape inside out fails `kerf.invalid-input`, by a plane, face or
  shell** (Kerf decision 90404). NIST's CTC-05 split across its middle gave pieces with unorientable shells, and a
  reversed compound split by a plane gave pieces of negative volume, as successes.
