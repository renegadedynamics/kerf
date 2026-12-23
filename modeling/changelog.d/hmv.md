### Faster

- **Cutting, fusing or intersecting a part whose faces are rational B-splines** (a loft or sweep through circles or
  ellipses, an imported NURBS part) spends far less time testing edges against faces (kernel decision 95301): that part of
  a 6 mm box's cut into a one-face loft through ellipses is 40 times faster. The results are the same.
- **Booleans on many-faced parts** (decisions 94102 to 94104): the 81 cuts of a perforated plate take about 7% less time,
  with the same results bit for bit.
- **`ModelShape.Verify()` proves its edges side by side** (decision 99802), with the same figures on any number of
  threads.
