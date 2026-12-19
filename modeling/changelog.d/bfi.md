### Faster: Booleans on lofts and sweeps through circles and ellipses (lane BFI)

- **Cutting, fusing or intersecting a part whose faces are rational B-splines (a loft or sweep through circles or
  ellipses, an imported NURBS part) is faster** (kernel decision 95301): a cut of a 6 mm box into a one-face loft through
  ellipses spent most of its time testing the box's edges against the face; that part is now 40 times faster. Results are
  the same.
