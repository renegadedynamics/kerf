- Results change: silent wrong results now fail. `Operations.Split` by a plane, and the shape's `Split` and `SplitBoth`,
  checked nothing: a plane through a torus's axis within a few tolerances of its seam gave `Keep.Top` nothing and
  `Keep.Bottom` a sliver of 3e-17 of the torus, or a half torus whole on one side and nothing on the other, each a
  success. Every split, by a plane, face or shell, now proves its pieces are the solids divided whichever side is kept:
  their volumes sum to each solid's, they close, none is inside out, none lies across a plane splitter that covers it,
  and no other splitting face passes through one uncut. One that
  isn't fails with `kerf.invalid-result`. A split by a face or shell gives the layer's own failures first, as before.
  Breaking: such a split fails even where the side kept happened to be right (kernel decisions 90301, 90302, 90304,
  90305 and 90306).
