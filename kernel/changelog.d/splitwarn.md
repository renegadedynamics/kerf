- A Boolean of solids with an open argument, such as a half-space (`Primitives.HalfSpace`), no longer warns
  `boolean.solid-builder-unused-faces` for that open solid's faces: OCCT's warning is what sends the Boolean to build its
  result from the split faces, and that result doesn't use the open solid's splits it was about. The same warning about
  a closed solid, or where the result is built the usual way, is given as before (decision 82001).
