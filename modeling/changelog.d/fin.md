### Fixed: a bridge's continuity failure with no direction at an end (lane FIN)

- **`BridgeCurve` refuses a join that misses its continuity with `modeling.bridge-not-continuous` even where the curve
  has no direction at that end** (decision 97301). It threw an argument exception instead, putting the angle and the
  curvature errors, which aren't defined there, in the diagnostic's values; figures that aren't finite are now left
  out of the values and said in the words. `Fillet` no longer throws on a corner filling it can't bound (see the kernel's
  changelog).
