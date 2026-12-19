### Fixed: `IsInside` could take seconds on a part with a face past its surface's range (lane CSL)

- **`IsInside` (and anything that classifies a point) fails at once with `measurement.classification-unknown`** where one
  face of the part leaves every line from the point unproved (a face whose pcurves run far past its surface's range, as in
  OCCT's `trj7_b1-ec-214.stp`), instead of after trying every line: under 0.1 s in place of 0.6 to 3.7 s a point once the part's classifier is kept
  (kernel decision 97201). The answer is the same. A caller can also bound a classification's time with
  `Cancellation.Use` and a token cancelled after its limit, which now stops it within a line.
