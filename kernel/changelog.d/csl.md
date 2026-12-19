### Fixed: classifying a point could take seconds where no line could be proved (lane CSL)

- **`ClassifyPoint` says UNKNOWN at once where one face leaves every line from the point unproved** (decision 97201). A
  B-spline face whose pcurves run far past its surface's range (in `trj7_b1-ec-214.stp` of OCCT's corpus, 2,400 widths past
  a 3.7e-7-wide last knot span, where the surface lands a million millimetres off) can't be proved against, and every
  line from a point inside its box may reach it. The classifier tried all of its 415 lines first, 0.5 to 2.4 s a point
  (15 s in a debug run), before saying UNKNOWN; now it says UNKNOWN after the first, in under 0.15 s once its classifier is made (0.4 to 0.7 s for the first point), with why. The answer
  is the same: over 14,400 points of 240 corpus solids, no point's answer changed, and the slowest point fell from 1.2 s
  to 0.2 s.
- **Classification honours the token in force** (`Cancellation.Use`) in every loop that does real work: the faces of a
  line's walk, the explorer's next line, the proof's faces and patches, the fallback's lines and the winding number's
  distances. A viewer that classifies on every pick can bound it by a token cancelled after its limit, and gets
  `OperationCanceledException`.
