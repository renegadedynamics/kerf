- **Copies in the solve: `Translated`, `Rotated` and `Offset`** (Swarf's request 36; decisions 12801 to 12806).
  `sketch.Translated(id, copy, original, step, k)` holds `copy` as `original` moved k times the vector of the line `step`;
  `Rotated(id, copy, original, center, degrees, k)` turned k times the angle about a point; `Offset(id, copy, original,
  distance, ends)` a line parallel at the distance, or a circle or arc concentric with its radius less the distance, to
  the left as the original runs (positive shrinks a counter-clockwise arc or circle). Each takes exactly the copy's
  freedoms, so a copy adds none, and is counted, named redundant and certified conflicting as any constraint is: a
  dimension on a copy can drive a shared step line's spacing, or move the original. An offset's ends are moved along the
  original's normal (`SketchOffsetEnds.Moved`, so copies of curves meeting smoothly meet with no join), or held only on
  the offset curve (`StartMeets`, `EndMeets`, `BothMeet`) to meet a neighbour's copy at a corner with a `Coincident`.
  Rotated's angle and Offset's distance are fixed values (`WithValue` changes them; they are not dimensions, so not
  driven or measured): a dimension needing them to move is reported as a conflict or a redundancy naming the image
  constraint. An offset of an arc or circle by its radius or more fails with `sketching.degenerate`, naming the offset,
  the copy and the original. Misuse is refused when the constraint is added: k = 0, a copy of another kind, an entity
  already a copy, a cycle of copies, a reference copy, an offset of an ellipse, a spline or a point.
- **New: `SketchConstraintKind.Translated`, `Rotated`, `Offset`; `SketchConstraint.Multiplier`, `Ends` and `IsImage`;
  `SketchOffsetEnds`.** **Breaking:** `SketchConstraint.IsDimension` was `Kind >= Distance`; it is now the dimensions
  alone (`Distance` to `MinorRadius`), so code reading the kinds by order, or switching over every kind, has three more to
  handle.
- **Another answer near: `SketchSolveOptions.OtherAnswerWithin`** (Swarf's request 24; decisions 12807 and 12808). Set
  to a distance in millimetres, a success whose equations can't rule out another answer within it carries the warning
  `sketching.other-answer-near` (`SketchCodes.OtherAnswerNear`), naming the constraints that only just tell the answers
  apart and the entities that would move, with `within` (the distance asked), `apart` (how far the other answer is,
  found by solving from where a second-order estimate puts it, or the estimate) and `found` (`SketchValues.Found`, new).
  Judged to second order from the equations' curvature at the solution; where the sketch's lengths are under four
  times the distance it says the question can't be judged. 0, the default, checks nothing: nothing is then said of other
  answers but `sketching.ambiguous`, at the tolerance. Its cost is a few factorisations the size of the
  diagnostics' own: little on small sketches, up to about twenty times the solve on a 200-entity profile
  (sketching/docs/diagnostics.md, "Another answer near").
