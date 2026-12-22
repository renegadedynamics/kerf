- **Results change: were refused. A chamfer by a distance and an angle whose distance runs past its reference face's end
  onto a round tangent to it is built, the angle measured from the reference face** (decision 93501, the owner's
  ruling). On a straight edge between planes whose flat reference face ends at a straight edge along it, onto a convex
  round: the contact is on the round at the distance (a chord, decision 3199), and the chamfer's face goes through it at
  the angle from the flat's plane. A fin 2 thick whose far top edge is rounded 1, its near top edge chamfered 1.5 at 45°
  from the top, meets the round at (1.4943, 9.8693) and the side 1.625 down. It failed `fillet.too-large`; a whole
  circle's rim, a slanted far edge and a concave round still do. Chamfers that built before are the same to the bit.
- **Results change: were silently wrong. A rolling-ball chamfer (`ChamferMode.RollingBall`) whose ball runs past a flat
  onto a round tangent to it rolls on** (decision 93502). Its contacts are where the ball touches the round and the other
  face, as SolidCore and Parasolid-family modellers measure. It was the chamfer by the flat's distances carried onto the
  round as chords, a different solid without a word: on a wall 4 thick whose far top edge is rounded 3, a ball of 1.5
  gave 1476.7835 for SolidCore's 1454.709780, which it now builds. A ball no smaller than the round, contacts past both
  faces onto rounds, or a foot past the round's end fail `fillet.too-large`, saying why.
- **Results change: were refused. A fillet or chamfer past both faces' ends beside a straight edge between planes is
  built, warned `fillet.past-face-end` saying it runs past BOTH** (decision 93504, the owner's ruling). Past both is now
  where the two faces are past their ends at the same place along the edge, not each somewhere: a block whose top is
  past its end over a back notch and whose front is past its end over a slot elsewhere, rounded or chamfered 2, is the
  round as if each face went on there, exact, with the past-face-end warning (it was refused "too large … 1.5"). Where
  both are past at one place, the result is the round as if both went on, cut where the part is (FF review 4's double
  taper R2.5); it's refused where that can't be proved, where it would take the whole of the part's section beside the
  corner at an end of the edge (the double taper C2.5; decision 93506), and before the algorithm where both faces are
  past along the whole edge, as before. **Results change: were silently wrong (on 0.12.0 too).** Past one face's end, a
  round or chamfer that took the whole of the section beside the corner at an end of the edge (a tapered fin's tail),
  warned only as past a face's end, is refused the same way. A chamfer the algorithm builds past a face's end where the length is above the face's width
  is now warned `fillet.past-face-end` too, as the round there.
- **Results change: were refused. A fillet or chamfer whose contact crosses a notch with a shelf or a floor under it,
  within the corner's depth, is the round of the plain faces less the notch** (decision 93505, the owner's ruling: no
  warning, as a hole's, except `fillet.through-wall` where the round cuts into the notch's floor). It failed
  `fillet.off-round`. Where material stands proud of a face beside the edge there, it still fails.
- **Rolling-ball chamfer refusals: no `DiagnosticValue.Limit` where it isn't proved; concave edges keep the plain
  refusal** (decision 93503, the review of 93501 and 93502). A ball that folds, or one past both flats, gave a limit
  below balls that build; it now gives none. On a concave edge the ball isn't rolled onto a round and a distance and
  angle onto one keeps 3200's `fillet.too-large`.
