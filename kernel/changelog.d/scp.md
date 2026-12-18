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
