### Small follow-ups (unit FOLLOWUPS)

- **`Wire.FromEdges`' failure reads better** (`construction.wire-not-connected`): a closed edge that meets the wire
  nowhere has its one end said once ("both its ends, at (25, 0, 0), are 18 from …"), where it gave the same point and
  distance twice, and three or more open ends are listed "A, B and C", not "A and B and C".
- **`FilletRadiusBound` beside a trimmed wall is 3 to 11 times faster** (decision
  49001), with the same limits and verdicts bit for bit: a torus cut 2° off square, 4.2 s to 0.41 s; an S-shaped wall of
  revolution cut at 5°, 4.1 s to 0.41 s.
