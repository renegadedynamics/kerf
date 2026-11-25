- **`ToBSpline` no longer returns an approximation further off than asked: it checks the approximation densely, makes it
  piece by piece where the whole misses, and otherwise fails with the new `geometry.conversion-inexact`** (decision
  3212; the owner's "wrong must be loud"). OCCT's approximation returned a result whether or not it reached its
  tolerance, and `ToBSpline` kept it: the offset of a closed cubic of 31 spans, asked for 1e-7, came back 0.2 mm off with
  no diagnostic. An approximation is now kept only where OCCT says it is within the tolerance and a check at the ends of
  the curve's and the approximation's spans and eight points between each two agrees, at the same parameter. Otherwise
  the curve is approximated between its own breaks of continuity, halved up to four times where a piece still misses,
  and the pieces joined, keeping the parameter, each join as smooth as the options ask where the curve allows. The
  failure carries `largest` (the nearest found) and `tolerance`. A curve approximated well whole is as before.
  **Behaviour changes, each a silent miss that is now right or a failure:** a long offset curve is now within its
  tolerance (the spike's bumped circles); one that can't be approximated within it fails. **What a caller does:** read
  `geometry.conversion-inexact` where a conversion used to succeed.
- **Ported conversions of a conic keep its approximation only within its tolerance**, converting the conic exactly
  otherwise (`ShapeConstruct`'s, `ShapeCustom`'s B-spline restriction and `ShapeUpgrade`'s conversions to Béziers;
  decision 3212, occt-issues.md). No case is known where the approximation missed.
