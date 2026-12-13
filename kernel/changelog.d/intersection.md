- **Where an edge meets a face, certified** (decisions 89601 to 89606): `edge.FindMeetings(face, new MeetingOptions { Tolerance, StretchLength, WorkLimit, CountEdgeTolerances })`
  gives every place the edge comes within the tolerance T of the face as trimmed: each a `Crossing`, `Touch` or `Stretch`
  (`EdgeFaceMeeting`) with its start, end and point (`MeetingEnd`: the curve's parameter, the point and its distance
  from the face), its `FaceSide` and `MeetingFlags` (`NearTolerance`, `OnBoundary`, `AtEdgeEnd`, `MayBeTwoCrossings`).
  Nothing within T is missed and nothing beyond 1.1T is reported (an edge's or vertex's own larger tolerance counts as
  face by default, flagged `OnBoundary`; `CountEdgeTolerances = false` keeps strictly to T). `Tolerance` left unset is
  the caller's default (1e-7 here). Named apart from the Boolean `Intersect`. Found by subdivision on the tolerance band
  with rounding bounded, not by sampling or OCCT's curve–surface intersection. Lines, conics, Bézier and B-spline edges
  (a periodic one's range past its period included) against planes, cylinders, spheres, cones and ring tori, whatever
  their edges (an edge with only a curve on a plane by that curve), and far from the origin; other kinds fail
  `measurement.intersection-unsupported`. Failures are never partial answers: `measurement.intersection-unsettled` (the
  work limit, at most 2,000,000 steps by default, or the depth limit, each named), `measurement.intersection-undecided`
  (the face's point classifier couldn't decide); a touch that may be two crossings warns
  `measurement.intersection-may-be-two`. Where the tolerance is too fine for the coordinates' size or an edge's length
  in double precision and the depth limit is reached, the message names the cause, with values `tolerance` and
  `needed`. Every step is counted, the face's reading and its classifier calls included,
  so the work limit bounds the time on faces with many holes too, and a call of the classifier counts what it looked
  at, a few dozen edges and polygon points however many holes: a 4,000-span wobble over a plate of 40,000 holes answers in
  about a second. A call that reaches the limit fails, and raising `WorkLimit` may let it answer.
- **Freeform faces and offset curves in `FindMeetings`** (decisions 89608 and 89609): B-spline, Bézier, extrusion and
  revolution faces (seams and poles included) and offset faces over any of them, trimmed or not, and offset curves as
  edges, are now certified the same way (no longer `measurement.intersection-unsupported`). The surface is taken as exact
  rational Bézier patches with second-order bounds; an offset curve as approximations whose certified distance bound
  shrinks with each halving. A curve lying along a freeform surface (an iso curve, say) is a `Stretch` where longer than
  the stretch length, else a `Touch` with `MayBeTwoCrossings` and the warning, rather than running to the work limit. On a
  trimmed freeform face, a run near a place where the surface folds back, creases or comes to a point within about the
  tolerance fails `measurement.intersection-undecided` with its own message, as does any face where a side would be read
  from a part of the surface not shown to be one sheet (the tip of a fold, or a part lying over itself), and any freeform
  face, natural or trimmed, where the curve passes between two sheets of a surface lying over itself within about 2T (a
  ramp's turns). **A known limit:** a surface that winds round an axis within a few T of the curve (a feature about 1T to
  3.5T across) can give a wrong answer and is not refused: one crossing reported as a `Touch`, or two as one `Crossing`,
  with no flag (decision 89608; the fix is planned for 0.13.0). A `Crossing`
  away from the face's bounding edges is never `NearTolerance`. A freeform face's default work limit starts from 200,000 rather than 20,000
  (its steps counted at what they cost, about a quarter of a second), and a call at the default ends within a few
  seconds (a curve along a face of 120 × 120 or 200 × 200 patches is refused in 2 to 3 s, rather than answered after
  minutes); a limit of 2,000,000 set by the caller can take about 20 s, so a UI thread should keep the default.
  Elementary faces' answers are unchanged.
