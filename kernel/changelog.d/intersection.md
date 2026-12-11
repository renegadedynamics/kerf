- **Where an edge meets a face, certified** (decisions 89601 to 89606): `edge.Intersect(face, new IntersectionOptions { Tolerance, StretchLength, WorkLimit, EdgeTolerances })`
  gives every place the edge comes within the tolerance T of the face as trimmed: each a `Crossing`, `Touch` or `Stretch`
  (`EdgeFaceMeeting`) with its start, end and point (`MeetingEnd`: the curve's parameter, the point and its distance
  from the face), its `FaceSide` and `MeetingFlags` (`NearTolerance`, `OnBoundary`, `AtEdgeEnd`, `MayBeTwoCrossings`).
  Nothing within T is missed and nothing beyond 1.1T is reported (an edge's or vertex's own larger tolerance counts as
  face by default, flagged `OnBoundary`; `EdgeTolerances = false` keeps strictly to T). Found by subdivision on the
  tolerance band with rounding bounded, not by sampling or OCCT's curve–surface intersection. Lines, conics, Bézier and
  B-spline edges against planes, cylinders, spheres, cones and ring tori; other kinds fail
  `measurement.intersection-unsupported`. Failures are never partial answers: `measurement.intersection-unsettled` (the
  work limit), `measurement.intersection-undecided` (the face's point classifier couldn't decide); a touch that may be
  two crossings warns `measurement.intersection-may-be-two`.
