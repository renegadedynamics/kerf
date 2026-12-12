- **`IsOnFace` and `ClassifyPoint` on a face of many holes are much quicker (thousands of times at 40,000 holes), with
  the same answers** (decision 89901). A point inside a plate of 40,000 holes took 23 ms (0.4 s asked with two
  tolerances in turn), as every step of the loose-face classifier visited every edge, vertex and hole, and its 2D
  classifier was made again whenever the tolerance changed; it now takes 3 to 10 µs, the edges, vertices and holes near
  the point found in trees of their boxes and one 2D classifier serving every tolerance. The first call on such a face,
  which makes what the face needs, falls from 3.9 s to about 0.9 s at 40,000 holes, and is unchanged on smaller faces.
  Every answer is the one a visit of every edge gives: 5,963,055 points of the classifier's sweeps, with the trees used
  on every face, gave the old answers. The Boolean component's face classifier is the same 2D classifier and finds a
  face's holes the same way.
- **`FindMeetings` answers on faces of many holes where it was unsettled** (decision 89902). Each call of the point
  classifier counted a third of the face's edges, so a call failed, `measurement.intersection-unsettled`, once its
  runs inside the face × the face's edges passed about 6 million; it now counts what the classifier looked at, and
  wobbles of 2,000 to 4,000 spans over plates of 4,900 to 40,000 holes answer with the default `WorkLimit` in 0.3 to
  1.3 s (each unsettled in 2 to 7 s before), as do lines along a row of holes or across a plate of 20,000 or 40,000.
  A face bounded by one wire of many edges still counts each of its polygon's points a call, and fails as early as
  before.
