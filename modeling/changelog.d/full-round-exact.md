- **Breaking: `Operations.FullRound` rounds with the circle that touches the edge and both its neighbours, exactly, or
  fails** (kernel decision 11701). It found the circle from a Voronoi diagram of points sampled on the edges, as
  build123d does, so the circle was only near the touching one and nothing said so: 9e-6 of the radius on the buffer
  stand's trapezoid (2.5 × 4, sides at 84 degrees), 5.7e-4 on a trapezoid ten times as high as it is wide at 88 degrees,
  and 109% on one fifty times as high at 89.5 degrees, an arc that touched nothing in a face that was valid. Now the
  circle comes in closed form for lines and circular arcs (for three lines, the incentre or an excentre of the triangle
  they make), and by Newton's method from the Voronoi estimate for other curves, and is checked against the edges before
  it is used. Where no circle touches all three within their extents from inside the face (a neighbour too short,
  neighbours opening away from a short edge, a reflex corner, another edge in the arc's way), the round fails with
  `modeling.no-solution` saying why, carrying the edge to blame. **What a caller sees:** every full round's geometry
  changes by the old error: on the buffer stand the volume falls by 3.2e-6 of it; a 34 × 10 rectangle's end rounded has
  the area 290 + 12.5π, where it was 5.7e-4 more, and hollowed 290 − 12.5π, where it was 0.63 more; the buffer stand has
  26 faces and 64 edges, where it had 28 and 72. `voronoiPointCount` only seeds Newton's method for curves that aren't
  lines or arcs; the circle doesn't depend on it. The public API is unchanged.
  A neighbour touched within the modelling tolerance of its far end is replaced by the arc whole; a curve's end the
  circle passes through at an angle isn't touched; a hole the round would cut away is refused; the face made is checked
  (valid, within the original, outside the circle when hollowed) and no kernel exception escapes the result; the
  parent's other faces are kept.
  A hollow that clears the face's far side by more than the tolerance is made at any size; a curved neighbour's touch is
  found as the foot of the normal on its curve and measured off the edge as a line's is; a round
  on a hole's wire refuses a hole it would cut away; an edge at a corner another face shares is rounded, and one two
  faces share is refused.
  Where the circle touches a neighbour is decided by the one modelling tolerance as a distance, for lines and curves
  alike: further than that from the far end, the neighbour is cut back, or, where the piece left spans less of its
  curve's parameter than the kernel resolves, the round is refused saying the piece is too short; the face made is
  checked for the arc touching every neighbour it meets, dropped ones included.
