- **Fixed: intersections with planes, cylinders, cones and spheres far from the origin lost their accuracy** (decision
  97901): the quadric's equation is now made in a local system from its surface, not rewritten from its global
  coefficients. 1e6 from the origin a line met a sphere of radius 10 about 1e-4 off it, and 1e8 away no digits were
  left. This fixes hollows refused `offset.face-left-out` 3e6 and 1e8 from the origin (the result was right; the wall
  check's rays missed the sphere), and the section and projection results below. Near the origin (within 1024 in every
  coordinate) OCCT's computation is kept as it was.
- **Fixed: fillets and sweeps far from the origin** (decision 97903) are worked out on a copy moved near the origin, then
  moved back, when the part's furthest coordinate is more than 1024 times its size. A fillet of radius 0.5 1e8 from the
  origin failed on every edge at every tolerance; it now builds, the origin's result moved. The history and the
  diagnostics' shapes refer to the given shape; a diagnostic's message says where it was worked out and what to add to a
  point in it. The result moved back is checked again; where it isn't valid with the tolerances it had near the origin,
  they are raised to the numeric floor where it is (50 times the double precision of its largest coordinate) with the new
  warning `construction.tolerance-grown`, or it is given as not valid. Only a failure of accuracy near the origin is tried
  again where the part is; a refusal of principle (`fillet.too-large`) stands.
- **Changed: a swept face whose stored tolerance grew past the tolerance asked says so** (`geometry.conversion-inexact`,
  decision 97904), not only past ten times it: 1e8 from the origin a sweep asked for 1e-7 stored 4.8e-7 silently.
