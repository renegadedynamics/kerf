### Added: proved distances of Boolean edges from their faces (lane BPE; internal until the assurance layer)

- **An edge's distance from its faces can now be proved, not only measured** (decisions 98301, 98302): the largest
  distance between its 3D curve and each curve on a face at the same parameter, the distance its tolerance claims, is
  bounded by Taylor models with interval coefficients over the whole range (every operation rounded outward, the
  evaluators' own rounding covered), cut where needed until each piece is within the tolerance or a point is proved
  beyond it. Booleans' new edges, fitted section curves included, are proved within their tolerances on demand, for the
  assurance layer to state as `Proved`; nothing runs inside the Boolean, so its results and time are unchanged. Not yet
  public: the assurance layer adds the view. Modelled: lines, circles, ellipses, hyperbolas and non-periodic B-splines
  on planes, cylinders, cones, spheres, tori and non-periodic B-spline surfaces; other kinds (parabolas, surfaces of
  revolution and extrusion, offsets, periodic B-splines) stay measured.
