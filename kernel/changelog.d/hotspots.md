- **Faster, with every result the same bit for bit** (lane PERF-HOTSPOTS, decisions 46001 to 46006):
  - Volumes, areas and the Boolean check's measurements of B-spline faces no longer rebuild a surface's span cache at every
    knot span the integration crosses (46001): the rowing-sensor model rebuilds 16% faster.
  - A fillet whose corners are filled (`ConstrainedFilling`) proves its boundaries with one projector instead of one per
    point (46003): OCCT's bug 828 prism, about 4.5 times faster.
  - Distances share a face's extrema and an edge's screw between the pairs of one computation (46004), and a distance to a
    B-spline edge stops proving it a helix as soon as it can't be one (46005).
  - The classifier's box sorter no longer allocates its marks for every comparison (46002).
  - Working out a face's box no longer copies the execution context twice (46006): about 12% of a Boolean check's time.
