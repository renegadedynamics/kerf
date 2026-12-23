### Faster

- **A fillet's three-edge corners prove their fillings within their edges with feet found locally** (decision 92203);
  the global projection is kept for when that fails. A pyramid's 8 edges filleted took about 4,000 global projections,
  and now 57. Some corner warnings came from a global projection that had missed the nearest point (figures up to 0.007
  mm where the filling is proved within 7.5e-5), and are no longer given.
- **Edges against rational B-spline faces** (decision 95301): pairs of samples proved apart by the convex hull of the
  face's poles are dropped. Twelve box edges against a loft through ellipses took 640 ms and now take 15 ms. Results are
  the same.
- **Booleans on many-faced parts** (decisions 94103, 94104): a volume proof finds a result's planes parallel to a face
  once for each normal, and the validity check no longer searches a planar face's edges for seams once per wire. The
  results are the same, bit for bit.
