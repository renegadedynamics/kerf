### Results change

- **Booleans, sweeps and faces made on a wire's plane state their edges' tolerances at least at their measured distance
  from their faces** (kernel decision 99502): a few edges' tolerances rise slightly (by up to 0.8% in OCCT's Boolean
  corpus), so `Verify` no longer finds them understated.
- **A sweep along a path that comes to rest at its end (a spline whose last two poles coincide) no longer folds its
  faces there under the Frenet frames** (kernel decision 99505), **and a draft that moves an edge off a seam leaves no stray
  curve on the closed face** (kernel decision 99506).
