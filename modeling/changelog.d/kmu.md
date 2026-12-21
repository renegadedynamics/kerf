### Results change

- **Booleans, sweeps and faces made on a wire's plane state their edges' tolerances at least at their measured distance
  from their faces** (kernel decision 99502): a few edges' tolerances rise slightly (by up to 0.8% in OCCT's Boolean
  corpus), so `Verify` no longer finds them understated.
