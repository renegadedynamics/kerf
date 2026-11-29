- **A distance's allowance covers its faces' own boundaries where their edges are tolerant** (decision 11601): a face is
  the part of its surface its pcurves bound, but its boundary is measured as its edges' curves, which an edge's tolerance
  lets lie off the pcurves. `DistanceResult.Allowance` now adds the gap between the two (proved where it can be, whatever
  the edge's tolerance says, else the tolerance) for the edges near the nearest pair in pairs whose proof read the faces'
  boundaries as their edges' curves, both shapes' added, for any shapes with faces; before,
  only a solid's classifier margin was allowed for, so a face or shell with tolerant edges could be proved further than
  it is (a thread's flank against a sector whose edges' curves were 1.9e-4 off its pcurves: 5.33e-6 with an allowance of
  1e-7, where the truth is 3e-11; now an allowance of 1.9e-4). An exact edge counts its proved gap (1e-13 for a line on
  a plane, up to 5e-9 for a B-spline); a pair the thread's screw proves adds none, as its bound is the faces' own. Values
  are unchanged. Measuring costs about 1.2 to 1.3 times on a thread fit (the gaps' proofs, kept for each edge's geometry
  while it lives, so measuring the same shapes again pays nothing).
- **A solid's classifier margin is taken only from an edge or vertex near the other shape's vertices** (decision 11601,
  amending 11402): one sloppy edge away from the nearest pair no longer widens the allowance of a distance within twice
  its tolerance (two cubes 0.0015 apart, one with an edge of tolerance 1e-3 on its far side: 2e-3, now 2e-7).
- A bolt in its tapped hole at M12 has an allowance of 2.9e-7 where it was 2e-7, and with a lead-in and a chamfered tip
  8.0e-6 where it was 4.0e-6: their Boolean's section edges lie off their pcurves (1.4e-7 on the flanks; 4.0e-6 on the
  chamfer's cone, whose tolerance says 1e-7), measured and proved.
