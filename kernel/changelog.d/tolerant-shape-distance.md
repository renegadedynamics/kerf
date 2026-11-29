- **A distance's allowance covers its faces' own boundaries where their edges are tolerant** (decision 11601): a face is
  the part of its surface its pcurves bound, but its boundary is measured as its edges' curves, which an edge's tolerance
  lets lie off the pcurves. `DistanceResult.Allowance` is now at least the gap between the two (proved where it can be,
  else the edge's tolerance) for the edges near the nearest pair, both shapes' added, for any shapes with faces; before,
  only a solid's classifier margin was allowed for, so a face or shell with tolerant edges could be proved further than
  it is (a thread's flank against a sector whose edges' curves were 1.9e-4 off its pcurves: 5.33e-6 with an allowance of
  1e-7, where the truth is 3e-11; now an allowance of 1.9e-4). Edges whose tolerance is the model's count nothing, so
  exact shapes keep their allowances. Values are unchanged.
- **A solid's classifier margin is taken only from an edge or vertex near the other shape's vertices** (decision 11601,
  amending 11402): one sloppy edge away from the nearest pair no longer widens the allowance of a distance within twice
  its tolerance (two cubes 0.0015 apart, one with an edge of tolerance 1e-3 on its far side: 2e-3, now 2e-7).
- A bolt in its tapped hole at M12 has an allowance of 2.7e-7 where it was 2e-7: its Boolean's section edges lie 1.3e-7
  and 1.4e-7 off their pcurves on the flanks, measured and proved (their tolerance says 5e-6).
