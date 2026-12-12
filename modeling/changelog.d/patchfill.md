- **New: `PatchConstruction.Variational`**, a trimmed degree-5 B-spline fill for loops of three and of five to
  eight sides (decision 90001). Not
  yet chosen by `Patch`: an internal switch keeps it off until its comparison with the plate is ruled on.
- **Results change: were wrong or refused late. Breaking.** `Patch` refuses a corner where an edge asked tangent meets
  one that isn't, and that edge leaves the face's tangent plane there, with `modeling.patch-corner-overconstrained`, now
  carrying the value `reason` (1: two faces' tangent planes differ; 2: this case) (decision 90002).
