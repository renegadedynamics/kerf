- **New: `PatchConstruction.Variational`**, a trimmed degree-5 B-spline fill for loops of three and of five to
  eight sides (decision 90001).
- **Results change: were refused. Breaking.** `Patch` fills a loop of three or of five to eight sides with the
  variational fill (`Report.Construction` is `Variational`) before the plate, after the plane and the quadric. Loops
  the plate refused as off their boundary now mostly build; a loop the fill declines (a reflex corner, a corner nearly
  straight, points asked) goes to the plate as before. Four-sided loops are unchanged.
- **Results change: were wrong or refused late. Breaking.** `Patch` refuses a corner where an edge asked tangent meets
  one that isn't, and that edge leaves the face's tangent plane there, with `modeling.patch-corner-overconstrained`, now
  carrying the value `reason` (1: two faces' tangent planes differ; 2: this case) (decision 90002).
