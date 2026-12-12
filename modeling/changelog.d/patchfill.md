- **New: `PatchConstruction.Variational`**, a trimmed degree-5 B-spline fill for loops of three and of five to
  eight sides (decision 90001).
- **Results change: were refused. Breaking.** `Patch` fills a loop of three or of five to eight sides with the
  variational fill (`Report.Construction` is `Variational`) before the plate, after the plane and the quadric. Loops
  the plate refused as off their boundary now mostly build; a loop the fill declines (a reflex corner, a corner nearly
  straight, points asked) goes to the plate as before. Four-sided loops are unchanged.
- **Results change: were wrong or refused late. Breaking.** `Patch` refuses a corner where an edge asked tangent meets
  one that isn't, and that edge leaves the face's tangent plane there, with `modeling.patch-corner-overconstrained`, now
  carrying the value `reason` (1: two faces' tangent planes differ; 2: this case) (decision 90002).
- **New: `ModelingDiagnostics.PatchFillDeclined`** (`modeling.patch-fill-declined`): where the variational fill
  doesn't apply to a loop and the plate is then refused, the refusal carries the fill's reason as this warning
  (decision 90001).
- **Results change: were built pinched. Breaking.** The variational fill declines a loop with a corner turning less
  than 30° (it was 10°), and one whose accepted surface curves more than 6 times as tightly close to a corner as
  elsewhere: such fills pinched at nearly straight corners (46 times the curvature elsewhere at a turn of 11°). Those
  loops go to the plate, and a refusal says why (decision 90001).
- **Results change: could be cut short silently (no loop tried did).** A side whose curve over the fill's domain can't be fitted within 1e-6
  is declined rather than used as fitted; the fill's domain checks its time limit too (decision 90001).
- The variational fill allocates about a third less, with the same results (decision 90001).
