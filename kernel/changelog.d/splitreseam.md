- Results change: splits near a seam are made right. `BooleanOperations.Split` first moves each periodic face's seam
  that runs within a hundred tolerances of the other side (and doesn't cross it) away from it: the face on the same
  surface, its seam elsewhere, the new seam the old one's image in the history. A cylinder, cone, sphere, torus or surface of
  revolution is turned about its axis; a periodic B-spline's origin is moved; a torus's outer equator (its v seam)
  and a revolved periodic profile's start are moved along v; a sphere whose poles lie on the other side is turned,
  poles and seam both away (decision 2820's turning). The splits that decisions 90301 to 90305 made fail (a plane
  through a torus's, cone's, sphere's or revolved spline's axis 1e-9 to 1e-3 rad from its seam), and the sphere
  split through its poles by a planar B-spline square, which was still silently wrong, now give the analytic halves, as do
  most splits by a large cylinder's side through a torus's or sphere's axis near its seam (decision 90306 made them fail).
  A split where no seam comes near the tools is made as before. The pieces of a face given a new seam are its
  images in the history, through the new face; edges the new seam crosses come back split there, and a closed edge
  it crosses (a circle) comes back one edge starting there (decisions 90303 and 90321 to 90324, placeholders).
  Single-face periodic bodies only: where two periodic faces sharing an edge both have their seam near the tools (a
  cylinder with a filleted or chamfered rim, a stepped shaft revolved from a profile), nothing is moved for any body of
  the operation (one filleted pin among its inputs stops the turning of a plain cylinder beside it), and the split
  is made as before: at scale 1e-3, 1e-4 rad from the seams, a piece keeps an edge grown to 6e-7 over the sliver
  between the plane and the old seam, and measured closed (decision 90401) its volume is right; read from its faces alone
  it seemed a part in 1e5 off (decision 90321's known limit).
- Results change: `BooleanOperations.Cut`, `Intersect` and `Fuse` move a seam that runs within a hundred tolerances along a
  plane face of the other inputs away from it first, as the split does. A torus, half torus, cone or revolved spline at
  scale 1e-3 cut, commoned or fused with a box whose face passes through its axis 1e-4 rad from its seam lost the sliver
  between them, silently (φ/2π of the solid, within the check's band); at scale 1e4 and 1e-8 rad they failed. Both are
  now right. Near curved faces nothing changes: the turning made again (decision 2820) still judges (decision 90322,
  placeholder). Each moved vertex and seam is the image of its own old one in the history: a seam end's on that end's
  circle, a new seam piece of the old pieces beside it; a vertex where the new seam splits an open edge is new
  (decision 90325). A fault of Kerf's own met while seams or spheres are turned fails the operation with
  `kerf.engine-fault`, `BooleanOperations.RetryWithSpheresTurned` included (it gave null, "no retry", so a caller kept
  its first result); an engine failure there still leaves the operation as given. Kerf's own Boolean after a feature's
  draft prism failed, and the split of a cone's faces at its apex in a thickening, give such a fault rather than trying
  another way. The fault carries the value `turning` = 1 (`Diagnostic.TryGetValue("turning", ...)`); only it changes
  those routes: a `kerf.engine-fault` met in the Boolean or split itself, which carries none, is handled as before.
