- **Fixed: a fuse or cut, cleaned, could leave an edge joined from spline pieces with a tolerance far above its
  inputs'** (the kernel's decision 96701): a tube on a reparametrised rational ellipse, cut and fused again, now keeps
  its caps' edges at 1e-7 (it was 0.0917, or the operation refused for tolerance growth at end weights 1e-3 and 1e3).
  Results with such edges change: their tolerances, their curves (C0 joints at the pieces' ends, the pieces' degree)
  and any pinned hashes.
  A chamfer or fillet on such an edge, now C0 at its pieces' joints as the input's edges were, can refuse loudly where
  it worked on the old glued curve (a chamfer of 1.5 on the tube's cap: "Unorientable shape", as on the unglued input).
