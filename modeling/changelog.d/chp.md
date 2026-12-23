- **Results change: `Chamfer` along an edge whose curve isn't C2 is the same however the curve is parametrized, and on
  its length** (kernel decisions 96901-96902): ChFi3d's guide had been moved off such an edge (a rational circle or
  ellipse, as on an imported or lofted tube) by up to 0.06 on a part 10 across, so a chamfer of 0.3 came out 0.297 to
  0.315 wide and its volume depended on the curve's weights. Now measured, built again along the edge where off, and
  refused if still off. A chamfer refused so says why: the kernel's `fillet.off-distance` message, not "failed; try a
  smaller length".
