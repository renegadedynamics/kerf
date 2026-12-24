### Fixed: the curve of a wire that starts with a closed edge (lane PLO)

- **Fixed: `Wire.ToCurve()` of a wire whose first edge is closed and reversed ran every edge backwards**, so it jumped at
  each joint (decision 73001): the outline of a cylinder's side, a torus, or a circle and a line from its seam. So did a
  wire whose first two edges meet at both ends, there and back along a seam. OCCT's `BRepAdaptor_CompCurve` does the same.
  A sweep along such a wire, or guided by one, reads this curve.
- **Fixed: `Wire.OrderedEdges()` and `ToCurve()` of a line up to a loop, reversed, left the loop out** (decision 73003): a
  line and a circle, or any wire with several edges leaving one vertex, where the first of them comes to an end. Every
  edge is walked now where one walk can take them all. OCCT's `BRepTools_WireExplorer` leaves them out.
