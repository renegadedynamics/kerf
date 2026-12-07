- **Breaking: `Wire.FromEdges` fails on an edge that doesn't meet the wire so far, where it left the edge out** (decision
  13401). It takes the edges in the order given, each meeting the wire the edges before it make, as OCCT's
  `BRepBuilderAPI_MakeWire` adds them one by one; but OCCT's builder leaves out an edge that doesn't and is done again
  once a later one does, so a square's four edges given out of order came back as a wire of three, open, with no
  diagnostic. It now fails with `construction.disconnected-wire` at the first such edge, never leaving one out. The
  message names the edge by its index (from 0) and says how far each of its ends is from the wire's open ends ("Edge 1
  doesn't meet the wire of edge 0: its ends, at (10, 10, 0) and (0, 10, 0), are 10 and 10 from the wire's open ends at
  (0, 0, 0) and (10, 0, 0)…"), and points to `Wire.Connect` for edges in any order. New: the failure's values `edge`
  (the index) and `gap` (the nearest of those distances), and the edge as its shape. Edges that meet in order make the
  same wire as before. **What a caller does:** nothing, if its edges meet in the order given; otherwise pass them to
  `Wire.Connect`, or put them in order.
