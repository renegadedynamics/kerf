- **Breaking: `Wire.Stitch` fails where an edge doesn't meet the wire so far, where it left the edge out** (kernel
  decision 13401). It adds this wire's edges, then the other's, one by one through the kernel's `Wire.FromEdges`, which
  left out an edge that didn't meet the wire built so far and went on, so a wire whose first edge lay away from this one
  was stitched on without it. It now throws `ModelingException` carrying the kernel's `construction.disconnected-wire`,
  which names the edge by its index among the two wires' edges and says how far its ends are from the wire's open ends.
  A face's and a loft's wires that Kerf.Modeling builds the same way (a controlled loft's faces and caps, a ruled taper's
  caps and sides) fail the same way rather than come out with an edge missing; their edges meet in order, so they are
  unchanged. **What a caller does:** nothing, if each edge meets the wire before it; otherwise use `Wire.Make` with the edges,
  which takes them in any order.
