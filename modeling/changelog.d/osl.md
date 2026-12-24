### Fixed: `Hollow` and `Offset` with openings came out shut beside a concave edge (lane OSL)

- **Fixed: `Hollow`, and `Offset` with `Openings`, could return a closed solid with a face of no thickness over the
  opening** (kernel decision 75001), where the opening has a concave edge: a side of a pad standing on a box, the floor of
  a pocket, the inside of an L. It was valid and no diagnostic said anything; 0.12.1 and 0.13.0 do it too. The opening is now
  open. Some offsets that were refused for the same reason are made.
- **An opening that comes out covered whole, where no wall can reach across it, is an error** (kernel decision 75002), with
  either `JoinKind`: a cavity or walls had been left out. It happens on the side of a pad with `JoinKind.Intersection`, and
  outwards with `JoinKind.Arc` where two pads have sides in one plane. The other join sometimes makes the shell, but often doesn't.
  Not told still, with either `JoinKind`: a shut opening all of which lies within the wall's thickness of the surfaces of the
  faces that meet it (a pad's side over a tilted pocket); with `JoinKind.Intersection`, also one in line with a nearby face that has
  a sharp edge.
- **Opening a flat face whose edges are rounded is an error** (GitHub issue 179; kernel decision 75002) where it came out shut
  in silence: a box, a slab or a pot with its top edges rounded, hollowed with the flat top open and the wall thinner than
  the round. The opening isn't made yet. A way round: `part - Offset(part, -wall) - Extrude(top, -wall)`, the last a little
  longer so that it runs into the hollow.
- **Known:** `Fillet` along the edges of such an opening's rim often fails, with an error.
