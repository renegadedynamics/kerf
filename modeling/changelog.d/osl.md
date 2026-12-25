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
- **Fixed: a flat face whose edges are rounded came out shut in silence** when it was opened inwards (GitHub issue 179; kernel
  decision 75003): a box, a slab or a pot with its top edges rounded, hollowed with the flat top open. It is now open, with either
  `JoinKind`. Where the wall is thinner than the round, or equal to it, the whole flat face is open and its walls go straight
  in from its edge; where it is thicker, a flat rim is left. Some that were refused are made.
- **Still an error:** a pad or a blind hole in such an opening, whose shell would come apart; a wall as thick as the round or thicker
  where the sides aren't square to the opening; a pocket in a side too near the opening; a face over a step; a hole from below
  that ends less than about twice the wall beneath the opening, which a box with sharp edges can have; and openings whose shared sharp edge isn't square or is broken by a notch.
- **Known, as with any `Offset` of a round:** where the wall is within about 3e-4 of the round's radius but not equal to it, the
  shell is right but its mesh can be unclosed, so an STL of it doesn't read back as a solid. Use a wall equal to the round.
- **A cylinder cut by slanted planes and opened at one of them is an error** where it came out valid, shut, without one of its
  walls and with the wrong volume (GitHub issue 215), mostly with `JoinKind.Intersection`. Many such solids are still refused
  with either `JoinKind`, and whether one is can turn on how it was built.
- **Known:** `Fillet` along the edges of such an opening's rim often fails, with an error.
