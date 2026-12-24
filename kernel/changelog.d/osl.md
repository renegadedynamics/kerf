### Fixed: shells opened beside a concave edge came out shut, without a word (lane OSL)

- **Fixed: a thick or hollow solid opened at a face with a concave edge could be a closed solid with a face of no
  thickness over the opening** (decision 75001): a side of a pad standing on a box, the floor or a wall of a pocket, the
  inside of an L. It was valid, its volume was right and no diagnostic said anything; 0.12.1 and 0.13.0 do it as often.
  The opening is now open, with the wall's rim round it.
- **Results change: some offsets that were refused are made**, for the same reason (the crossed boundaries made a solid
  the validity check refused).
- **Fixed: a rim whose two boundaries cross at corners they share** was one malformed face, valid to the checker, its area
  the difference of its parts; it is now a proper face each side. Shells without either fault are unchanged, bit for bit.
- **A shell whose opening comes out covered whole, where no wall can reach across it, is refused** (`offset.failed`, naming
  the opening; decision 75002), with either join. The engine had left a cavity or walls out, so the volume was wrong too: with
  the intersection join on the side of a pad, with the arc join outwards where two pads have sides in one plane. The other
  join sometimes makes such a shell, but often doesn't. Not told still, with either join: a shut opening all of which lies within the
  wall's thickness of the surfaces of the faces that meet it (a pad's side over a tilted pocket); with the intersection join,
  also one in line with a nearby face that has a sharp edge.
- **A shell opened at a flat face whose edges are rounded, moved inwards, is refused** (`offset.failed`, decision 75002) where
  it came out shut in silence: a box, a slab or a pot with its top edges rounded and its flat top open, the wall thinner than
  the round. The opening isn't made yet. A way round: offset the solid inwards with nothing open, and take that and the flat
  face extruded inwards by the wall's thickness away from the solid.
- **Known:** a few shells come out with
  a tolerance of 1e-3, with the warning `offset.tolerance-grown`.
- **Known, not new:** a fillet along the edges of such a rim often fails, with an error (6 of 10 edges at a radius of 0.05,
  where an ordinary rim took 8 of 8).
