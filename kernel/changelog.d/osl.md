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
- **Fixed: a shell opened at a flat face whose edges are rounded, moved inwards, came out shut in silence** (decision 75003):
  a box, a slab or a pot with its top edges rounded and its flat top open. It is now open, with either join. Where the wall is
  thinner than the round, or equal to it, the whole flat face is open and its walls go straight in from its edge; where it is
  thicker, a flat rim is left. Several openings, those that share a sharp edge among them, holes through the opening, tilted openings and splines beside it work too.
- **Results change: some of these that were refused are made**, among them pots and rounded rectangles with the intersection
  join, which gave `offset.miter-not-straight`.
- **An opening covered whole beside a rounded edge is refused** (decision 75002) where the wall is thicker than the round and
  the engine left a hollow out: the round's surface run on seemed to reach across the opening, so it was given shut.
- **Such a shell that can't be shown right is refused**: a pad or a blind hole in the opening, whose shell would come apart; a
  wall as thick as the round or thicker where the sides aren't square to the opening; a pocket in a side too near the opening;
  a face over a step; a hole from below that ends less than about twice the wall beneath the opening, which a sharp box can have;
  and openings whose shared sharp edge isn't square or is broken by a notch.
- **`IntersectAllFaces` and `RemoveInternalEdges` don't matter to such a shell:** it is built as if both were set.
- **Known, as with any offset of a round:** where the wall is within about 3e-4 of the round's radius but not equal to it, the
  shell is right but its mesh can be unclosed, so an STL of it doesn't read back as a solid. Use a wall equal to the round.
- **Known:** a few shells come out with
  a tolerance of 1e-3, with the warning `offset.tolerance-grown`.
- **Known, not new:** a fillet along the edges of such a rim often fails, with an error (6 of 10 edges at a radius of 0.05,
  where an ordinary rim took 8 of 8).
