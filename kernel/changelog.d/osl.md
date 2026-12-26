### New: shells opened at a flat face with rounded edges (lane OSL)

- **A shell opened at a flat face whose edges are rounded, moved inwards, is made** (decision 75003): a box, a slab or a pot
  with its top edges rounded and its flat top open. 0.13.1 refused it, and before that it came out shut in silence. Either join does. Where the wall is
  thinner than the round, or equal to it, the whole flat face is open and its walls go straight in from its edge; where it is
  thicker, a flat rim is left. Several openings, those that share a sharp edge among them, holes through the opening, tilted openings and splines beside it work too.
- **Results change: some of these that were refused are made**, among them pots and rounded rectangles with the intersection
  join, which gave `offset.miter-not-straight`.
- **An opening covered whole beside a rounded edge is refused** (decision 3741) where the wall is thicker than the round and
  the engine left a hollow out: the round's surface run on seemed to reach across the opening, so it was given shut.
- **Such a shell that can't be shown right is refused**: a pad or a blind hole in the opening, whose shell would come apart; a
  wall as thick as the round or thicker where the sides aren't square to the opening; a pocket in a side too near the opening;
  a face over a step; a hole from below that ends less than about twice the wall beneath the opening, which a sharp box can have;
  and openings whose shared sharp edge isn't square or is broken by a notch.
- **`IntersectAllFaces` and `RemoveInternalEdges` don't matter to such a shell:** it is built as if both were set.
- **Known, as with any offset of a round:** where the wall is within about 3e-4 of the round's radius but not equal to it, the
  shell is right but its mesh can be unclosed, so an STL of it doesn't read back as a solid. Use a wall equal to the round.

### Fixed: a wall that covered part of its opening (lane OSL)

- **Fixed: a thin wall outside a part whose opening runs on smoothly into a round could cover a strip of the opening**, valid and
  with no diagnostic (decisions 75004 and 75005; GitHub issue 232). Outside a box with a top edge rounded by 4, its top open, a wall
  of 0.2 covered a strip 1.28 wide. 0.13.1 made these where 0.13.0 refused them; a few with the intersection join were silent before that too. Now most are made right, with either join.
- **A wall that still covers part of an opening, inwards or outwards, is refused** with `offset.failed`, which names the opening and
  a place on it. Some openings beneath a rounded edge are, with the intersection join, as are some at the side of a slot with round ends.
- **So is a wall made outwards that runs on past the plane of its opening**, which with the intersection join could happen beside a slot as
  deep as a rounded edge's radius, with nothing said.

### Fixed: a face turned inside out passed after a repair (lane OSL)

- **`OffsetVolumes.CheckFaces` finds a face moved past its centre of curvature** and gives `offset.too-large` (decision 75006; GitHub
  issue 238). It has no history to go by, and passed one.
- **Fixed: a thick solid that moved a hole a hair more than twice its radius could take five minutes to be refused** (decision
  75007), since 0.13.1. It is refused at once.
