### Fixed: hollows that were still wrong with nothing said (lane HJN)

- **Two faces that meet in two places are offset with mitred joins** (decisions 87901, 87902): overlapping bosses, a rod with
  a flat, a lens. A block with two overlapping bosses, hollowed by 2, lost both from its hollow, or was refused, as the
  cylinders' seams lay.
- **A wall open at one side is as thick as asked all round** (decision 87904, GitHub issue 180): a hopper gave 0.66 where 2.6
  was asked, with the intersection join. It and its like are made right.
- **Results change: some walls that came out wrong are refused**, and the error says where (decisions 87904, 87906, 87907): shells
  outwards of blocks whose slanted groove runs out through a rounded edge, up to 1.4% out in volume.
- **A room lost from an offset inwards is found beside spline faces and concave edges too** (decisions 87905, 87908), and refused.
- **A room beside an opening that doesn't reach it is no longer lost with nothing said** (decision 87907): a slotted block opened
  at the slot's side, its walls more than half the block below the slot, is refused.
- **Mitred offsets that lose or fill in a room are refused** (decisions 87901, 87904, 87905, 87907): a round boss with a rib, a
  countersink beside a hole, a gap that a wall outwards closes.
