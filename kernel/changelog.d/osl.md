### Fixed: shells opened beside a concave edge came out shut, without a word (lane OSL)

- **Fixed: a thick or hollow solid opened at a face with a concave edge could be a closed solid with a face of no
  thickness over the opening** (decision 75001): a side of a pad standing on a box, the floor or a wall of a pocket, the
  inside of an L. It was valid, its volume was right and no diagnostic said anything; 0.12.1 and 0.13.0 do it as often.
  The opening is now open, with the wall's rim round it.
- **Results change: some offsets that were refused are made**, for the same reason (the crossed boundaries made a solid
  the validity check refused).
- **A shell whose opening comes out covered whole is refused** (`offset.failed`, naming the opening; decision 75002).
  This is the intersection join on parts of flat faces, on the side of a pad: the pad's cavity was left out, so the volume
  was wrong too. The arc join makes those shells.
