### Fixed: lofts overlapping themselves at an edge, a corner or a crease built valid (lane LEC)

- **Fixed: `Loft` of a shape whose parts press into each other along an edge could build valid** (`construction.loft-folds`;
  kernel decision 82401): where a corner of the sections, the circle between two faces of a ruled loft, or the loft's
  end ring touches another part of the loft, and where a loft closing in a sharp crease crosses itself right beside
  it. These were listed as known misses (overlaps up to 2.9e-2 of the size built). Each is now refused, and the message
  says that the loft passes into another part of itself at an edge, or through itself beside the edge it closes at.
- **Results change:** a few lofts that built are now refused, each with a measured overlap or crossing: 33 of 8,000
  random lofts closing in a crease, 24 of 560 with cornered sections. Lofts of sections with thin walls, notches or
  slits are unchanged (600 tried).
- **Cost:** `Loft` takes 1.04 to 1.38 times as long (round sections under 1.1), up to 1.6 times for the kinds fixed.
  `Sweep` is unchanged, and is not checked this way.
- **Known misses, not new** (kernel decision 82401): a flat end of a loft pressed onto a flat side of the same loft can
  still build valid up to 1.0e-3 deep on a loft 16 long (3.2e-3 before), and a loft to a point can push its tip into
  its own side by up to 1.8e-3 at size 16.5. Leave such ends more room than that.
- **The message beside a crease** says to open the angle or use fewer sections; more sections make it worse.
