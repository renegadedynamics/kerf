### Fixed: fillet corners that were quietly the wrong shape (lane FCR)

- **Fixed: `Fillet` of two edges that meet at a corner could fill the corner with a patch instead of the round** (kernel
  decisions 86501 to 86506). The solid was valid, and nothing said so. It happened with an edge longer than about 30 to
  50 radii ending under a curved top, with unequal radii under a cylinder, and on fitted surfaces with creases. A block 10 wide and 50 deep under a
  curved top, with a top edge and the upright edge at its end rounded by 1, lost 3.827 mm³ where 3.949 is right.
- **Fixed: some of these were refused** ("Not closed", "Bad orientation") where the two rounds touch the third edge
  nearly, but not quite, at one point. `Chamfer` had the same fault. A looser
  `ModelFilletOptions.Tolerance` could turn such a refusal into a quietly wrong corner; it no longer does.
- **Results change:** a part with such a corner has one face fewer than before and a slightly different volume. If you
  have rounded curved-top parts with an earlier version, build them again.
- **A corner that still can't be made right is refused**: a corner of two equal convex, or two concave, edges is checked
  against the rolling ball. Corners between a convex and a concave edge aren't checked.
