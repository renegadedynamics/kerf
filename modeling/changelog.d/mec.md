### Fixed: fillets at corners of four edges and more (lane MEC)

- **Fixed: `Fillet` of two or more edges that meet at a corner of four edges or more, such as a pyramid's tip, filled
  the corner with a smooth patch that wasn't the round** (kernel decisions 87301 to 87313). It was valid, typically 0.12
  of the radius off, and nothing said so. **Every edge rounded by one radius now leaves the ball's skin; anything else
  leaves the mitre:**
  - **The ball's skin,** between flat faces, is pieces of ball and of cylinder of that radius, and a single piece of
    ball where one ball touches all the faces.
  - **The mitre** is what each round would leave alone, in common, whatever their radii and the faces: two edges, more
    but not all of them, or all of them with radii that differ. The order of the edges makes no difference,
    but now and then, where only one order can be built, another leaves the patch and its warning.
- **What can't be built so is built as before, now with the warning `fillet.corner-patched`:** every edge between curved
  faces, and a convex edge with a concave one. The message names the corner and says about how far off the round it is.
- **Two edges at a corner of three that were refused because the corner would be wrong are built** as their mitre where
  that can be proved, such as an upright and a top edge of a hexagonal prism of radius 5 at 4.4. The rest are refused as
  before, now saying which corner, how far off, and what to try.
- **Results change:** a part with such a corner has slightly different volume, and its corner other faces. If you have
  rounded the tips of pyramids, gems or roofs with an earlier version, build them again. Rounds that meet in a mitre
  have one face fewer than before. A selector that picked the corner's patch finds the mitre's edge, or pieces of ball,
  there. If you relied on such a fillet failing to find the largest radius, a larger one can succeed now.
- **Radii that nearly agree:** all the edges of a corner by one radius leave the ball's skin, and by radii that differ,
  however little, the mitre, which is a sharper corner. Radii less than 1e-7 apart, as 0.3 and 0.1 + 0.2, are one.
- **A loft's rim round a re-entrant corner,** as a pocket with walls that lean: such a fillet is built as before, and now
  has the warning where two rounds are mitred at a corner that a rolling ball would turn round.
- Some of these corners that were refused now build. None that was built is refused.
- **Time:** a corner with three rounds or more that end in a mitre takes up to 2.7 times as long as before, and one with
  every edge rounded by radii that differ 3 to 4 times: each round after the first is a Boolean. On an imported part
  with curved faces the second can be 18 times, about a second.
