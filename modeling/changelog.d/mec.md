### Fixed: fillets at corners of four edges and more (lane MEC)

- **Fixed: `Fillet` of two or more edges that meet at a corner of four edges or more, such as a pyramid's tip, filled the
  corner with a smooth patch that wasn't the round** (kernel decisions 87301 to 87303). It was valid, typically 0.12 of
  the radius off, and nothing said so.
  - **Two edges:** the two rounds now meet in a mitre, as at a corner of three edges, whatever their radii and the faces.
  - **Every edge, between flat faces with one radius:** the corner is now pieces of ball and of cylinder of that radius,
    and a single piece of ball where one ball touches all the faces.
- **Anything else at such a corner is built as before, now with the warning `fillet.corner-patched`:** three edges or more
  but not all, all with different radii or between curved faces, and a convex edge with a concave one. The message names the
  corner and says how far off the round it is.
- **Results change:** a part with such a corner has slightly different volume, and its corner other faces. If you have rounded
  the tips of pyramids, gems or roofs with an earlier version, build them again. Two rounds at such a corner have one face
  fewer than before. A selector that picked the corner's patch finds the mitre's edge, or pieces of ball, there.
- Some of these corners that were refused now build. None that was built is refused.
- **A fillet refused because its corner of three edges would be wrong says so**: which corner, how far off, and what to try. It
  said only that it couldn't be built.
