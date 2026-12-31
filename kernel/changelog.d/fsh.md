### Added: curvature-continuous fillets (lane FSH)

- **Added: `FilletOptions.Section`, with `FilletSection.Curvature`** (decisions 195401 to 195406): a round that leaves each face
  with that face's own curvature (G2), where the circular round is only tangent. The default is `Circular`, and a fillet that
  doesn't ask is unchanged.
- **The size is the rolling ball's radius, not the section's own.** The round runs between the lines where a ball of that radius
  touches the faces, as the circular one does; it is tightest in two bands, one near each face
  (a radius of 0.60 of the size at a square edge), with a flatter strip between them (1.39 of the size). Equal area between flat faces; beside a curved face the area differs a little (2.368 against 2.250 mm² for a
  ball of 2 between a plate and a pipe of radius 10 sunk 4 into it).
- **Built** on straight edges between two planes, or a plane and the outside of a cylinder along the edge, and on circular edges
  between a plane and a cylinder square to it, inside and outside, one or several that don't meet. The face is an exact rational surface.
- **Edges that meet at a corner, or join smoothly, aren't made with this section yet**, in one call or one after the other: round them with the circular section, or choose edges that don't meet. After such a round, this section can't be used on an edge that meets it at a sharp corner, nor is the circular one built there at the first round's size or near it (a clearly smaller one may be): round such corners with the circular section throughout.
- **Refused, never made circular instead** (new code `fillet.section-not-built`): those, radii that vary, other faces and edges, a hole, void, boss or another solid in the space where the two rounds differ or that the round fills, and a
  size that uses a face up. The message says why, and whether the circular round was made on the way, and so may do.
- **Refused: a straight edge where the ball rolls inside a cylinder**, such as a bar cut by a flat (this section would pass through the
  flat close to its contact).
- **Refused: a corner that could be collapsed, with `TightCorners.Collapse`**, naming both options: the corner is collapsed with the circular section only.
- **Refused: a straight edge between two cylinders**, such as two bars side by side (the circular round it is made from is a fitted
  surface there).
- **Stated on every result** (`fillet.round-measured`): the round's distance from its section, and `curvature-deviation`, how far
  its curvature is from the faces' at the joins, both measured on the face as built.
- **Cost**: once warmed up, 6 to 17 ms where the circular round takes 0.9 to 1.8 (a box's edge, a hole's rim), 17 to 93 against 1.7 to 44
  beside a cylinder along the edge or with ends that aren't square to it, and 44 to 97 against 23 to 33 on a plate with 100 holes. The
  first fillet a program makes takes longer: 0.33 to 0.68 s, against 0.18 to 0.39 s for a circular one (M1 Pro, three cores).
