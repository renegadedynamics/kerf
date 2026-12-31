### Added: curvature-continuous fillets (lane FSH)

- **Added: `ModelFilletOptions.Section`** (kernel decisions 195401 to 195406): with `FilletSection.Curvature`, `Fillet` gives a round
  that leaves each face with that face's own curvature (G2), so reflections cross the join without a kink. The default is circular,
  and a fillet that doesn't ask is unchanged.
- **The radius means the same as before**: that of the ball whose contacts the round runs between. It isn't the section's own radius,
  which is tightest in two bands, one near each face (about 0.60 of it at a square edge), and flatter between them (1.39 of it). Equal area between flat faces; beside a curved face the area
  differs a little.
- **Built** on single straight edges between flat faces, or a flat face and the outside of a cylinder, and on circular edges between a cylinder and a flat face (a hole's
  rim, a boss's root), inside and outside.
- **Edges that meet at a corner, or join smoothly, aren't made with this section yet**, in one call or one after the other: round them with the circular section, or choose edges that don't meet. After such a round, this section can't be used on an edge that meets it at a sharp corner, nor is the circular one built there at the first round's size or near it (a clearly smaller one may be): round such corners with the circular section throughout. Those, varying
  radii and other faces fail, with the kernel's `fillet.section-not-built`; it is never made circular without a word.
- **Refused: a straight edge where the ball rolls inside a cylinder**, such as a bar cut by a flat (this section would pass through the
  flat close to its contact).
- **Refused: a corner that could be collapsed, with `TightCorners.Collapse`**, naming both options: the corner is collapsed with the circular section only.
- **Refused: a straight edge between two cylinders**, such as two bars side by side (the circular round it is made from is a fitted
  surface there).
- **Cost**: once warmed up, 6 to 17 ms where the circular round takes 0.9 to 1.8 (a box's edge, a hole's rim), 17 to 93 against 1.7 to 44
  beside a cylinder along the edge or with ends that aren't square to it, and 44 to 97 against 23 to 33 on a plate with 100 holes. The
  first fillet a program makes takes longer: 0.33 to 0.68 s, against 0.18 to 0.39 s for a circular one (M1 Pro, three cores).
- **Added: `FigureReference.Section`**: such a round's `Assurance` states its distance from its section.
