### Added: curvature-continuous fillets (lane FSH)

- **Added: `ModelFilletOptions.Section`** (kernel decisions 95401 to 95406): with `FilletSection.Curvature`, `Fillet` gives a round
  that leaves each face with that face's own curvature (G2), so reflections cross the join without a kink. The default is circular,
  and a fillet that doesn't ask is unchanged.
- **The radius means the same as before**: that of the ball whose contacts the round runs between. It isn't the section's own radius,
  which is tightest in two bands, one near each face (about 0.60 of it at a square edge), and flatter between them (1.39 of it). Equal area between flat faces; beside a curved face the area
  differs a little.
- **Built** on single straight edges between flat faces, or a flat face and the outside of a cylinder, and on circular edges between a cylinder and a flat face (a hole's
  rim, a boss's root), inside and outside.
- **Edges that meet at a corner, or join smoothly, aren't made with this section yet**, in one call or one after the other: round them with the circular section, or choose edges that don't meet. After such a round, an edge that meets it at a sharp corner can't be rounded at the same size by either section: round such corners with the circular section throughout. Those, varying
  radii and other faces fail, with the kernel's `fillet.section-not-built`; it is never made circular without a word.
- **Refused: a straight edge where the ball rolls inside a cylinder**, such as a bar cut by a flat (this section would pass through the
  flat close to its contact).
- **Refused: a straight edge between two cylinders**, such as two bars side by side (the circular round it is made from is a fitted
  surface there).
- **Cost**: 8 to 26 ms where the circular round takes 1 to 4 (plain edges), 16 to 100 against 2 to 23 beside a cylinder or ending on one (M1 Pro,
  medians).
- **Added: `FigureReference.Section`**: such a round's `Assurance` states its distance from its section.
