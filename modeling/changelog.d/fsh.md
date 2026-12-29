### Added: curvature-continuous fillets (lane FSH)

- **Added: `ModelFilletOptions.Section`** (kernel decisions 95401 to 95406): with `FilletSection.Curvature`, `Fillet` gives a round
  that leaves each face with that face's own curvature (G2), so reflections cross the join without a kink. The default is circular,
  and a fillet that doesn't ask is unchanged.
- **The radius means the same as before**: that of the ball whose contacts the round runs between. It isn't the section's own radius,
  which is tightest in the middle, about 0.60 of it at a square edge. Equal area between flat faces; beside a curved face the area
  differs a little.
- **Built** on single straight edges between flat faces, or a flat face and the outside of a cylinder, and on circular edges between a cylinder and a flat face (a hole's
  rim, a boss's root), inside and outside. Corners, edges that run on smoothly into another, varying radii, the inside of a cylinder along a straight edge and other faces fail, with
  the kernel's `fillet.section-not-built`; it is never made circular without a word.
- **Added: `FigureReference.Section`**: such a round's `Assurance` states its distance from its section.
