- **An offset surface is evaluated on its own side where its basis's normal is singular** (decision 57002): beside a
  line where the basis's speed is zero, the offset's normal came from higher derivatives with a sign that didn't follow
  the side, and an offset of an extruded offset hyperbola was evaluated 0.4 off its surface, on the other side of its
  basis, with no word. The normal now takes its side from its neighbours on that side, as the owner ruled (decision 8),
  and its derivatives turn with it. OCCT 8.0.1 does the same as Kerf did; Kerf differs from it here.
- **A sweep's history names the right edge for each section's vertex** (decision 57003): through two or more sections,
  a section's reversed edge gave its two vertices each other's edge along the path in `Sweeps.Sweep`'s history
  (`Generated`), silently (decision 2996). Each vertex now generates the edge through it. OCCT 8.0.1 has the same fault;
  Kerf differs from it here.
