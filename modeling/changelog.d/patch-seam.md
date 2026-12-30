### Fixed: `Enclose` refused solids closed by a patch with arc sides (lane patch-seam)

- **Fixed: walls with arched tops and the `Patch` over them were often refused at the default tolerance**,
  `modeling.sew-inconsistent`, though they meet exactly. Where `Enclose`, `Sew` or `Openings` would refuse faces for the
  sewing's own coarse fit, they now sew them once more with a closer one, under the same checks (decision 95351). Faces that
  were accepted give the same result as before, and faces that truly lie apart are still warned of or refused.
- Such faces are closed only where every two of them are proved not to go through one another, and none to fold or go through
  itself. Otherwise the refusal stands (decision 95356).
- A corner of a solid closed that way can keep a tolerance past the one asked, though its edges lie within it. The warning
  `modeling.sew-tolerance-raised` says so, with the loosest corner's tolerance and the one asked (values `corner-tolerance`
  and `asked`) (decision 95355).
- Such a refusal can take longer than before, as the faces are sewn twice before it is given.
