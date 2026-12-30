### Fixed: `Enclose` refused solids closed by a patch with arc sides, and built some whose faces cross (lane patch-seam)

- **Changed: `Enclose` now refuses some parts it used to build, because their faces go through one another**: two arched patches
  whose middles pass each other, or a floor or lid that bulges out through a wall. 0.13.1 builds most of these too, so this is
  stricter than 0.13.1; every such part we know has faces that really cross. `Enclose` used to find only crossings that reach an
  edge. The failure is `modeling.enclose-self-intersects`, with an estimate of the depth (value `depth`) where the search on the
  faces found it. Where the depth is within what the faces' own edges and corners state, the part is built with a new warning from
  `Enclose`, `kerf.faces-cross`, with the depth and the two faces. A crossing can still be missed: one within about 0.1% of the
  face's width of a side the two faces share, or one narrower than about a thirtieth of the face's length, as one of a row of
  small bumps (a 40 x 30 x 10 box under a lid with 24 small bumps in a row towards a wall, 1.65 mm apart, one of them out through
  it, was built without a word at 0.3 mm through and refused at 1 mm). Whether such a one is found can depend on how the part is
  turned. `Sew` doesn't look for one (decisions 95357 and 95359).
- **Fixed: walls with arched tops and the `Patch` over them were often refused at the default tolerance**,
  `modeling.sew-inconsistent`, though they meet exactly. Where `Enclose`, `Sew` or `Openings` would refuse faces for the
  sewing's own coarse fit, they now sew them once more with a closer one, under the same checks (decision 95351). Faces that
  were accepted give the same result as before, and faces that truly lie apart are still warned of or refused.
- Such faces are closed only where every two of them are proved not to go through one another, and none to fold or go through
  itself. Otherwise the refusal stands (decision 95356).
- **Known loss against 0.13.1:** walls with arched tops, their patch, and a floor that runs on past the end of its spline's knots can be
  refused, `modeling.sew-inconsistent`, though they are right and 0.13.1 closed them: 8 of the boxes we tried (decision 95356).
- A corner of a solid closed that way can keep a tolerance past the one asked, though its edges lie within it. The warning
  `modeling.sew-tolerance-raised` says so, with the loosest corner's tolerance and the one asked (values `corner-tolerance`
  and `asked`) (decision 95355).
- Such a refusal can take longer than before, as the faces are sewn twice before it is given: about 1.1 to 1.7 times as long at the
  median of two sets of parts, and up to 5 times (0.5 s at most) on the small parts measured whose faces do cross. Where
  the proof can't be settled for two faces it took up to about 3 s more, and it can take longer on a part of many faces.
- **Fixed: some boxes under many patches were refused with "the faces couldn't be checked for crossing one another"**, though their
  faces only share a straight side. The kernel's section of two faces can fail in one order and work in the other. `Enclose` now
  tries both, and takes "no crossing" from the second only where every two faces of the solid are proved clear of each other, and
  none to fold or go through itself (decision 95358).
