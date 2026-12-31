### Documentation: the diagnostic for a tag that can't be followed (lane NAM)

- `modeling.tag-unknown` replaces `modeling.tag-not-carried` in the list of diagnostics (decision 3969).

### Fixed: the history of fillets and chamfers on edges in one line (lane NAM)

- `Generated` gave an edge the rounds or chamfers of other edges in one line with it, or on one circle, as those faces
  lie on one surface: on the top of two crossed bars, a round 14 mm away. Each edge now has its own faces only (decision
  3973). The solids are unchanged.
- Where edges run on smoothly into one another, `Generated` gave the last one no face and the one before it both, as OCCT
  does. Each now has its own (decision 3976).

### Fixed: the history of an offset cone's tip (lane NAM)

- `Generated` of a cone's tip now gives the sphere a rounded offset or shell puts there, as it does for any other corner
  (decision 3978). OCCT leaves it out. The solids are unchanged.

### Fixed: an earlier fillet recorded of a later edge (lane NAM)

- `Generated` of an edge filleted in line with one filleted before, at the same radius, as on opposite arms of a cross, gave the
  earlier round as well (decision 3979). The solids are unchanged.
