### Documentation: the diagnostic for a tag that can't be followed (lane NAM)

- `modeling.tag-unknown` replaces `modeling.tag-not-carried` in the list of diagnostics (decision 77002).

### Fixed: the history of fillets and chamfers on edges in one line (lane NAM)

- `Generated` gave an edge the rounds or chamfers of other edges in one line with it, or on one circle, as those faces
  lie on one surface: on the top of two crossed bars, a round 14 mm away. Each edge now has its own faces only (decision
  77006). The solids are unchanged.
