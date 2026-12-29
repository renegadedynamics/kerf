### Fixed: a rib's other foot could be rounded unasked (lane CHK)

- `Fillet` of a rib's foot, the upright at its end and the rim of a hole near the foot also rounded the rib's other foot, without a word (new since 0.13). It
  now rounds only what was asked, with the warning `fillet.corner-patched` at the corner, or fails with `modeling.fillet-failed` (kernel decision 95271).
