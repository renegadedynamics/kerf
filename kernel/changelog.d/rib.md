### Fixed: a rib's other foot could be rounded unasked (lane CHK)

- **Fixed: a fillet of a rib's foot, the upright at its end and the rim of a hole near the foot also rounded the rib's other foot, without a word** (new since
  0.13; decisions 95271 and 95272). It now rounds what was asked, or is refused with `fillet.off-round`. A rib as long as its plate, which was refused, is built again.
- `fillet.tangent-end` says that two calls may build the fillet or chamfer where the edges asked, convex and concave, form two runs or more (decision 95273).
