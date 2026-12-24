### Fixed: `Hollow` and `Offset` with openings came out shut beside a concave edge (lane OSL)

- **Fixed: `Hollow`, and `Offset` with `Openings`, could return a closed solid with a face of no thickness over the
  opening** (kernel decision 75001), where the opening has a concave edge: a side of a pad standing on a box, the floor of
  a pocket, the inside of an L. It was valid and no diagnostic said anything; 0.12.1 and 0.13.0 do it too. The opening is now
  open. Some offsets that were refused for the same reason are made.
- **With `JoinKind.Intersection`, an opening that comes out covered whole is an error** (kernel decision 75002), as on the
  side of a pad, where the pad's inside was left solid. `JoinKind.Arc` makes those shells.
