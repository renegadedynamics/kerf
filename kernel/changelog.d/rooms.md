### Fixed: rooms filled in by an offset or hollow, with nothing said

- **Results change: an offset or hollow proved to have a room filled in is refused**, `offset.face-left-out`, saying where (decision 89303). A
  turned shaft with a cross hole through its disc, hollowed with mitred joins, came out valid with much of the disc's room filled in.
- **A result that couldn't be checked for this carries the warning `offset.unverified`**, saying why. It is otherwise as it was.
