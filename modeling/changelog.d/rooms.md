### Fixed: rooms filled in by `Hollow` and `Offset`, with nothing said

- **Results change: a hollow or offset proved to have a room filled in fails** with the kernel's `offset.face-left-out`, saying where (kernel decision
  89303). A turned shaft with a cross hole through its disc, hollowed with mitred joins, came out valid with much of the disc's room filled in.
- **A result that couldn't be checked for this carries the warning `offset.unverified`**, saying why. It is otherwise as it was.
