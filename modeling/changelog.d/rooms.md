### Fixed: rooms filled in by `Hollow` and `Offset`, with nothing said

- **Results change: a hollow or offset proved to have a room filled in fails** with the kernel's `offset.face-left-out`, saying where (kernel decision
  89303). A turned shaft with a cross hole through its disc, hollowed with mitred joins, came out valid with much of the disc's room filled in. Some are now made right instead: a flat bar of 20 x 60 x 6.06 with a hole of radius 1.8 across it, walls of 3, keeps both of its rooms.
- **A result that couldn't be checked for this carries the warning `offset.unverified`**, saying why. It is otherwise as it was.
- **Not every lost room is found**: a pass is no proof. A room filled in just beneath a flat opening with rounded edges isn't seen, with either join.
