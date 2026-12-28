### Fixed: face moves and drafts that were refused (lane LFO)

- **Fixed: `OffsetFaces` and `Draft` refused moves in which the part gains or loses a face, an edge or a corner**: past a notch or a
  hole, off a corner shared with a face in the same plane, or one piece of a split face (kernel decisions 88301 and 88302).
- **`Draft` takes a free-form side** where the faces given are the whole of an outline extruded along the pull: a boss, a pocket or a
  whole part (decision 88303). Give it every face of the outline; a part of one is refused as before.
- **`Draft` no longer gives a part that passes through itself** where a face is drafted in through a hole that isn't beside it: it's
  made right, or refused (kernel decision 88302).
- **A drafted outline keeps its top's and floor's tags**, and walls moved as one each keep their own (kernel decision 88306). A whole
  outline that can't be drafted says why.
- **Changed: the search for the greatest angle a refused `Draft` allows is limited by counted work**, not by two seconds, so the message is
  the same on a busy machine. Where the limit ends it, the message gives the angles it lies between (kernel decision 88307).
- **Fixed: a wall moved or drafted across the floor of a slot could leave part of the floor standing out of it**, with no warning
  (kernel decision 88308).
