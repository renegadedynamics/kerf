### Fixed: face moves and drafts that were refused (lane LFO)

- **Fixed: `OffsetFaces` and `Draft` refused moves in which the part gains or loses a face, an edge or a corner**: past a notch or a
  hole, off a corner shared with a face in the same plane, or one piece of a split face (kernel decisions 88301 and 88302).
- **A side drafted past the far edge is now built**: a box's side leant so far that it comes to the opposite side below the top gives
  a wedge, and the top is gone (kernel decision 88302). It was refused (`modeling.draft-failed`).
- **`Draft` takes a free-form side** where the faces given are the whole of an outline extruded along the pull: a boss, a pocket or a
  whole part (decision 88303). Give it every face of the outline; a part of one is refused as before.
- **`Draft` no longer gives a part that passes through itself** where a face is drafted in through a hole that isn't beside it: it's
  made right, or refused (kernel decision 88302).
- **A drafted outline keeps its top's and floor's tags**, and walls moved as one each keep their own (kernel decision 88306). A whole
  outline that can't be drafted says why.
- **Changed: the search for the greatest angle a refused `Draft` allows is limited by counted work**, not by two seconds, so the message is
  the same on a busy machine. Where the limit ends it, the message gives the angles it lies between (kernel decision 88307).
- **Fixed: a wall moved or drafted across the floor of a slot could leave part of the floor standing out of it**, with no warning
  (kernel decision 88309).
- **Moving or drafting faces past other features follows one rule** (kernel decision 88309): what the picked faces don't reach stays as
  it was (a post in a tray when the rim is lowered past its top); a slot or notch beside them goes where they pass its floor; a boss
  that stands out of them stays. Where a feature could go as well as stay, the call fails and says both readings.
- **`OffsetFaces` and `Draft` warn where the result is what was asked for and may not be what was meant** (kernel decision 88309):
  `offset.through-wall` where a face goes right through its own wall and opens the pocket behind it, `offset.cut-level` where the
  faces go past the top of a rib or step that wasn't picked and cut it level. `Draft` also warns with `offset.left-hanging` where a
  face goes in past a step or pad that wasn't picked and leaves it hanging out past the face (kernel decision 88302); pick its
  faces too, or draft less far. And with `offset.face-gone` where the faces beside a drafted one now run over the whole of it.
- **A cone's `Draft` about a neutral plane beyond the cone's apex is refused** (`modeling.draft-failed`; kernel decision 88302): take a
  plane that crosses the cone on the face's own side of the apex.
- **`Draft` of a round side past its point is refused** (`modeling.draft-failed`; kernel decision 88302): a slim pin drafted so far that it
  comes to a point before its end came as two cones touching at the point, with no warning, in 0.13.1 too.
- **`Draft` of all the pieces of a split round face is built** (kernel decision 88309): a rod's or a tube's side divided by `SplitFaces`,
  every piece drafted together, was refused (`modeling.draft-failed`). The pieces are now drafted as one face: the part is the same as
  the whole face drafted, and the split is gone. To keep the pieces, draft first and split after. All the pieces of a flat face together
  are refused as before.
