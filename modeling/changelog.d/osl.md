### New: `Hollow` and `Offset` open a flat face with rounded edges (lane OSL)

- **`Hollow` and `Offset` open a flat face whose edges are rounded, inwards** (GitHub issue 179; kernel decision 75003): a box, a slab
  or a pot with its top edges rounded, hollowed with the flat top open. 0.13.1 gave an error, and before that it came out shut in
  silence. Either `JoinKind` does. Where the wall is thinner than the round, or equal to it, the whole flat face is open and its walls go straight
  in from its edge; where it is thicker, a flat rim is left. Some that were refused are made.
- **Still an error:** a pad or a blind hole in such an opening, whose shell would come apart; a wall as thick as the round or thicker
  where the sides aren't square to the opening; a pocket in a side too near the opening; a face over a step; a hole from below
  that ends less than about twice the wall beneath the opening, which a box with sharp edges can have; and openings whose shared sharp edge isn't square or is broken by a notch.
- **Known, as with any `Offset` of a round:** where the wall is within about 3e-4 of the round's radius but not equal to it, the
  shell is right but its mesh can be unclosed, so an STL of it doesn't read back as a solid. Use a wall equal to the round.

### Fixed: `Offset` and `Hollow` could cover part of an opening (lane OSL)

- **Fixed: a thin wall put outside a part, its opening beside a rounded edge, could cover a strip of the opening**, valid and with no
  diagnostic (GitHub issue 232; kernel decisions 75004 and 75005). 0.13.1 gave these with `JoinKind.Arc` where 0.13.0 gave an error. Most are now
  made right, with either `JoinKind`; a wall that still covers part of an opening, or outwards runs on past it, is an error.

### Fixed: a wall twice a round's radius (lane OSL)

- **Fixed: `Hollow` and `Offset` outwards, with an opening and `JoinKind.Intersection`, could give a wrong solid where the wall was exactly twice the
  radius of a hollow round**, as at a boss's foot, valid and with no diagnostic (GitHub issue 238; kernel decision 75006). It is an error
  now; `JoinKind.Arc` makes the shell.
