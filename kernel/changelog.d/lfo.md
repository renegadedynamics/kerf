### Fixed: face moves and drafts refused where the solid gains or loses a face, edge or corner (lane LFO)

- **Fixed: `OffsetFaces` refused a face moved past a notch or a hole beside it**, a face that touches another in its plane at one
  corner, one piece of a split face, and a top beside a boss that hangs over a splined side (decision 88301). What the face passes
  through is now added or taken away. A move that would leave a pit, a fin or a ledge standing on its own is refused (decision 88304). What these
  ways may do is limited by counted work, the same on any machine, and a refusal says so where that stopped it (decision 88307).
- **Fixed: `Draft` failed where the drafted face goes past where its neighbours meet**, past a hole near its rim, or in under what
  stands on its rim (decision 88302). Where neither way makes it, the error says what stopped each.
- **Fixed: `Draft` gave a solid that passed through itself, and nothing said**, where a face is drafted in through a hole that isn't
  beside it. It's now made right, or refused with the faces that meet (decision 88302).
- **Fixed: `OffsetFaces` could lose the last nick of a hole or notch a round side moves in past** (decision 88301).
- **`Draft` of a compound is refused where a solid of it would pass through itself, and of a shell warns `feature.unverified`** where it
  may (decision 88305). `Draft` gives the same warning where it can't settle whether a solid it made passes through itself (decision 88302).
- **Fixed: `OffsetFaces` and `Draft` could leave part of a slot's or groove's floor standing out of the moved wall**, or a pit in a wall
  moved out across a rib's top, where the floor bulges, or slopes two ways. The solid was valid and nothing was said. It's now
  made right, or refused (decision 88308).
