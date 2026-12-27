### Fixed: face moves and drafts refused where the solid gains or loses a face, edge or corner (lane LFO)

- **Fixed: `OffsetFaces` refused a face moved past a notch or a hole beside it**, a face that touches another in its plane at one
  corner, one piece of a split face, and a top beside a boss that hangs over a splined side (decision 88301). What the face passes
  through is now added or taken away. A move that would leave a pit or a fin is refused, as before.
- **Fixed: `Draft` failed where the drafted face goes past where its neighbours meet**, past a hole near its rim, or in under what
  stands on its rim (decision 88302).
