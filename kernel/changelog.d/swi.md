### Fixed: crossings at a closed edge's start, and offset surfaces' derivatives (lane SWI)

- **`Edge.FindMeetings` gave a crossing at a closed edge's own start half-way round the edge**, off the face (decision
  82803). It is now where the edge crosses.
- **`OffsetSurface.Derivative` with more orders in u than in v left out part or all of the offset** (decision 82805),
  through the surface and its adaptor. `Derivatives` and `Evaluate` were right and haven't changed.
