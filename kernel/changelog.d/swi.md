### Fixed: crossings at a closed edge's start, and offset surfaces' derivatives (lane SWI)

- **`Edge.FindMeetings` gave a crossing at a closed edge's own start half-way round the edge**, off the face (decision
  82803). It is now where the edge crosses.
