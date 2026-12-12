- **Where an edge meets a face** (decision 89607): `ReferencePoints.Intersections(edge, face, options)` gives every
  crossing, touch and stretch within `Constants.Tolerance` with its extent (the kernel's certified `edge.FindMeetings`,
  decisions 89601 to 89606), and `ReferencePoints.Intersection(edge, face)` the one crossing's or touch's point, else
  `modeling.intersection-count` (values `crossings`, `touches`, `stretches`). Options that leave `Tolerance` unset take `Constants.Tolerance`.
