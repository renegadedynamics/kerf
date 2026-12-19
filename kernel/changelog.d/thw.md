- **Fixed: a wall half as thick as asked could pass an offset's checks** (decision 96401): a plate 10 by 10 by 1 hollowed
  outwards by 1 with its top open passed with the wall made by 0.5 (78.90 where the wall is 176.65), with only the
  warning `offset.unverified`. A round-joined offset or wall must now hold at least its distance times the area of its
  planar faces that distance from the input (`kerf.invalid-result` otherwise); a wall made outwards is tried near a
  planar opening, which cuts it off only at the opening's plane (it skipped every point within the distance of the
  opening's box); and faces of a wall none of whose points could be tried for being within reach of an opening (any opening) are named in
  `offset.unverified`. Not bounded: mitred joins, walls with an opening that isn't planar, and results with no planar
  face. Each check integrates the result's planar faces' areas (and a wall's volume) to 1e-3.
