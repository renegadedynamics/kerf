- **Fixed: an offset, shell or thickening many times too thick could pass the size check** (decision 95801):
  `OffsetVolumes.Check` now refuses a result whose added or removed material (a wall's whole volume) is more than the
  distance times the area of the faces bounding it, and, from a solid, a result with faces in no solid of it. A
  joined loft hollowed outwards by 0.3, whose invalid shell ShapeFix "repaired" into a solid of 7891 with a shell beside
  it (the wall is 849.6), was returned as the shell; now it fails. Thickenings get the same volume bound. Each check
  integrates one more area (two for an offset).
