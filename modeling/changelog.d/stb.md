### Fixed

- **Fixed: a cut ball could come back from STEP as a different solid, with no warning** (kernel decisions 83701 and
  83702). A sphere with a corner, a box, a hole or another sphere cut out of it came back as the rest of the sphere in about
  half of all orientations. The files were right: read them again.
