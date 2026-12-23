### Fixed

- **Fixed: a cut ball could come back from STEP as a different solid, with no warning** (kernel decisions 83701 to 83703).
  A sphere with a corner, a box, a hole or another sphere cut out of it came back as the rest of the sphere in about half
  of all orientations. Some cuts in stretched spheres, and in parts turned from a spline that meets its axis, did so in
  every orientation. Files from other systems that hold only 3D curves could be read wrong in the same way. The files Kerf
  wrote were right: read them again.
