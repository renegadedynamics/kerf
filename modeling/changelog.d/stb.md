### Fixed

- **Fixed: a cut ball could come back from STEP as a different solid, with no warning** (kernel decisions 83701 to
  83704). A sphere with a corner, a box, a hole or another sphere cut out of it came back as the rest of the sphere in
  about half of all orientations. Some cuts in stretched spheres, and in parts turned from a spline that meets its
  axis, did so in every orientation, and so did holes in such parts away from the seam. Files from other systems that
  hold only 3D curves could be read wrong in the same way. The files Kerf wrote were right: read them again. **Still
  open:** files from other systems in which a closed surface has no seam edge can be read wrong, mostly stretched
  spheres and turned parts; so can a few cuts in wedges of a ball and parts turned through less than a full turn,
  where the file lacks 2D curves; a hole that touches the seam at a single point can read as not valid, its volume
  right; a very small part cut along its seam can read as not valid with a wrong volume (0.0140 for 0.0169); and a spline
  surface from another system whose ends miss each other by 1E-7 to 1E-3 can, with a hole in it, be read as the inside
  of the hole.
