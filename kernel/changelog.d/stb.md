### Fixed: a cut ball read back wrong from STEP (lane STB)

- **A ball with a corner, a box, a hole or another ball cut out of it could come back from STEP as the rest of the
  sphere**, valid and with no diagnostic: 1,696.5 for 791.7, in about half of all orientations (decisions 83701 to 83703).
  So could any face of a sphere, a turned surface or a closed spline surface whose boundary runs through a pole along the
  seam, and such faces in files from other systems that hold only 3D curves. The files Kerf wrote were right: read again,
  they give the right part. OCCT 8.0.1 has the same code.
