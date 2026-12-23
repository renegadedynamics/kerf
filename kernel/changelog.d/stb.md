### Fixed: a cut ball read back wrong from STEP (lane STB)

- **A ball with a corner, a box, a hole or another ball cut out of it could come back from STEP as the rest of the
  sphere**, valid and with no diagnostic: 1,696.5 for 791.7, in about half of all orientations (decisions 83701 to 83704).
  So could any face of a sphere, a turned surface or a closed spline surface whose boundary runs through a pole along the
  seam, and such faces in files from other systems that hold only 3D curves. The files Kerf wrote were right: read again,
  they give the right part. OCCT 8.0.1 has the same code.
- **A hole that doesn't touch the seam, in a part turned from a spline or in a stretched sphere, came back from STEP as
  the solid inside the hole**: 2.1 for 631.0, valid and with no diagnostic (decision 83704). Kerf's own files gave it.
- **Known limits.** Files from other systems in which a closed surface has no seam edge can still be read wrong,
  mostly on turned and closed spline surfaces, some with no diagnostic. So can a few cuts in a ball's wedge or a part
  turned through less than a full turn, where a file holds 3D curves only or 2D ones for some of its edges (6 of 701
  random cuts, each wrong before too). A part with a hole that touches the seam at a single point, or whose file has
  2D curves for only some of its edges, can come back with the right volume but `IsValid` false.
