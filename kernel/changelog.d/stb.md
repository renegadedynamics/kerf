### Fixed: a cut ball read back wrong from STEP (lane STB)

- **A ball with a corner, a box, a hole or another ball cut out of it could come back from STEP as the rest of the
  sphere**, valid and with no diagnostic: 1,696.5 for 791.7 (decisions 83701 and 83702). It happened in about half of all
  orientations, and to any sphere face whose boundary runs through a pole along the seam. The files Kerf wrote were right:
  read again, they give the right part. OCCT 8.0.1 has the same code.
