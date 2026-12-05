- **Breaking: a loft whose consecutive sections are matched mirror-wise fails with `construction.loft-folds`, on every
  platform** (decision 5001). The loft matches each section's edges and starting point to the next one's; in a closed ring
  it can match a section to the next one turned over, so the surface between them turns inside out and crosses itself.
  A ruled ring of five hexagons was built and valid on Windows at 1,853 mm³ where its segments hold 9,266 (the Mac
  refused it, by the luck of its rounding), and so were ruled rings of five squares and four hexagons and smooth rings of
  three squares and three triangles. The check now reads the sections as matched, which no rounding decides. **What a
  caller does:** nothing new: the code was already the loft's; such rings now fail everywhere.
