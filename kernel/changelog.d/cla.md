### Fixed: a part of a sphere read from STEP as the rest of the sphere (lane CLA)

- **Fixed: a face on a sphere whose boundary passes both poles could be read from a STEP file as the rest of the
  sphere**, valid and with no diagnostic (decision 78001). It happened where the boundary doesn't run along the sphere's
  own seam twice and has several edges between the poles. Three files of OCCT's corpus had it: a hollow half ball of
  volume 23,631 was read as 881,147, and points well outside it classified as inside. Of 356 STEP files compared
  before and after with `Step.Read`, only those three read differently; read into a document, `trj4_s1-ai-214.stp` now
  has its 8 solids where it had 10. Read a STEP file again if a part made of spheres came in too large.
