- **An edge's or face's distance to an edge or face is searched to the end where OCCT samples it** (decisions 10701 to
  10707). OCCT's extrema refine only the nearest pair of a 20 by 20 grid on each face, so a ball touching an ordinary
  revolved spline was given 0.12 apart and a gap of 0.05 as 0.17, without a word, solid to solid as fit checks ask.
  Edge–edge, edge–face and face–face pairs with a spline (B-spline, Bézier, their sweeps, offsets) are now searched over
  both shapes' parameters with bounds from their poles; a sphere, a plane and two sweeps along one direction (a peg in
  its offset hole) are searched in fewer. Two analytic shapes (planes, cylinders, cones, spheres, tori, lines, conics)
  are left to OCCT, unproved. A pair is proved to within the deflection or a thousandth of the distance; where it can't
  be, the result carries `measurement.distance-unproven` with `found` and `lower`, as a point's does. Swarf's ordinary
  fits cost the same; hard rational faces up to 4 times the time, measured in decision 10706.
- A periodic B-spline face, or a sweep of a periodic spline, is now searched in a point's distance too (decision 10701),
  where its distance warned it couldn't be.
