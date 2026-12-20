### Faster: consistently weighted rational Gordon networks keep their skins' degree (lane NHS)

- **`Surfaces.Gordon` (and Kerf.Modeling's `NetworkSurface`) builds a network with a rational family whose weights are
  consistent where the curves cross (arcs of one kind: tori, spheres, cylinders of arcs and lines, rational profiles
  with matching weights) at its skins' degree, summed in homogeneous coordinates, instead of three times it** (decision
  98001; the owner's ruling of 19 Dec). Each curve's weights are scaled by a constant of its own, which leaves the curve
  as it is, so the two families meet in 4D. A torus patch of quarter arcs went from degree 9 x 9, 10 x 10 poles, to
  3 x 3, 4 x 4; a half torus of two-span arcs 33 x 19 to 9 x 7; a closed vase of circles and cubic guides 50 x 10 to
  14 x 4. The same surface, exact as before and with less rounding (within 2.4e-15 of the network's size,
  independently measured, against up to 4.8e-14 summed in 3D). A network of rational quadratics and quartics with matched weights that was refused
  (`RationalConstructionFailed`) now builds, and so do native's degree-9 networks of rational lines, which overflowed at
  degree 27. Where the homogeneous sum's weights aren't all positive, the network is built as before. Networks needing a
  lift (decision 96101) and polynomial networks are unchanged. An intended difference from native OCCT; none of the 380
  recorded native networks is of this kind, so none of their results changes.
