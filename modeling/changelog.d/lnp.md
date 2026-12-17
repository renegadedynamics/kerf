- **Fixed: a loft that couldn't run into itself was refused as `modeling.loft-not-proved` where two sections' knots
  nearly coincide** (kernel decisions 92001 and 92002). The face across the sections takes both sections' knots, and
  where two lie a billionth apart it has a sliver of a span whose sides the fold proof's search could never part ("two
  parts of it come within 0.12 mm of each other"). Whether a loft had one was chance, so the refusal came and went with
  the spacing of a spline's points (a road surface's height profile, refused at 2, 3, 4, 5 and 16 mm, built at 8). The
  proof now shows the face one-to-one over the two parts together, and such lofts build, with every interpolation. A
  face of very many spans (eight sections of 161 points) can still spend the search's budget and be refused (decision
  92002). Faces that really run into themselves are refused as before.
- **Results change: were refused needlessly. Some lofts by `LoftPairing.ArcLengthThroughout` now build paired evenly**
  where they fell back to the loft as made, with `modeling.loft-pairing-approximate`'s `fell-back` (decision 92001): the
  same proof passes their evened faces, which were refused only because two of their patches lay too near to part (five
  ellipses turning a third of a turn: 6,034.32 mm³ as made, 6,017.20 paired evenly).
