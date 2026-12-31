### Fixed: points by an offset wall that classified on the wrong side of a solid (lane CLV)

- **Fixed: a point near the edge of a hollow's inner wall could classify on the wrong side, with no diagnostic**, where the wall is an offset surface
  (of a revolved or extruded curve, or of a B-spline surface). The line
  that decides it could miss its crossing with the wall, and since decision 78002 a second line could agree by running along the first. Such crossings are now proved
  where that is quick (decisions 198101 and 198103), and a line along one already asked no longer counts as a second (198102). Nor does a line decide that leaves the solid through the
  sliver a gap in a face's outline cuts off it (98105).
