### Fixed: points by an offset wall that classified on the wrong side of a solid (lane CLV)

- **Fixed: a point near the edge of a hollow's inner wall could classify on the wrong side, with no diagnostic**, where the wall is an offset surface
  (of a revolved or extruded curve, or of a B-spline surface). The line
  that decides it could miss its crossing with the wall, and since decision 78002 a second line could agree by running along the first. Such crossings are now proved
  (decisions 98101 and 98103), a line along one already asked no longer counts (98102), and where no line can be proved, three or more that agree decide, else the point is undecided (98104).
