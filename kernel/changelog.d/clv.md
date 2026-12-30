### Fixed: points by an offset wall that classified on the wrong side of a solid (lane CLV)

- **Fixed: a point near the edge of a hollow's inner wall could classify on the wrong side, with no diagnostic**, where the wall is the offset of a revolved or extruded curve. The line
  that decides it could miss its crossing with the wall, and since decision 78002 a second line could agree by running along the first. Such crossings are now proved (decision 98101), and a
  line along one already asked no longer counts (decision 98102).
