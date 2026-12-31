### Fixed: points that classified on the wrong side of a solid (lane CLA)

- **Fixed: a point could classify on the wrong side of a solid, with no diagnostic**, by a surface of revolution (kernel
  decision 3803), a loose edge (3804) or an edge just behind the point (3805). Booleans on such parts could be refused or wrong.
