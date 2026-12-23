### Fixed

- **`DistanceTo` a part is 0 for what is inside it** (issue 146, kernel decision 82451). A cylinder of radius 4 inside a `Part` of
  radius 30 was 26 away, the distance to the part's skin, though 0 from `Solids()[0]`. **Such results change**, with those of
  `Distances`, `DistanceToWithClosestPoints`, `ClosestPoints` (the point inside, for both) and `OrderByDistanceTo`. A vertex inside a part is what the two have in common
  (`vertex & part`), where it was nothing. For the distance to the skin, measure to the part's faces.
