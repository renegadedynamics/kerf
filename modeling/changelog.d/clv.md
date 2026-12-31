### Fixed: points by an offset wall that classified on the wrong side of a solid (lane CLV)

- **Fixed: `IsInside` and `ClassifyPoint` could give the wrong side, with no diagnostic, near the edge of a hollow's inner wall** where the wall is the offset of a revolved or extruded
  curve or of a B-spline surface (a hollowed vase or loft, a thickened sheet; kernel decisions 198101 to 98105).
