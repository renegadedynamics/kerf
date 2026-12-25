### Fixed: Gordon surfaces were creased between their curves (lane NSF)

- **Fixed: `Surfaces.Gordon` left a crease along every inner curve** where curves cross the others at different fractions
  of their lengths (decision 84101; issues 151, 152). Every curve was met, but between them the surface's normal jumped: by
  0.112° on the guide's network of splines, 1.12° on a car's nose. An offset of such a face was refused
  (`offset.c0-geometry`), and a fillet beside it held to a smaller radius. Where the turn would be 0.003° or more the
  surface is now smooth, as exactly through its curves, at twice their degree (6 for cubics).
- **Results change, and there is no switch back:** such surfaces change between their curves: by up to 0.103 mm on a car's body 180 mm long, 0.089 mm on its nose, and 0.00075 mm on the guide's hull of 10 mm. They have more
  poles, so take longer to make and to mesh: 1.6 to 3.9 times the poles, 1.5 to 2.7 times
  as long to make.
- **Left creased, as before:** networks whose smooth surface would take over four times the poles, and closed ones.
- **Unchanged, to the bit:** networks creased by less than 0.003°, or not at all.
