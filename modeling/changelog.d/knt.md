### Changed

- **Fixed: an edge's stated tolerance could be under its real distance from its faces, with no warning, where its curve
  or a face's surface is a spline of degree 5 or more with many spans** (kernel decisions 83401, 83402). A narrow bump
  was passed by; every span is now looked at. Fillets on such splines read their edges' bends on every span
  too. Splines of degree 4 and less are unchanged.
- **Fixed: `Loft` could give a wall and a volume that are wrong, or an extra face, with no warning, between sections with
  such a spline cut on one and whole on the other** (kernel decision 83403).
