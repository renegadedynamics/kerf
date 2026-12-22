### Changed

- **Fixed: an edge's stated tolerance could be under its real distance from its faces, with no warning, where its curve
  or a face's surface is a spline of degree 5 or more with many spans** (kernel decisions 83401, 83402). A narrow bump
  was passed by; every span is now looked at. Fillets on such splines read their edges' bends and lengths on every
  span too. Splines of degree 4 and less are unchanged.
