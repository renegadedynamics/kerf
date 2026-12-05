- **Breaking: `Solid.MakeLoft`, `Shell.MakeLoft` and `Operations.Loft` of a ring whose sections the loft matches
  mirror-wise fail with `construction.loft-folds` on every platform** (kernel decision 5001), where on Windows a ruled
  ring of five hexagons came back valid with a fifth of its volume. A loft refused before is refused as before, with
  the same code: sections in one plane still fail `construction.no-volume`. **What a caller does:** as for any folded
  loft.
- **An approximation kept past its tolerance where the kernel had no operation watching fails with
  `geometry.conversion-inexact`** (kernel decision 5002), a `ModelingException`, where an `InvalidOperationException` from
  the kernel could have escaped.
