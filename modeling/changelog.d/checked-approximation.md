- **Replacing offset curves with B-splines fails with the kernel's `geometry.conversion-inexact`** where the
  approximation can't reach the tolerance, rather than a plain `InvalidOperationException` (`Offset2D` with `asBSpline`,
  the 2D offset operations, a taper's loft).
