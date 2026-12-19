### Fixed

- **`Surfaces.Gordon` no longer throws where a curve's conversion to a B-spline is kept past its tolerance** (an offset
  curve's, say; decision 95406): the conversion is the result's warning (`geometry.conversion-inexact`), as at every
  other member that returns a result. It threw `UnwatchedFitException`.
