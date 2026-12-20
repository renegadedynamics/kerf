### Added: the figure of an edge's distance from its faces, public (lane ASR)

- **`EdgeFigures.Of(edge, faces)`** gives a `Result<EdgeFigure>` (a fit that can't be kept is its failure, never thrown) (decision 98603): the largest distance between the edge's 3D
  curve and its curves on its faces as a `Figure`, `Proved` within the edge's tolerance by Taylor models where the
  curves and surfaces are modelled (decision 98301), `AtLeast` at a distance proved reached where the tolerance
  understates it (`IsUnderstated`), otherwise `Measured` on every knot span with every peak refined (decision 97001),
  with the reason it wasn't proved. Computed only when asked: it costs about the operation that made the edge.
  An edge with nothing to audit (degenerated, no 3D curve, no face with a surface) gives a figure that states nothing,
  with the reason: never counted as proved.
