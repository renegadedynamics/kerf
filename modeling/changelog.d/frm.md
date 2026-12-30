### Changed: operations on parts placed far from the origin (lane FRM)

- **Parts drawn near the origin and placed far from it are now worked on near it** (kernel decisions 87701 to 87706):
  `Add`, `Subtract`, `Intersect`, `Split`, `Clean`, `Offset`, `Hollow`, `OffsetFaces`, `Extrude`, `Revolve`, `Rib`, `Web`,
  `Chamfer` and `Fillet` (each edge's own radius and radius laws included), where the parts together are further than 1,024 times their size from the origin. Of
  980 operations tried on parts placed 100 m to 100 km off, 9 were refused and 160 gave another count of edges or faces, or a
  vertex elsewhere, than the same operation near the origin, nearly all of them edges left in two (their volumes were
  right); now none of the 980 is refused and 2 differ, by vertices on an edge. What is refused near the origin is refused far off too (a 3D chamfer may not be: decision 95856),
  and parts just nearer than that (40 mm across at 2 km, say) work as before, edges left in two included.
  Faces and edges left alone are the same ones, and tags, history, warnings and assurance are as they were; points in
  messages are the world's. Nothing changes nearer the origin, nor for a part whose own geometry was drawn far off.
- **A result's placement is as before**: `Placement`, `Position`, scaling, turning and placing again give what they gave, for the
  result and for its solids, faces, edges and vertices (kernel decision 87707).
- **Upgrade note:** `edge.TryGetLocalCurve` gives a curve and the placement that takes it to where the edge is. Of an edge made far off
  that placement may now be other than the identity, so code that left it out has to apply it. `TryGetCurve`, `TryGetSurface` and
  `ToSurface` give the world's coordinates, as ever: apply nothing to them.
