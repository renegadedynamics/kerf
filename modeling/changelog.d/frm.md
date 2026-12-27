### Changed: operations on parts placed far from the origin (lane FRM)

- **Parts drawn near the origin and placed far from it are now worked on near it** (kernel decisions 87701 to 87706):
  `Add`, `Subtract`, `Intersect`, `Split`, `Clean`, `Offset`, `Hollow`, `OffsetFaces`, `Extrude`, `Revolve`, `Rib`, `Web`,
  `Chamfer` and `Fillet`, where the parts together are further than 1,024 times their size from the origin. Of
  980 operations tried on parts placed 100 m to 100 km off, 9 were refused and 160 gave another count of edges or faces, or a
  vertex elsewhere, than the same operation near the origin, nearly all of them edges left in two (their volumes were
  right); now none is refused and 2 differ, by vertices on an edge.
  Faces and edges left alone are the same ones, and tags, history, warnings and assurance are as they were; points in
  messages are the world's. Nothing changes nearer the origin, nor for a part whose own geometry was drawn far off.
- **Upgrade note: the result of such an operation carries a placement**, where its new faces used to be drawn in the world's
  coordinates. `Shape.Placement`, and the placement of a face or edge, may be other than the identity, and a face's surface is
  then in the shape's own frame. Code that reads a surface or curve and takes its coordinates to be the world's has to apply
  the placement, as it already has to for any moved part. Points, bounds, normals, meshes and exports are the world's, as ever.
