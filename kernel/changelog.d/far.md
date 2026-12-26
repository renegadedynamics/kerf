### Fixed: parts far from the origin (lane FAR)

- **Fixed: Booleans of parts placed 100 m and more from the origin made shapes that wouldn't mesh**
  (`mesh.faces-refused`; decision 83011). About half of those tried with curved faces were refused.
- **Fixed: principal moments of a part drawn far off were wrong, without a word** (decision 83013), from 1 km for a part
  of 30 mm and from 100 m for one of 1 mm, by up to 67%. They are now worked out about the middle of the part. Moments,
  centres and `OrientedBounds` can move in their last digits, and a round part's `OrientedBounds` can come out turned about
  its axis; lengths, areas and volumes don't move.
- **Fixed: `Bounds` was too large for some curved faces far off**, by up to 7 mm at 100 km (decision 83015). The box is
  worked out near the origin and moved back rounding outward. A part closer than 1,024 times its size is bounded as before.
- **Fixed: `Validate` and `IsValid` called some sound parts placed 1 km and more from the origin invalid** (decision 83014; 38 of 576 tried). A shape is now
  checked without its own placement, which can't make it wrong.
- **New warning `exchange.precision-lost`** (`ExchangeDiagnostics.PrecisionLost`; decision 83017): STL and 3MF hold points
  in seven digits. Where that moves a mesh's points by more than its deflection, or leaves triangles flat or turned over,
  the writer says so, how far and how many. The file is written as before.
- **glTF: a part further from its own origin than 256 times its size keeps its shape** (decision 83018). It is written
  about a point near it, its node's matrix holding the distance. Files of nearer parts are the same to the byte.
- **STEP: coordinates of 100,000 and more are written with every digit they need** (decision 83019), where 13 were written. A
  cylinder drawn at 10 km or a ring at 100 km came back not valid, and parts came back microns off. Files of parts with
  such coordinates are a little longer.
- **Fixed: calls that left a shape's placement out** (decision 83012): taking a 2D fillet or chamfer off a placed face,
  removing a wire's loop on a placed face, normals made to agree across edges on a placed mesh, points scattered over a face
  whose surface has its own placement, and the triangles written beside a STEP file's faces.
