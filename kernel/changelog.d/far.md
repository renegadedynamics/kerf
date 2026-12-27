### Fixed: parts far from the origin (lane FAR)

- **Fixed: Booleans of parts placed 100 m and more from the origin made shapes that wouldn't mesh**
  (`mesh.faces-refused`; decision 83011). About half of those tried with curved faces were refused.
- **Fixed: principal moments of a part drawn far off were wrong, without a word** (decision 83013), from 1 km for a part
  of 30 mm and from 100 m for one of 1 mm, by up to 67%. They are now worked out about the middle of the part. Moments and
  centres near the origin can move in their last digits (a compound's by up to 1.6e-6 of their size, which is as closely as
  they are integrated); lengths, areas and volumes don't.
- **Fixed: `Bounds` was too large for some curved faces far off**, by up to 7 mm at 100 km (decision 83015). The box is
  worked out near the origin and moved back. A box further off than 32 times its size is rounded outward by its last digits,
  so that it is never short of the shape; a nearer one is as before.
- **Fixed: `Validate` and `IsValid` called some sound parts placed 1 km and more from the origin invalid** (decision 83014; 38 of 576 tried). A shape is now
  checked without its own placement, which can't make it wrong.
- **New warning `exchange.precision-lost`** (`ExchangeDiagnostics.PrecisionLost`; decision 83017): STL, 3MF
  and glTF hold points in seven digits. Where that moves a mesh's points by more than its deflection, the writer says so,
  and how far: for a part far from the origin, and for one whose pieces are far apart. The file is written as before.
- **glTF: a part further from its own origin than 256 times its size keeps its shape** (decision 83018). It is written
  about a point near it, its node's matrix holding the distance; and a part whose solids are too far apart for its deflection
  has a node for each. Files of other parts are the same to the byte.
- **STEP: coordinates of 100,000 and more are written with every digit they need** (decision 83019), where 13 were written. A
  cylinder drawn at 10 km or a ring at 100 km came back not valid, and parts came back microns off. Files of parts with
  such coordinates are a little longer.
- **Fixed: calls that left a shape's placement out** (decision 83012): taking a 2D fillet or chamfer off a placed face,
  removing a wire's loop on a placed face, normals made to agree across edges on a placed mesh, points scattered over a face
  whose surface has its own placement, and the triangles written beside a STEP file's faces.
