- **Breaking: `Kerf.Engine.Foundation.Transient` is internal, and the geometry's two roots, `Geometry3D` and
  `Geometry2D`, derive from `object`** (decisions 55004 and 68001; this replaces the rename table's bare "internal" row
  for it). A caller that held geometry as a `Transient` holds it as a `Geometry3D` (curves and surfaces in space) or a
  `Geometry2D` (curves in a surface's parameter plane), or as `object` where it mixes the two. `Transient` had no public
  members, so nothing else changes. No common public base of 2D and 3D geometry is added.
- Freezing geometry (as it is attached to a shape, or shared) no longer allocates when the geometry is already frozen:
  a box of 10 x 20 x 30 filleted on all edges allocates 71,168 bytes (1.4%) less; results are identical.
