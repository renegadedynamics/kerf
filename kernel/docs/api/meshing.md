# API review: meshing

*Unit 10D, draft. Namespace `Kerf.Meshing`, in ModelingAlgorithms (the mesh types) and Foundation's Poly as engine.
Engine: `Kerf.Engine.Meshing` (BRepMesh, IMeshData, IMeshTools, BRepMeshData, DelaBella, Poly).*

## Main types

New: `Mesher`, `MeshOptions`, `ShapeMesh`, `FaceMesh`, `EdgePolyline`, `Triangle`, `TriangleMesh`.

```csharp
public static class Mesher   // extension member: shape.Mesh(options)
{
    public static Result<ShapeMesh> Mesh(Shape shape, MeshOptions? options = null,
                                         IProgress<double>? progress = null, CancellationToken cancellationToken = default);
}

public sealed record MeshOptions
{
    public static MeshOptions Default { get; } = new();
    public double? LinearDeflection { get; init; }              // null: the caller's default (the kernel's 0.001)
    public double? AngularDeflection { get; init; }             // radians; null: the caller's default (the kernel's 0.5)
    public bool IsRelative { get; init; }                       // deflection relative to each edge's size
    public bool Parallel { get; init; } = true;
    public double MinSize { get; init; }
    public long MaxTriangles { get; init; } = 10_000_000;     // more fails with mesh.too-large
    public bool InternalVertices { get; init; } = true;
}

/// <summary>A shape's mesh in flat buffers: what viewers and exporters read.</summary>
public sealed class ShapeMesh
{
    public Shape Shape { get; }
    // every face's nodes, normals and triangles, concatenated; triangles index the whole buffer, 0-based
    public ReadOnlyMemory<float> Positions { get; }             // x, y, z per node
    public ReadOnlyMemory<float> Normals { get; }
    public ReadOnlyMemory<int> Triangles { get; }               // three indices per triangle
    public ReadOnlyMemory<float> EdgePoints { get; }            // every edge's polyline, x, y, z per point
    public ReadOnlyMemory<float> Points { get; }                // the points the nodes are, each once (decision 2704)
    public ReadOnlyMemory<int> NodePoints { get; }              // each node's point
    public int PointCount { get; }
    public Point3D[] GetPoints();                               // the points in double precision
    public Triangle[] GetPointTriangles();                      // every face's triangles on the points, closed
    public IReadOnlyList<FaceMesh> Faces { get; }               // one per unique face, in Shape.Faces() order
    public IReadOnlyList<EdgePolyline> Edges { get; }           // one per unique edge
    public int NodeCount { get; }  public int TriangleCount { get; }
}

public readonly struct FaceMesh                                  // a view into the shape mesh, and the exact data
{
    public Face Face { get; }
    public ReadOnlyMemory<float> Positions { get; }  public ReadOnlyMemory<float> Normals { get; }
    public ReadOnlyMemory<int> Triangles { get; }               // indices local to this face, 0-based
    public int TriangleCount { get; }
    public ReadOnlySpan<Point3D> Nodes { get; }                 // double precision, the face's placement applied
    public ReadOnlySpan<Point2D> UVNodes { get; }               // empty for a face without a surface
    public double Deflection { get; }
}

public readonly struct EdgePolyline { public Edge Edge { get; } public ReadOnlyMemory<float> Points { get; } public int PointCount { get; } }
public readonly record struct Triangle(int A, int B, int C);   // 0-based
```

- **Meshing doesn't change the shape** (question 59). OCCT's `BRepMesh_IncrementalMesh` stores triangulations in the
  faces it meshes, so the modelling layer meshes a copy today; `Mesh` returns the mesh beside the shape instead. The
  engine meshes inside the operation's working overlay (plan 2.4) and reads the triangulations out.
- **Stored meshes** (an STL's triangles, a 3MF's, a mesh a caller made) are `TriangleMesh`es (below), and a face holding
  one is `TriangleMesh.ToFace()`, replacing the modelling layer's `UnsafeAccessor` to
  `BRep_Builder.MakeFace(face, triangulation)`.
- The flat buffers are the ones `MeshExtraction`/`MeshBuffers` build today for build123d.NET and Bento's viewer;
  `ShapeModels.Part` in Bento reads `Positions`, `Normals`, `Triangles` per face and `Points` per edge exactly so.

## Points shared by topology, and the placement applied last (decision 2704)

A vertex of the shape is one point of its mesh, and so is each node along an edge, whichever faces meet there: each
face's node of it holds the same numbers (`Positions`, `FaceMesh.ToNodeArray`), and is the same entry of `Points`
(`NodePointIndices`). So the mesh of a closed solid is closed whether it is read by indices (`ToPointTriangleArray`, which leaves
out the triangles of no area at a pole or apex) or by values, as a slicer reads an STL. Nothing is joined by distance.

A shape whose own placement is rigid (turns, moves and mirrors) is meshed as drawn, and each point is then placed once,
in double precision: a shape moved or turned by any steps meshes as its as-drawn mesh, moved, the same triangles on the
same points. A placement with a scale is meshed placed, as the deflection is a distance in the placed shape's units.

Before 0.10 each face's nodes were worked out through its own placement composed with the shape's, and faces with
placements of their own (a Join of parts moved before it) rounded a point apart by about 1e-15 once the shape was turned:
the mesh, and every file written from it, was open along those edges (Swarf's request 47).

## Triangles on points: `TriangleMesh` (decision 2812)

```csharp
public sealed class TriangleMesh
{
    public TriangleMesh(ReadOnlySpan<double> positions, ReadOnlySpan<int> corners);   // x, y, z a point; three point indices a triangle, from 0
    public static Result<TriangleMesh> Make(ReadOnlySpan<double> positions, ReadOnlySpan<int> corners);   // for a file's data: drops and says, never throws
    public ReadOnlyMemory<double> Positions { get; }
    public ReadOnlyMemory<int> Corners { get; }
    public int PointCount { get; }
    public int TriangleCount { get; }
    public Point3D GetPoint(int index);
    public Face ToFace();                                        // a face holding the triangles, no surface
}

public TriangleMesh? ShapeMesh.ToTriangleMesh();                  // GetPoints and GetPointTriangles; null for no triangles
```

What a mesh file holds: points in double precision and triangles on them, wound counter-clockwise seen from outside,
kept as given and in the order given (points aren't merged, moved or rounded; a point no triangle uses stays). It is
what `Stl.Read` gives, what a `ModelNode`'s mesh part holds and what every writer writes as it is, so an imported mesh
is written back exactly, and a caller holding a mesh of its own (Swarf's 3MF reader) makes one from its numbers without
an STL in memory (Swarf's request 48). `ToFace` makes OCCT's mesh-only face of it, as build123d's `import_stl` gives;
meshing that face gives its triangles back, on its points, in its order.

A triangle has three different corners: one with two corners at one point has no area and no file format can hold it
(3MF forbids it), so the constructor refuses it, naming the triangle, as it refuses an index out of range, a buffer
whose length isn't a multiple of three, no triangle, or a coordinate that isn't finite (`ArgumentException`: a caller's
mistake, not data to expect). Three corners in a line are kept. Data that may be wrong, a file's, goes through
`TriangleMesh.Make` (decision 2816), a `Result`: a triangle with a repeated index or two corners of equal numbers is
left out with `exchange.triangles-dropped`, and a coordinate that isn't finite (`exchange.not-finite`), one past 1e9
(`exchange.out-of-range`) or a corner that isn't a point's (`exchange.malformed`) fails, with the readers' codes. The mesh never changes and is compared by reference.

**Why two types.** A `ShapeMesh` is a shape's mesh: per-face nodes, normals and surface parameters, edge polylines, the
faces and edges themselves, and the options it was meshed with. A mesh read from a file has none of these, and a
`ShapeMesh` holding one (before 0.10, `Stl.Read`'s) had a null `Shape`, default options and faces that weren't faces: a
value disagreeing with itself. So a file's mesh is a `TriangleMesh`, and a shape's mesh converts to one
(`ToTriangleMesh`), the triangles every writer wrote of it already; the other way is `Mesher.Mesh(mesh.ToFace())`.

## A closed mesh as a solid, and its measures (decisions 2802 to 2807)

```csharp
public Result<Shape> ToSolid(MeshSolidOptions? options = null, CancellationToken cancellationToken = default);
public double PlanarTolerance { get; }                          // 2^-22 of its size, at least 1e-7 (an STL's: of its largest coordinate)
public double Area { get; }                                     // the triangles', whatever else is true
public BoundingBox Bounds { get; }                              // the points' box, exactly
public Result<MassProperties> Measure(Dimension dimension, CancellationToken cancellationToken = default);
public static TriangleMesh? Of(Shape shape);                    // a shape of mesh-only faces' triangles, or null

public sealed record MeshSolidOptions { double? PlanarTolerance; long MemoryLimit = 1 GiB; }
```

`ToSolid` makes the solid the triangles bound (Swarf's request 38), for Kerf's own Booleans: a Boolean on the triangles
themselves would facet the B-rep tool (a hole cut by a cylinder would no longer be one), and a solid of flat faces is
exact for the triangles and works with everything else Kerf does. Points are one where their numbers are equal, and only
then. Its faces are flat: triangles merged where every corner is within `PlanarTolerance` of the face's plane (2^-22 of
the mesh's size; for an STL, whose corners are single precision, at least four such units at its largest coordinate; 0
merges nothing), each face's tolerance the furthest any of its corners is from its plane, said with
`mesh.faces-merged` where that is past 1e-7, its edges straight and shared
by the faces either side as the triangles share them, so nothing is sewn. Points aren't moved: each vertex's and edge's
tolerance holds how far it is off its faces' planes, so the solid is valid by Kerf's own check, which it is given before
it is returned, with its volume compared with the triangles'. Several pieces are several solids; a piece inside another
is its cavity.

Before anything is built the mesh is checked, exactly, every time: an edge of one triangle (`mesh.open`) or of more
than two, or a point whose triangles make two fans (`mesh.non-manifold`), triangles that can't all face one way
(`mesh.non-orientable`), a triangle of no area (`mesh.degenerate`) and triangles that cross or touch where they share no
edge (`mesh.self-intersecting`) are refused, as is a piece inside another facing the same way (`mesh.nested`: a cavity
or a second solid?); triangles wound against their neighbours (`mesh.flipped`) and pieces inside
out (`mesh.inside-out`) are turned round, with a warning. A solid that would take more than `MaxMemoryBytes` (about 2.1 KB
a face of one triangle; a gibibyte, about 500,000 faces, by default) is refused with `mesh.limit-exceeded`, saying the
estimate. What it costs, measured on a loaded machine: a sphere of 99,904 triangles (which don't merge) took 5 s to
build and 214 MB; Kerf's Boolean on it about 8 s, and the Boolean's check of its result, which classifies points
against every face, minutes: that check's classifier is being given an index of the faces (Swarf's request 38's
follow-up).

A shape holding a mesh beside other things (an STL in a compound beside a part, one compound down, or a mesh split over
several faces or glTF primitives) is read by one resolver, `MeshParts.Of(shape)` (decision 2808): every mesh-only face,
at any depth, gathered into one mesh of shells in a containment tree (decision 2811): within one face (one object)
shells are judged together; outward shells of different faces are separate solids whose volumes sum; an inward shell is
checked against everything it meets and is the cavity of the smallest shell holding it; a shell facing against its depth
is turned round, and one facing as its parent does within one object is `mesh.nested`; the rest of the shape beside
(decisions 2808 to 2811). Distances, point classification, a line's crossings, projection and the STEP writer take
each mesh as its solid too; BREP, STL, 3MF, glTF and OBJ keep its triangles. `TriangleMesh.MakeSolid` gives the solid
with what merging did (`MeshSolid`); `mesh.faces-merged` is a warning only past `MergeWarningThreshold` (0.001). Every measure
(`IntegrateArea`, `IntegrateVolume`, `MassProperties`, `Measure`, `CenterOfArea`), box (`BoundingBox` and
`CheckedBounds`, loose and optimal) and Boolean (`Fuse`, `Cut`, `Intersect`, `Section`: each operand's mesh made its
solid, its warnings on the result, or the operation failing with the mesh's own code) goes through it. `MeshParts.ToSolid`
gives such a shape with its mesh made a solid; `mesh.mixed-with-faces` is a shell or solid holding both kinds of face.

`Measure` gives the area, or the volume the triangles enclose, with centre and inertia, in closed form: exact for the
triangles, summed about their box's centre, its `MassProperties.EstimatedError` bounding the arithmetic's rounding. A volume
needs the same checks as `ToSolid` and carries the same codes: a mesh with a hole has no volume, and none is made up.
How far the triangles are from the part they were made of isn't in them: a sphere's mesh is inside the sphere by up to
its triangles' sagitta, which a caller who knows the part works out. A mesh-only face's measures (`IntegrateVolume`,
`IntegrateArea`, `MassProperties`, `Measure`, `BoundingBox`) are its triangles', placed as the face is; its mesh, checks
and solid are made once and kept with the face's data.

```csharp
TriangleMesh mesh = Stl.Read(stream).Value;
Result<MassProperties> volume = mesh.Measure(Dimension.Volume);    // 6000 for a 10 × 20 × 30 box
Result<Shape> solid = mesh.ToSolid();                               // 6 faces
Shape holed = solid.Value.Cut(Solid.Cylinder(2, 100, frame).Value).Value.Shape;
```

## What a mesh reports

`Mesh` fails with `mesh.failed` (no face could be meshed, or none holds a triangle of any area: the failure carries the
edges' polylines and names the faces),
`mesh.too-large` (past `MaxTriangles`) or `mesh.faces-refused` (the failure carries the other faces' mesh). It
succeeds with these warnings:

- `mesh.faces-not-meshed` (`MeshDiagnostics.FacesNotMeshed`): some faces aren't meshed, named (`Shapes`, and their places
  among the shape's faces in the message). A face counts as not meshed whether or not a step of the mesher said so
  (decision 2742): one it left without triangles in silence (the revolved offset of a cusp, whose grid gives no point),
  and one whose triangles all have no area though the face is wider than its deflection (its area more than the
  deflection asked times its length, the smaller of its mesh's extent and its box's diagonal). At a relative deflection
  the deflection asked is its share of the face's size, not the face's own deflection, which the mesher raises to its
  edges' tolerances (to about 2,000 on the corpus's `shading_170`, a part about 80 across). The rule compares the face's
  mean width with the deflection, not its greatest: a long arm thinner than the deflection with a small wide square at
  its end, meshed to a strip along the arm, passes. A face a step of the mesher failed that keeps triangles with area is
  named without a reason. A face of no area, or a sliver no wider than the deflection, meshed to triangles of
  no area is meshed as it is. A triangle has no area where its sides' cross product is under 1e-12 of its longest side
  squared: its corners lie on one line, or at one point.
- `mesh.deflection-exceeded` (`MeshDiagnostics.DeflectionExceeded`, decision 2071): some faces are, or may be, further from
  their surfaces than the deflection. Every face's mesh is bounded once it's made, whatever its surface (decisions 2860,
  2868, 2869): a plane's, a sphere's and a cylinder's triangles exactly, a cone's by a bound in closed form, any other
  surface's by its points' distances on a grid over each triangle (2 by 2, then 4, 8 and 16 with the points projected
  onto the surface where that's needed to decide, and a small triangle still undecided halved up to three times more) plus the linear interpolation's error from the surface's second
  derivatives. Those are bounded in closed form on a torus; from the poles on a B-spline or a Bézier, rational or not,
  and an extrusion or a revolution of a line or of such a curve (the patch under each box cut down to it); and on any
  other surface, an offset among them, sampled at the triangle's corners and middle and doubled, a bound that isn't
  proven, which the warning says. Spheres and tori are also measured as they're meshed and refined until they keep to
  it. Triangles that stray once a face is made are split until they don't, to four times as many at most, and
  only where that turns none over against the surface (decision
  84402). A face is made to twice its edges' largest tolerance where that is more than the deflection asked, and made again to the
  deflection asked where its mesh is past that. The nearer mesh is kept (decision 84401).
  What is left is named by the warning: `Shapes` holds the faces, the
  message gives how many, their indices in `ShapeMesh.Faces` (the first ten), the furthest one's bound in model units and
  as a share of its deflection (at a relative deflection, the one relative mode works out for that face) and the furthest
  point measured; the values `largest` (the bound), `measured` and `tolerance` carry them. A point's distance is said as
  it is known: exactly on a closed form; "at least" where its nearest point over the whole surface was searched for from
  the poles; as its distance from its foot where it couldn't be; and a point Newton's method found no foot for only as
  "at most". A face is said to be further only where a point is proven past its deflection; otherwise it "may be". The
  value `proven` says which without the words: 1 where a point is proven past the deflection (the mesh is off), 0 where
  only the bound couldn't confirm it within (it may be). Where the furthest face's edges are loose the message says
  "Its edges' tolerances raise the deflection it is made to, to X. The largest is Y". Where the edges themselves are off the surface by more than the deflection, no mesh that meets the face
  beside can be nearer: the message says "Its edges are up to X from its surface, and the mesh follows them", and the value
  `edges` holds X. Where the furthest point is further off than its edges account for, the message adds "That doesn't account
  for all of it: the mesher couldn't refine it further", or "It couldn't be confirmed within that either" where only the bound is.
  Where no edge is the cause it says "The mesher couldn't refine it further", or, where no point was measured past the
  deflection and only the bound is, that the mesher doesn't refine a mesh for its bound alone.
- `mesh.volume-short` (`MeshDiagnostics.VolumeShort`, decisions 3095 and 3096): a closed solid's mesh holds less than
  the solid by more than 5% of its volume. The deflection bounds how far the mesh is from the surface, not the volume it
  holds, and one taken from the box's diagonal can be coarse against a part's thin features: a ruled loft of ellipses
  5 × 0.5 over a ring of 100, meshed at 0.15, has every point within 0.90 of the deflection and holds 7.86% less (12.8% at
  Kerf.Modeling's default). Each closed solid's mesh volume, a sum over its triangles, is compared with the solid's, the
  one kept for it (decision 3020; a mirrored instance reads its home figure), or, where none is, measured to a relative
  1e-2 (each face confirmed, beside the mesher where it meshes in parallel) and not kept, or, where that figure's
  confirmed doubt leaves the verdict open, to the default and kept. Only forward and reversed faces count, in the
  mesh as in the solid's volume: an internal or external shell bounds nothing. The warning names the solid (`Shapes`, its place
  among the shape's solids where there are several), the shortfall as a percentage, the solid's and the mesh's volumes
  and the deflection, and suggests a finer one; its values are `shortfall` (a share), `volume` (the coarse figure where that decided, within about 1e-2), `mesh-volume`,
  `deflection`, `bound` and `solid`. `bound` is the mesh's area times each face's deflection, as a share of the solid's
  volume: about the most a mesh kept within its deflection can lose. A shortfall within it means the deflection is coarse
  for the solid's thickness; one past it, that the mesh is off its surface (the message says which). Ordinary parts and the
  gallery's models lose at most 1.4% at every default (the spring at Kerf.Modeling's), and at most 4.4% (a sphere)
  where the angle alone governs the mesh at any deflection; the 5% is set above both (decision 3096). Open shells, solids with a face not meshed, and solids whose volume can't be measured
  aren't compared. A mesh holding more than its solid (a part with holes, whose polygons are inside the circles) is only
  warned of by the next, past what its deflection allows. The writers that mesh (STL, glTF, 3MF, OBJ), `ToScene` and `Render` give
  it too, the writers naming the part. The mesh is the same with or without it.
- `mesh.volume-mismatch` (`MeshDiagnostics.VolumeMismatch`, provisional decision 88206): the same volumes are further apart, either
  way, than a mesh within its deflection could put them: by more than one and a half times the mesh's area times the deflection. The
  mesh is then off the solid's faces somewhere, or the solid itself is wrong (a face folded over, faces that pass through
  each other). It isn't said beside `mesh.volume-short` or `mesh.open` of the same solid. Its values are `volume`, `mesh-volume`,
  `deflection`, `bound` and `solid`.
- `mesh.open` (provisional, decision 84406): a closed solid's mesh is open: its faces' triangles leave a gap between two faces or a
  hole in one, though every face has some. Its values are `count`, how many sides have no other triangle beside, and `solid`.
  Another deflection may close it. The writers and `Triangulate` give it as they do the others. An open shell isn't warned of.

```csharp
Result<ShapeMesh> meshed = part.Mesh(new MeshOptions { LinearDeflection = 0.005, IsRelative = true });
foreach (Diagnostic d in meshed.Diagnostics.Where(d => d.Code == MeshDiagnostics.DeflectionExceeded))
    Console.WriteLine($"{d.Message} ({d.Shapes.Length} faces)");
```

The writers that mesh a model (`Gltf.Write`, `ThreeMf.Write`, `Obj.Write`, `Stl.Write`) give the same warning in their
results, one for each part with such faces, naming the part (`Face 2 of knob is …`); they mesh to a distance
(decision 2705), at which no face has been met that exceeds it. `Render` of a shape and `ModelNode.ToScene`
pass the mesh's warnings on.

## Examples

```csharp
ShapeMesh mesh = part.Mesh(new MeshOptions { LinearDeflection = 0.01, AngularDeflection = Angle.FromRadians(0.2) }).Value;
gpu.Upload(mesh.Positions.Span, mesh.Normals.Span, mesh.Triangles.Span);
```

```csharp
foreach (FaceMesh face in mesh.Faces)
    perFaceCounts.Add(face.TriangleCount);
```

```csharp
double meshArea = 0;
foreach (FaceMesh face in mesh.Faces) meshArea += Area(face.Nodes, face.Triangles.Span);
Debug.Assert(Math.Abs(meshArea - part.IntegrateArea()) < 1e-2 * part.IntegrateArea());   // plan 3.2's invariant
```

```csharp
var mesh = new TriangleMesh([0, 0, 0, 10, 0, 0, 0, 10, 0, 0, 0, 10], [0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3]);
Face face = mesh.ToFace();                        // a mesh-only face, as ImportStl returns
Stl.Write(mesh, stream);                          // the four triangles, as given
```

## From OCCT.NET

| Today | Kerf |
|---|---|
| `new BRepMesh_IncrementalMesh(copy, deflection, relative, angle, parallel)` | `Mesher.Mesh(shape, MeshOptions)` |
| `BRep_Tool.Triangulation(face, location)`, `Poly_Triangulation` (`NbNodes`, `Node(i)`, `Triangle(i)`, 1-based) | `FaceMesh` (`Nodes`, `Triangles`, 0-based) |
| `Poly_Triangle` (1-based) | `Triangle` (0-based) |
| `MeshExtraction.Extract`, `MeshBuffers` (`Kerf.Engine.Meshing`) | `ShapeMesh` |
| `BRep_Tool.Polygon3D`, `PolygonOnTriangulation` | `EdgePolyline` |
| `BRep_Builder.MakeFace(face, triangulation)` (an `UnsafeAccessor`) | `TriangleMesh.ToFace` |
| `IMeshTools_Parameters` | `MeshOptions` |

**Disappears:** `BRepMesh_DiscretRoot`, `IMeshTools_Context`, the mesher's plugin factory, `Poly_Connect` and
`Poly_CoherentTriangulation` from the public view.

## Open points

- `float` buffers suit viewers and file formats; `FaceMesh.Nodes` keeps `double` for analysis. If memory matters, the
  double nodes can be computed on demand rather than kept.
- One `ShapeMesh` per call: no cache on the shape. A cache keyed by `(TShape, MeshOptions)` could come later, measured.
