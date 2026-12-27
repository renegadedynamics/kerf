# API review: construction

*Unit 10D, draft; unit 10L2 implemented it (README.md, section 11, has what differs and what is left). Namespace `Kerf.Construction`, in ModelingAlgorithms.*

## Main types

All new, over the engine's `BRepPrimAPI`, `BRepBuilderAPI`, `BRepOffsetAPI_MakePipeShell`/`ThruSections`/`MakeFilling`,
`BRepFill`, `BRepLib` and `BRepProj`:

- `Primitives`: `Box`, `Wedge`, `Cylinder`, `Cone`, `Sphere`, `Torus`, `HalfSpace`.
- `Sweeps`: `Extrude`, `Revolve`, `Sweep`, `Loft`, `Ruled`.
- `ShapeFactory`: edges, wires, faces, shells and solids from geometry, as static extension members on the shape types
  (`Edge.Line`, `Wire.FromEdges`, `Face.FromWire`), checked and connected, unlike Topology's raw `Create`.
- `ShapeTransforms`: `Transformed`, `Mirrored`, `Scaled` (copying geometry where a placement can't express it).
- `Projections`: wires projected onto shapes. `Surfaces`: `Fill` (plate surfaces through boundary curves, measured
  against what was asked: decision 3311), `Coons` (the Coons patch of two to four sides, its boundary exact: decision 3312)
  and `Folds` (a proof that a face's surface neither folds nor crosses itself, or where it does or couldn't be proved:
  decision 3624).
- Options: `BoxOptions`… where a primitive has more than its sizes, `ExtrudeOptions`, `RevolveOptions`, `SweepOptions`,
  `LoftOptions`, `FillOptions`; enums `Transition` (Transformed, RightCorner, RoundCorner), `SweepFrame` (Frenet,
  CorrectedFrenet, Fixed, Binormal, Auxiliary, and MinimalTwist, rotation-minimizing off a plane too, decision 3381).

```csharp
public static class Primitives
{
    // in extension(Solid) blocks: Solid.Box(…), Solid.Cylinder(…)
    public static Result<ShapeWithHistory<Solid>> Box(double dx, double dy, double dz, in Frame3D frame = default /* World */);
    public static Result<ShapeWithHistory<Solid>> Box(Point3D corner1, Point3D corner2);
    public static Result<ShapeWithHistory<Solid>> Cylinder(double radius, double height, in Frame3D frame = default, double angle = 2 * Math.PI);
    public static Result<ShapeWithHistory<Solid>> Cone(double radius1, double radius2, double height, in Frame3D frame = default, double angle = 2 * Math.PI);
    public static Result<ShapeWithHistory<Solid>> Sphere(double radius, in Frame3D frame = default, SphereOptions? options = null);  // angles
    public static Result<ShapeWithHistory<Solid>> Torus(double majorRadius, double minorRadius, in Frame3D frame = default, TorusOptions? options = null);   // part of the minor circle: a slice of the tube, not OCCT's solid under the arc
    public static Result<ShapeWithHistory<Solid>> Wedge(double dx, double dy, double dz, WedgeOptions options, in Frame3D frame = default);
    public static Result<Solid> HalfSpace(Face boundary, Point3D inside);
}

public static class Sweeps
{
    // extension(Shape profile): profile.Extrude(…), profile.Revolve(…)
    public static Result<ShapeWithHistory<Shape>> Extrude(Shape profile, Vector3D direction, ExtrudeOptions? options = null);
    public static Result<ShapeWithHistory<Shape>> Revolve(Shape profile, in Axis3D axis, Angle? angle = null, RevolveOptions? options = null);   // null: a full turn
    public static Result<ShapeWithHistory<Shape>> Sweep(Shape profile, Wire spine, SweepOptions? options = null,
                                             IProgress<double>? progress = null, CancellationToken cancellationToken = default);
    public static Result<ShapeWithHistory<Shape>> Sweep(IReadOnlyList<Shape> profiles, Wire spine, SweepOptions? options = null, …);
    public static Result<ShapeWithHistory<Shape>> Loft(IReadOnlyList<Shape> sections, LoftOptions? options = null, …);
    public static Result<ShapeWithHistory<Face>> Ruled(Edge first, Edge second);         // and (Wire, Wire) -> Shell: BRepFill.Face/Shell
}

public sealed record SweepOptions
{
    public bool MakeSolid { get; init; } = true;
    public Transition Transition { get; init; } = Transition.Transformed;
    public SweepFrame Frame { get; init; } = SweepFrame.CorrectedFrenet;
    public bool TryOtherFrames { get; init; } = true;           // on failure, Frenet then discrete, with a warning (SweptWithFrenet, SweptWithDiscrete)
    public Direction3D? Binormal { get; init; }                 // SweepFrame.Binormal
    public Shape? AuxiliarySpine { get; init; }                 // SweepFrame.Auxiliary
    public bool WithContact { get; init; }  public bool WithCorrection { get; init; }
    public double Tolerance { get; init; } = 1e-4;
}

public static class ShapeFactory   // static extension members
{
    // Vertex.At(Point3D)
    // Edge.Line(Point3D, Point3D), Edge.FromCurve(Curve3D, Interval? range = null), Edge.FromCurve(Curve2D, Surface, Interval?),
    // Edge.Circle(Circle3D), Edge.Arc(Circle3D | Ellipse3D, Angle, Angle, bool counterclockwise = true),
    //   Edge.Arc(Hyperbola3D | Parabola3D, double, double, bool counterclockwise = true)        -> Result<Edge>  (clockwise: the
    //                                     counterclockwise arc from the end to the start, reversed; decision 3045)
    // Ellipse3D.FromRadii(Frame3D, double xRadius, double yRadius)                                -> Ellipse3D     (either radius
    //                                     larger: the major axis the frame's Y where yRadius is; decision 3045)
    // Edge.FromCurves(Curve3D, Interval, Vertex, Vertex, IEnumerable<(Curve2D, Surface)>, double tolerance)
    //                                     -> Result<Edge>  (an edge faces on those surfaces share; curves-apart; decision 2927)
    // Edge.Degenerate(Vertex, Curve2D, Surface, Interval, double tolerance)
    //                                     -> Result<Edge>  (a point that is a line in a surface's parameters, a cone's apex; decision 2923)
    // Wire.FromEdges(IEnumerable<Edge>)                                                         -> Result<Wire>   (in the order given, each edge
    //                                     meeting the wire so far; one that doesn't fails it, construction.wire-not-connected naming
    //                                     the edge by its index, value `edge`, and its nearest end's distance, `gap`; decision 3000)
    // Wire.FromEdgesInAnyOrder(IEnumerable<Edge>)                                                           -> Result<Wire>   (the edges in any order)
    // Wire.Polygon(ReadOnlySpan<Point3D>, bool closed)                                           -> Result<Wire>
    // Face.FromWire(Wire, bool planarOnly = false, bool checkResult = true, bool fix = false),
    //   Face.FromWires(Wire outer, IEnumerable<Wire> holes, …, bool fix = false)                -> Result<Face>  (fix: the wires
    //                                     and the face fixed, as Kerf.Modeling makes faces; a face with holes needs it, or
    //                                     its holes must already run the other way round; decision 3045)
    // Face.FromSurface(Surface, (Interval U, Interval V)? bounds = null, Wire? boundary = null)    -> Result<Face>
    // Face.FromPlane(Plane3D, Wire? boundary = null)
    // Shell.FromSurface(Surface, …), Solid.FromShells(IEnumerable<Shell>)                       -> Result<Solid>
    // Shell.FromPolygons(IReadOnlyList<Point3D>, IEnumerable<(Plane3D, int[])>)                 -> Result<Shell> (decision 1995)
    // Wire.TryGetPlane(out Plane3D), Shape.TryFindSurface(double tolerance, out Surface)         (BRepLib_FindSurface)
}

public static class ShapeTransforms  // extension(Shape shape)
{
    public static Result<ShapeWithHistory<Shape>> Transformed(Shape shape, in Transform3D transform);        // BRepBuilderAPI_Transform: copies when scaling
    public static Result<ShapeWithHistory<Shape>> Transformed(Shape shape, in GeneralTransform3D transform); // BRepBuilderAPI_GTransform: non-uniform scale
    public static Result<ShapeWithHistory<Shape>> Mirrored(Shape shape, in Frame3D frame);
    public static Result<ShapeWithHistory<Shape>> Scaled(Shape shape, double factor, Point3D center);
}

public static class Projections
{
    public static Result<ImmutableArray<Wire>> Project(Wire wire, Shape target, Direction3D direction);  // BRepProj_Projection, cylindrical
    public static Result<ImmutableArray<Wire>> Project(Wire wire, Shape target, Point3D eye);             // conical
}

public static class Surfaces
{
    public static Result<ShapeWithHistory<Face>> Fill(IReadOnlyList<FillConstraint> boundaries, FillOptions? options = null, …);
    // FillConstraint: an Edge with a Continuity (C0, G1, G2) and an optional support Face; FillOptions: degree, points on curve, iterations, tolerances
    // A tangency missed past AngularTolerance fails (construction.fill-not-tangent, carrying the face); a boundary strayed
    // from past Tolerance3D warns (construction.fill-inexact, its figure): OCCT said both were done
    public static Result<ShapeWithHistory<Face>> Coons(IReadOnlyList<Edge> sides, bool checkResult = true, …);
    // two, three or four sides in loop order, meeting within 1e-7: GeomFill_BSplineCurves' Stretch style; three collapse a corner, two make a ruled patch
    public static Result<SurfaceFoldProof> Folds(Face face, CancellationToken cancellationToken = default);
    public static Result<SurfaceFoldProof> Folds(Surface surface, (Interval U, Interval V)? bounds = null, CancellationToken cancellationToken = default);
    // A proof over the face's parameter box (decision 3624): Proved, or Folds (its normal seen to vanish), CrossesItself
    // (a point found on two separate parts, to 1e-12 of the size), or NotProved (where and why), never Proved wrongly.
    // Bézier patches halved until the cones of S_u and S_v prove each one-to-one; every two whose boxes meet kept apart
    // by boxes and planes, or proved one-to-one together; seams and poles (a boundary row all one point) proved across
}
```

`Fill` fails `construction.fill-undetermined`, carrying the face, where its plate isn't determined by what it was given
(decision 3330): a plate of degree d minimises a bending energy that leaves every polynomial of degree d - 1 free, and
where the boundary lies on or near a curve on which such a polynomial vanishes (a circle or other conic at the default
degree 3, a line at degree 2), another plate as smooth, meeting every constraint within `Tolerance3D`, can lie far from
the one returned (`spread`, at least; decision 3329). `Fill` fails where the face leans on such a polynomial by more
than ten times `Tolerance3D` (`allowed`) across itself (`realized`); a flat loop, or a symmetric one, doesn't pull the
plate that way and fills. OCCT returns such a plate as done; a saddle ring's middle came out 12.7 below the ring where
symmetry puts it at 0. Degree 2 (`FillOptions.Degree = 2`) is determined by any boundary that isn't straight; a tangency along an edge or a
point inside also determines degree 3.

The plate's bending energy doesn't depend on how its parameter plane is turned (decision 3333): OCCT stretched it to
the points' box, so a long or turned fill differs from OCCT's. `Fill` also fails `construction.fill-ill-conditioned`
where the plate is singular to working precision and its regularised solution misses the boundary past `Tolerance3D`
(decision 3334), and, at degree 3, `construction.fill-slope-kink` at a joint of C0 edges that goes on straight in the
plate's parameters while the edges bend apart, where a smooth plate has no finite-energy answer (decision 3335). Where
the plate can't be measured for how well its boundary determines it, the fill stands with the warning
`construction.fill-unmeasured`.

## Examples

```csharp
Solid box = Solid.Box(80, 60, 10).Value;                                         // or Primitives.Box(80, 60, 10)
Solid post = Solid.Cylinder(5, 30, new Frame3D(new Point3D(40, 30, 10), Direction3D.Z)).Value;
```

```csharp
Wire outline = Wire.Polygon([new(0, 0, 0), new(40, 0, 0), new(40, 20, 0), new(0, 20, 0)], closed: true).Value;
var extruded = Face.FromWire(outline).Bind(face => face.Extrude(new Vector3D(0, 0, 15)));
```

```csharp
var swept = Sweeps.Sweep(profile, path, new SweepOptions { Transition = Transition.RoundCorner, Frame = SweepFrame.Frenet });
```

A profile or spine whose tolerance is larger than itself (a vertex whose tolerance covers the whole shape, as some files
have) is refused with `kerf.invalid-input`, naming the tolerance: repair it with `Fix` first. A right or round corner whose trim
merges a thin profile's sides into one vertex fails saying so; the default transition, `Transformed`, may sweep it
(decisions 2357, 2358).

```csharp
var lofted = Sweeps.Loft([bottomWire, middleWire, topWire], new LoftOptions { Ruled = false, MakeSolid = true });
```

```csharp
var spun = Sweeps.Revolve(profile, new Axis3D(Point3D.Origin, Direction3D.Z), Angle.HalfTurn);
IReadOnlyList<Shape> capFaces = spun.Value.History.Generated(profile);   // what build123d's revolve history needs
```

```csharp
// Shapes drawn near the origin and placed far from it: work near it, by placement (LocalFrame, decision 87701)
Shape cut;
if (LocalFrame.For([block, tool]) is { } frame)
    using (frame.Use())   // messages give the points where the shapes are
        cut = frame.MovedBack(BooleanOperations.Cut(block.Moved(frame.Into), tool.Moved(frame.Into)).Value.Shape);
else
    cut = BooleanOperations.Cut(block, tool).Value.Shape;
```

Every place given with the operation, a point, a plane or an axis, has to be moved by `Into` as well, and the shapes of its
history and diagnostics taken out by `MovedBack` of the same frame. The shift goes to the geometry within the shapes, so no
`Placement` holds it (decision 87707); an edge's `TryGetLocalCurve` gives it with the curve.

## From OCCT.NET

| Today | Kerf |
|---|---|
| `BRepPrimAPI_MakeBox/Cylinder/Cone/Sphere/Torus/Wedge`, `.Solid()` | `Primitives.Box`… (`Solid.Box`…) |
| `BRepPrimAPI_MakeHalfSpace` | `Primitives.HalfSpace` |
| `BRepPrimAPI_MakePrism`, `MakeRevol` (and their `FirstShape`/`LastShape`) | `Sweeps.Extrude`, `Revolve` (history: `Generated`, plus `ShapeWithHistory.History` entries for the caps) |
| `BRepOffsetAPI_MakePipeShell` (`Add`, `SetMode`, `SetTransitionMode`, `Build`, `MakeSolid`) | `Sweeps.Sweep` with `SweepOptions` |
| `GeomFill_Frenet`, `GeomFill_CorrectedFrenet`, `GeomFill_TrihedronLaw` | `SweepFrame` |
| `BRepBuilderAPI_TransitionMode` | `Transition` |
| `BRepOffsetAPI_ThruSections` | `Sweeps.Loft` |
| `BRepFill.Face`, `BRepFill.Shell` | `Sweeps.Ruled` |
| `BRepOffsetAPI_MakeFilling` | `Surfaces.Fill` |
| `GeomFill_BSplineCurves` (Stretch style) | `Surfaces.Coons` |
| `BRepBuilderAPI_MakeVertex/Edge/Wire/Polygon/Face/Solid` | `Vertex.At`, `Edge.Line`/`FromCurve`, `Wire.FromEdges`/`Polygon`, `Face.FromWire`/`FromSurface`, `Solid.FromShells` |
| `BRepBuilderAPI_WireError`, `FaceError`, `EdgeError` | Diagnostics (`construction.wire-not-connected`, `construction.non-manifold-wire`…) |
| `BRepBuilderAPI_Transform`, `GTransform` | `ShapeTransforms.Transformed` |
| `BRepBuilderAPI_Copy` | Not needed: shapes are immutable; `Transformed` copies when it must |
| `BRepLib.BuildCurves3d` | Done by the factories that make edges on surfaces |
| `BRepLib_FindSurface` | `Wire.TryGetPlane`, `Shape.TryFindSurface` |
| `BRepProj_Projection` | `Projections.Project` |

**Disappears:** the `Make…` objects' `Build`/`IsDone`/`Shape()` protocol; `BRepBuilderAPI_MakeShape`'s
`Modified`/`Generated` (now `ShapeWithHistory.History`); `BRepPrimAPI_MakeOneAxis`/`MakeSweep` bases; `BRepPreviewAPI`.

## Open points

- `Frame3D` defaults: `in Frame3D frame = default` can't express `Frame3D.XY`; 10L uses overloads (with and without a
  frame) rather than a `default` that means the world frame, since `default(Frame3D)` is invalid.
- Helices (`HelixBRep`, `HelixGeom`) aren't used by the modelling layer, which builds its helix from geometry; add
  `Sweeps.Helix` when wanted.
- Evolved solids (`BRepOffsetAPI_MakeEvolved`), the middle path and normal projection stay engine-only for now.
