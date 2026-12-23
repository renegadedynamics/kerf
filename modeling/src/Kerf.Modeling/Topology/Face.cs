using System.Globalization;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Measurement;
using Kerf.Modeling;

namespace Kerf.Modeling;

/// <summary>
/// A bounded piece of a surface: a two-dimensional element of a model, bounded by an outer wire and holes.
/// </summary>
public static partial class FaceExtensions
{
    extension(Face self)
    {

        internal Face TopoFace => (Face)self;

        // ---- Properties ----

        /// <summary>The area of the face as if its holes were filled in.</summary>
        public double AreaWithoutHoles => self.IsEmpty ? 0.0 : self.WithoutHoles().Area;

        /// <summary>The axis of rotation of a cone, cylinder, sphere, torus or surface of revolution; else null.</summary>
        public Axis3D? AxisOfRotation
        {
            get
            {
                if (self.IsEmpty)
                    return null;
                var surface = self.AsSurface();
                // Unwrap trimmed and offset surfaces to get at the basis surface
                while (true)
                {
                    Surface? basis = null;
                    if ((surface as TrimmedSurface) is { } trimmed)
                        basis = trimmed.BasisSurface;
                    else if ((surface as OffsetSurface) is { } offset)
                        basis = offset.BasisSurface;
                    if (basis is null)
                        break;
                    surface = basis;
                }
                switch (surface)
                {
                    case ConicalSurface cone:
                        return cone.Cone.Axis;
                    case CylindricalSurface cylinder:
                        return cylinder.Cylinder.Axis;
                    case SphericalSurface sphere:
                    {
                        var ax3 = sphere.Sphere.CoordinateSystem;
                        var loc = ax3.Origin;
                        var dir = ax3.ZDirection;
                        var ax1 = new Axis3D(loc, dir);
                        return ax1;
                    }
                    case ToroidalSurface torus:
                        return torus.Torus.Axis;
                    case RevolutionSurface revolution:
                        return revolution.Axis;
                    default:
                        return null;
                }
            }
        }

        /// <summary>
        /// The axes of symmetry of a planar face, each through its centre. Candidate directions (through the holes' centres,
        /// or towards points around the outline) are tested by splitting the face along each and mirroring one half onto the
        /// other.
        /// </summary>
        /// <remarks>A face that isn't planar has none here: the list is empty (the question isn't asked of curved faces).</remarks>
        /// <exception cref="InvalidOperationException">The face is empty.</exception>
        public IReadOnlyList<Axis3D> AxesOfSymmetry
        {
            get
            {
                if (self.IsEmpty)
                    throw new InvalidOperationException("An empty face has no axes of symmetry.");
                if (!self.TryGetPlane(out _))
                    return [];
                var cog = self.Center();
                var normal = self.NormalAt();
                var innerWires = self.InnerWires();
                List<Vector3D> crossDirs;
                if (innerWires.Count > 0)
                {
                    var holeFaces = innerWires.Select(w => TopoUtil.MakeFaceFromWires(w, checkResult: false)).ToList();
                    var holesCentroid = Shape.CombinedCenter(holeFaces);
                    // If the holes aren't centred on the centre of gravity, the axis must pass through both
                    crossDirs = (holesCentroid - cog).Magnitude > Constants.Tolerance
                        ? [(holesCentroid - cog).Normalized()]
                        : [.. holeFaces.Select(f => (f.Center() - cog).Normalized())];
                }
                else
                {
                    var outer = self.OuterWire().ValueOrFailure();
                    var shapeEdges = outer.Edges();
                    IEnumerable<Edge> edges = shapeEdges;
                    if (shapeEdges.Any(e => e.GeometryKind != GeometryKind.Line))
                    {
                        var corners = (self.IsEmpty ? OrientedBox.Empty : Kerf.Measurement.MeasureOperations.OrientedBounds(self, optimal: false).ValueOrFailure()).DistinctCorners;
                        edges = edges.Concat(Enumerable.Range(0, 4).Select(i => ShapeBuilders.LineEdge(corners[i], corners[(i + 1) % 4])));
                    }
                    crossDirs = [.. edges.SelectMany(e => new[] { 0.0, 0.5, 1.0 }.Select(p => (e.PositionAt(p) - cog).Normalized()))];
                }

                var symmetryDirs = new List<Vector3D>();
                foreach (var crossDir in crossDirs)
                {
                    // Split the face along the candidate axis and flip the top over
                    var splitPlane = FrameExtensions.Create(cog, crossDir, crossDir.Cross(normal));
                    var (top, bottom) = self.SplitBoth(splitPlane);
                    if (top.Count == 0 || bottom.Count == 0 || top.Count != bottom.Count)
                        continue;
                    var axis = Axis3D.Through(cog, crossDir);
                    var bottomList = bottom.OrderBy(axis);
                    var flipped = new ShapeList<Shape>(top.Select(f => f.Mirrored(splitPlane))).OrderBy(axis);
                    var bottomArea = bottomList.Sum(f => f.Area);
                    double intersectArea = 0;
                    foreach (var (f, b) in flipped.Zip(bottomList))
                    {
                        var intersection = f.Intersect(b);
                        if (intersection.Count == 0)
                        {
                            intersectArea = -1.0;
                            break;
                        }
                        intersectArea = intersection.Faces().Sum(x => x.Area);
                    }
                    if (intersectArea == -1.0)
                        continue;
                    // The halves match: an axis, unless its opposite is already one
                    if (Math.Abs(intersectArea - bottomArea) < Constants.Tolerance
                        && !symmetryDirs.Any(d => d.Dot(crossDir) < -1 + Constants.Tolerance) && !symmetryDirs.Any(d => d.IsNear(crossDir)))
                        symmetryDirs.Add(crossDir);
                }
                return [.. symmetryDirs.Select(d => Axis3D.Through(cog, d))];
            }
        }

        /// <summary>The placement at the center of the face, normal to it.</summary>
        public Placement CenterPlacement
        {
            get
            {
                self.NeedsGeometry("center");
                var origin = self.PositionAt(0.5, 0.5);
                return Placement.FromFrame(Frame3D.At(origin, zDirection: self.NormalAt(origin)));
            }
        }

        /// <summary>
        /// The kind of planar polygon the face is: <see cref="Modeling.PolygonKind.Polygon"/>,
        /// <see cref="Modeling.PolygonKind.Rectangle"/> or <see cref="Modeling.PolygonKind.Square"/>; null for a face that
        /// isn't a planar polygon (build123d's <c>geometry</c>, a string, before 0.11 <c>Geometry</c>).
        /// </summary>
        public PolygonKind? PolygonKind
        {
            get
            {
                if (self.IsEmpty || !self.TryGetPlane(out _))
                    return null;
                var flat = Frame3D.Of(self).ToLocalCoordinates(self);
                var flatEdges = flat.Edges();
                if (!flatEdges.All(e => e.GeometryKind == GeometryKind.Line))
                    return null;
                var result = Modeling.PolygonKind.Polygon;
                if (flatEdges.Count == 4)
                {
                    var pairs = flat.Vertices().Select(v => flatEdges.Where(e => e.Vertices().Contains(v, ShapeComparer<Vertex>.Same)).ToList()).ToList();
                    if (pairs.All(p => p[0].TangentAt(0).AngleTo(p[1].TangentAt(0)).Degrees == 90))
                    {
                        result = Modeling.PolygonKind.Rectangle;
                        if (flatEdges.GroupBy(ShapeKey.Length).Count == 1)
                            result = Modeling.PolygonKind.Square;
                    }
                }
                return result;
            }
        }

        /// <summary>
        /// How the material behind this face sits against it, read from the surface's principal curvatures against the outward
        /// normal over the face: Convex where the surface curves away from the material (a boss, a sphere's outside), Concave
        /// where it curves into it (a hole), Smooth where it doesn't curve (a plane), and Saddle where the curvatures disagree.
        /// </summary>
        /// <exception cref="InvalidOperationException">The face is empty.</exception>
        /// <exception cref="ModelingException">The surface is degenerate everywhere it was sampled
        /// (<see cref="ModelingDiagnostics.NotMeasurable"/>).</exception>
        public Convexity Convexity
        {
            get
            {
                if (self.IsEmpty)
                    throw new InvalidOperationException("an empty face has no convexity");
                var surface = self.ToSurface().ValueOrFailure();
                var (uMin, uMax, vMin, vMax) = self.ParameterRange();
                double[] fractions = [0.15, 0.5, 0.85];
                var kinds = new HashSet<Convexity>();
                foreach (var uf in fractions)
                    foreach (var vf in fractions)
                    {
                        var u = uMin + (uMax - uMin) * uf;
                        var v = vMin + (vMax - vMin) * vf;
                        if (!surface.TryGetCurvature(u, v, Constants.Tolerance, out var props))
                            continue;
                        var normal = TopoUtil.FaceNormalVector(self, u, v);
                        if (normal.Magnitude < 1e-12)
                            continue;
                        // Curvatures signed toward the outward normal: negative bends away
                        var propsNormal = props.Normal;
                        var normalDir = normal.ToDirection();
                        var sign = propsNormal.Dot(normalDir) > 0 ? 1.0 : -1.0;
                        var a = sign * props.Minimum;
                        var b = sign * props.Maximum;
                        var (low, high) = (Math.Min(a, b), Math.Max(a, b));
                        bool away = low < -Constants.Tolerance;
                        bool into = high > Constants.Tolerance;
                        if (away && into)
                            return Convexity.Saddle;
                        kinds.Add(away ? Convexity.Convex : into ? Convexity.Concave : Convexity.Smooth);
                    }
                if (kinds.Count == 0)
                    throw Failures.Expected(ModelingDiagnostics.NotMeasurable,
                                            "The face has no convexity: its surface is degenerate everywhere it was sampled.", shapes: self);
                kinds.Remove(Convexity.Smooth);
                return kinds.Count switch
                {
                    0 => Convexity.Smooth,
                    1 => kinds.Single(),
                    _ => Convexity.Saddle,
                };
            }
        }

        /// <summary>Whether the face curves away from the material behind it (<c>Convexity == Convex</c>).</summary>
        public bool IsCircularConvex => self.Convexity == Convexity.Convex;

        /// <summary>Whether the face curves into the material behind it (<c>Convexity == Concave</c>).</summary>
        public bool IsCircularConcave => self.Convexity == Convexity.Concave;

        /// <summary>Whether the face's surface is planar (by <c>GeomLib_IsPlanarSurface</c>), whatever its geometry type.</summary>
        internal bool IsPlanarSurface()
        {
            self.TryGetSurface(out var surface);
            return surface!.TryGetPlane(Constants.Tolerance, out _);
        }

        /// <summary>
        /// Whether the face is planar, even though its geometry type may not be Plane, and its plane if so (before 0.11,
        /// <c>IsPlanar</c>, a <c>Plane?</c>); <c>default</c> if not.
        /// </summary>
        public bool TryGetPlane(out Frame3D frame)
        {
            frame = default;
            if (self.IsEmpty)
                return false;
            self.TryGetSurface(out var surface);
            if (!surface!.TryGetPlane(Constants.Tolerance, out var pln))
                return false;
            var position = pln.CoordinateSystem;
            if (!position.IsRightHanded)
            {
                // A left-handed frame was returned
                var ax2 = position.Frame;
                var ax3 = new CoordinateSystem(ax2);
                pln = new Plane3D(ax3);
            }
            frame = Frame3D.Of(pln);
            return true;
        }

        /// <summary>
        /// The length of a planar face (across it, along its plane's X), measured on the surface itself; null for other
        /// faces. A cylindrical face's length along its axis will come with <c>Face.UvFace</c> (the sheet metal port).
        /// </summary>
        public double? Length
        {
            get
            {
                if (self.IsEmpty)
                    return null;
                if (self.TryGetPlane(out _))
                {
                    // Repositioned on Frame3D.XY
                    var vertices = Frame3D.Of(self).ToLocalCoordinates(self).Vertices().OrderBy(Axis3D.XAxis);
                    return vertices[^1].X - vertices[0].X;
                }
                return null;
            }
        }

        /// <summary>
        /// The width of a planar face (across it, along its plane's Y); null for other faces. A cylindrical face's width (the
        /// arc it wraps through) will come with <c>Face.UvFace</c> (the sheet metal port).
        /// </summary>
        public double? Width
        {
            get
            {
                if (self.IsEmpty)
                    return null;
                if (self.TryGetPlane(out _))
                {
                    var vertices = Frame3D.Of(self).ToLocalCoordinates(self).Vertices().OrderBy(Axis3D.YAxis);
                    return vertices[^1].Y - vertices[0].Y;
                }
                return null;
            }
        }

        /// <summary>The major and minor radii of a torus, else null.</summary>
        public (double Major, double Minor)? Radii
        {
            get
            {
                if (self.GeometryKind != GeometryKind.Torus)
                    return null;
                self.ToSurface().ValueOrFailure().TryGetTorus(out var torus);
                return (torus.MajorRadius, torus.MinorRadius);
            }
        }

        /// <summary>The radius of a cylindrical or spherical face, else null.</summary>
        public double? Radius
        {
            get
            {
                if (self.IsEmpty)
                    return null;
                var adaptor = self.ToSurface().ValueOrFailure();
                switch (self.GeometryKind)
                {
                    case GeometryKind.Cylinder:
                    {
                        adaptor.TryGetCylinder(out var c);
                        return c.Radius;
                    }
                    case GeometryKind.Sphere:
                    {
                        adaptor.TryGetSphere(out var s);
                        return s.Radius;
                    }
                    default:
                        return null;
                }
            }
        }

        /// <summary>The seam edges of the face (where a periodic surface meets itself).</summary>
        public ShapeList<Edge> Seams
        {
            get
            {
                return self.Edges().Where(e => e.IsSeam(self)).ToShapeList();
            }
        }

        /// <summary>The semi-angle of a cone (the kernel's, held in radians), else null.</summary>
        public Angle? SemiAngle
        {
            get
            {
                if (self.GeometryKind != GeometryKind.Cone)
                    return null;
                self.ToSurface().ValueOrFailure().TryGetCone(out var cone);
                return cone.SemiAngle;
            }
        }

        // ---- Evaluation ----

        /// <summary>The surface of the face.</summary>
        public Surface AsSurface()
        {
            self.NeedsGeometry("surface");
            self.TryGetSurface(out var surface);
            return surface!;
        }

        internal (double UMin, double UMax, double VMin, double VMax) ParameterRange()
        {
            self.NeedsGeometry("surface");
            var (u, v) = self.UVBounds().ValueOrFailure();
            return (u.Minimum, u.Maximum, v.Minimum, v.Maximum);
        }

        /// <summary>
        /// The centre of the face, as the other forms of <c>Center</c>: by default its geometric centre, which for a planar face
        /// is its centre of mass and otherwise the middle of its parameter range.
        /// </summary>
        internal Point3D CenterOfFace(CenterOf centerOf)
        {
            self.NeedsGeometry("center");
            if (centerOf == CenterOf.Mass || (centerOf == CenterOf.Geometry && self.TryGetPlane(out _)))
                return TopoUtil.FaceCenter(self);
            if (centerOf == CenterOf.BoundingBox)
                return self.BoxWithWarnings().Center;
            return TopoUtil.FacePosition(self, 0.5, 0.5);
        }

        /// <summary>The point at normalised surface parameters (u, v), each 0 to 1 across the face.</summary>
        public Point3D PositionAt(double u, double v) => TopoUtil.FacePosition(self, u, v);

        /// <summary>The unit normal at normalised (u, v), with the face's orientation.</summary>
        public Vector3D NormalAt(double u, double v)
        {
            self.NeedsGeometry("normal");
            var (u0, u1, v0, v1) = self.ParameterRange();
            return self.NormalAtParameters(u0 + u * (u1 - u0), v0 + v * (v1 - v0));
        }

        /// <summary>The unit normal at the point of the surface nearest <paramref name="surfacePoint"/> (default the middle of the face).</summary>
        public Vector3D NormalAt(Point3D? surfacePoint = null)
        {
            self.NeedsGeometry("normal");
            if (surfacePoint is null)
                return self.NormalAt(0.5, 0.5);
            var (u, v) = self.NearestParameters(surfacePoint.Value);
            return self.NormalAtParameters(u, v);
        }

        /// <summary>The surface parameters of the point of the surface nearest <paramref name="point"/> (GeomAPI_ProjectPointOnSurf).</summary>
        private (double U, double V) NearestParameters(Point3D point)
        {
            if (!self.AsSurface().TryProjectNearest(point, out var nearest))
                throw Failures.Expected(DiagnosticCode.NotConverged, "The point couldn't be projected onto the face's surface.", shapes: self);
            return (nearest.U, nearest.V);
        }

        /// <summary>The unit normal at surface parameters (u, v), with the face's orientation.</summary>
        internal Vector3D NormalAtParameters(double u, double v) => TopoUtil.FaceNormalVector(self, u, v).Normalized();

        /// <summary>
        /// A partial derivative of the surface, <paramref name="uOrder"/> times in u and <paramref name="vOrder"/> times in v.
        /// Normalised, u and v are fractions of the face's parameter range and the derivative is with respect to those
        /// fractions; otherwise both are in OCCT's own parameters. These ignore the face's orientation.
        /// </summary>
        public Vector3D DerivativeAt(double u, double v, int uOrder, int vOrder, bool normalize = true)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Can't find derivative on empty face");
            if (uOrder < 0 || vOrder < 0 || uOrder + vOrder == 0)
                throw new LayerArgumentException("orders must not be negative and must not both be zero");
            double scale = 1.0;
            if (normalize)
            {
                var (uMin, uMax, vMin, vMax) = self.ParameterRange();
                u = uMin + u * (uMax - uMin);
                v = vMin + v * (vMax - vMin);
                scale = Math.Pow(uMax - uMin, uOrder) * Math.Pow(vMax - vMin, vOrder);
            }
            var d = self.ToSurface().ValueOrFailure().Derivative(u, v, uOrder, vOrder);
            return d * scale;
        }

        /// <summary>
        /// The surface parameters (u, v) of a point on the face's surface: fractions of the face's range (as
        /// <see cref="PositionAt"/> uses) or OCCT's own. On a periodic surface they are those nearest the middle of the face.
        /// </summary>
        /// <exception cref="ArgumentException">The point isn't on the surface.</exception>
        public (double U, double V) ParameterAtPoint(Point3D point, bool normalize = true)
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Can't find param on empty face");
            var surface = self.AsSurface();
            var pnt = point;
            var (uv, separation) = self.ParametersOf(pnt, Constants.Tolerance);
            if (separation > Constants.Tolerance)
                throw new LayerArgumentException($"point ({point.Describe()}) is {separation} from the face's surface");
            double u = uv.X, v = uv.Y;
            var (uMin, uMax, vMin, vMax) = self.ParameterRange();
            if (surface.IsUPeriodic)
            {
                var period = surface.UPeriod;
                u += period * Math.Round(((uMin + uMax) / 2 - u) / period, MidpointRounding.ToEven);
            }
            if (surface.IsVPeriodic)
            {
                var period = surface.VPeriod;
                v += period * Math.Round(((vMin + vMax) / 2 - v) / period, MidpointRounding.ToEven);
            }
            if (normalize)
            {
                u = (u - uMin) / (uMax - uMin);
                v = (v - vMin) / (vMax - vMin);
            }
            return (u, v);
        }

        /// <summary>
        /// The placement on the surface at normalized (u, v): its origin on the surface, z along the face's normal, and x
        /// along <paramref name="xDirection"/> or else the u tangent.
        /// </summary>
        public Placement PlacementAt(double u, double v, Vector3D? xDirection = null)
        {
            self.NeedsGeometry("placement");
            var (uMin, uMax, vMin, vMax) = self.ParameterRange();
            return self.PlacementAtParameters(uMin + u * (uMax - uMin), vMin + v * (vMax - vMin), xDirection);
        }

        /// <summary>The placement on the surface at the point nearest <paramref name="surfacePoint"/> (default the middle of the face).</summary>
        public Placement PlacementAt(Point3D? surfacePoint = null, Vector3D? xDirection = null)
        {
            self.NeedsGeometry("placement");
            if (surfacePoint is null)
                return self.PlacementAt(0.5, 0.5, xDirection);
            var (u, v) = self.NearestParameters(surfacePoint.Value);
            return self.PlacementAtParameters(u, v, xDirection);
        }

        private Placement PlacementAtParameters(double u, double v, Vector3D? xDir)
        {
            var d = self.AsSurface().Derivatives(u, v, 1);
            var (pnt, du, dv) = (d.Point, d.DerivativeU, d.DerivativeV);
            var origin = pnt;
            var zDir = du.Cross(dv).Normalized();
            // The surface normal ignores the face's orientation, so flip it to match the face's own (see NormalAt)
            if (self.Orientation == Orientation.Reversed)
                zDir = -zDir;
            var x = xDir is { } given ? given.Normalized() : du.Normalized();
            return Placement.FromFrame(FrameExtensions.Create(origin, x, zDir));
        }

        // ---- Wires ----

        // The perimeter wire is the kernel's Face.OuterWire(), a result since 0.11 (kernel decision 3009): this layer's
        // extension of the same name, which the kernel's method now hides, is gone (one name per concept)

        /// <summary>The hole wires.</summary>
        public ShapeList<Wire> InnerWires()
        {
            if (self.IsEmpty)
                return [];
            self.NeedsGeometry("outer wire");
            var outer = self.OuterWire().ValueOrFailure();
            return new ShapeList<Wire>(self.Wires().Where(w => !w.IsSame(outer)));
        }

        /// <summary>Whether this planar face lies in <paramref name="frame"/>.</summary>
        public bool IsCoplanar(Frame3D frame)
        {
            var (u0, _, v0, _) = self.ParameterRange();
            var pnt = self.ToSurface().ValueOrFailure().Evaluate(u0, v0);
            var normal = TopoUtil.FaceNormalVector(self, u0, v0);
            return frame.Contains(pnt) && 1 - Math.Abs(frame.ZDirection.Dot(normal)) < Constants.Tolerance;
        }

        /// <summary>
        /// Whether a point lies on the face within a tolerance, its boundary included: its distance from the face is at most
        /// the tolerance, or it is within an edge's or a vertex's own tolerance of the boundary (the larger of the two there,
        /// as a solid's classifier has it). The shorthand of the kernel's <c>IsOnFace</c>, whose result is a failure where the point can't be
        /// decided. Before 0.12 a point more than 1e-12 off the face was off it whatever the tolerance (kernel decision
        /// 3336); build123d's <c>Face.is_inside</c>, which classifies the face as a solid, still differs so, as does a face
        /// wrapped in a shell of its own here.
        /// </summary>
        /// <exception cref="ModelingException">It couldn't be decided (<see cref="MeasurementDiagnostics.ClassificationUnknown"/>):
        /// the kernel's <c>face.IsOnFace(point, tolerance)</c> gives that as a failed result.</exception>
        public bool IsInside(Point3D point, double? tolerance = null) =>
            TopoUtil.PointOnFace(self, point, tolerance ?? ToleranceSizes.Query(self, point));

        /// <summary>This face with its holes filled in.</summary>
        public Face WithoutHoles()
        {
            if (self.IsEmpty)
                throw new InvalidOperationException("Cannot remove holes from an empty face");
            var inner = self.InnerWires();
            if (inner.Count == 0)
                return self;
            // The face rebuilt without its holes (as BRepTools_ReShape removing them does)
            var kept = self.Children.Where(child => !inner.Any(hole => hole.IsSame(child)));
            return (Face)((Face)self.WithChildren(kept));
        }

        /// <summary>
        /// This face with the given corners chamfered: <paramref name="distance"/> along the first edge at each corner
        /// (along <paramref name="edge"/> if given) and <paramref name="secondDistance"/> along the other.
        /// </summary>
        internal Face Chamfer2DOrThrow(double distance, double secondDistance, IEnumerable<Vertex> vertices, Edge? edge = null, Angle? angle = null) =>
            Failures.Uncarried(() =>
            {
                // The face's own MakeFillet2d, as build123d chamfered before it worked around OCCT's merging of a face's wires
                // (kernel decision 1474 keeps them apart)
                var list = vertices.Where(v => !v.IsEmpty).ToList();
                if (list.Count == 0)
                    return self;
                var corners = Chamfers2D.Found(self, list, edge);
                if (corners.Count == 0)
                    return (Face)self.MadeBy(new ModelHistory([self]));
                var built = Chamfers2D.Corners(self, corners, distance, secondDistance, angle);
                var face = Failures.Valid(built.Shape.Fix(), "The 2D chamfer's result", "Try a smaller length.");
                if (!self.NormalAt().IsNear(face.NormalAt()))
                    face = (Face)(-face);
                // The edges the chamfers trimmed are modified (OCCT's DescendantEdge); the builder answers nothing as generated
                var record = ModelHistory.FromAlgorithm(built.Modified, _ => [], [self], face);
                return (Face)face.MadeBy(record.WithModified(self, face));
            });

        /// <summary>This face with the given corners filleted.</summary>
        internal Face Fillet2DOrThrow(double radius, IEnumerable<Vertex> vertices) =>
            Failures.Uncarried(() => self.EditWires(vertices, (wire, inWire) => wire.Fillet2DOrThrow(radius, inWire)));

        /// <summary>
        /// Fillets each wire on its own, with build123d's wire fillet, and rebuilds the face, recording the face as modified.
        /// </summary>
        private Face EditWires(IEnumerable<Vertex> vertices, Func<Wire, List<Vertex>, Wire> edit)
        {
            var list = vertices.Where(v => !v.IsEmpty).ToList();
            if (list.Count == 0)
                return self;
            var wires = new List<Wire>();
            // The face is what the edit started from: a record from nothing would call its trimmed sides new
            var record = new ModelHistory([self]);
            foreach (var wire in new[] { self.OuterWire().ValueOrFailure() }.Concat(self.InnerWires()))
            {
                var wireVertices = wire.Vertices();
                var inWire = list.Where(v => wireVertices.Any(wv => wv.IsSame(v))).ToList();
                if (inWire.Count > 0)
                {
                    var edited = edit(wire, inWire);
                    record = record.Merge(edited.History);
                    wires.Add(edited);
                }
                else
                    wires.Add(wire);
            }
            var face = FaceExtensions.MakeFromWires(wires[0], wires.Skip(1), null);
            if (!self.NormalAt().IsNear(face.NormalAt()))
                face = (Face)(-face);
            return (Face)face.MadeBy(record.WithModified(self, face));
        }

        /// <summary>
        /// This face projected onto a shape along <paramref name="direction"/>: the faces or shells of the projection, nearest
        /// first (those behind the projection aren't returned).
        /// </summary>
        public ShapeList<IShape2D> ProjectToShape(Shape targetObject, Vector3D direction)
        {
            if (targetObject.TryAs<Vertex>(out _))
                throw new LayerArgumentException("projection to a vertex is not supported");
            var maxDimension = TopologyUtils.FindMaxDimension([self, targetObject]);
            var extruded = TopoUtil.Extrude(self, direction * maxDimension);
            var intersected = new List<IShape2D>();
            if (targetObject.TryAs(out Face face))
            {
                var shape = TopoUtil.BoolOp([extruded], [face], BooleanKind.Common);
                if (!shape.IsDefault)
                    intersected.AddRange(TopoUtil.TopLevelShapes(shape).Select(f => (IShape2D)(Face)f));
            }
            else
                foreach (var shell in targetObject.Shells())
                {
                    var shape = TopoUtil.BoolOp([extruded], [shell], BooleanKind.Common);
                    intersected.AddRange(TopoUtil.TopLevelShapes(shape).Select(s => (IShape2D)(Shell)s));
                }
            var sorted = new ShapeList<IShape2D>(intersected).OrderBy(Axis3D.Through(self.Center(), direction));
            return new ShapeList<IShape2D>(sorted.Select(s => s.Faces().Count == 1 ? (IShape2D)s.SingleFace() : s));
        }
    }

    internal static Face MakeFromWires(Wire outerWire, IEnumerable<Wire>? innerWires, Face? surface)
    {
        var inner = innerWires?.Select(w => w).ToList() ?? [];
        if (!outerWire.IsClosed || inner.Any(w => !w.IsClosed))
            throw new LayerArgumentException("Face can only be created with closed wires");
        if (surface is null)
            return TopoUtil.MakeFaceFromWires(outerWire, inner);
        if (surface.Value.IsEmpty)
            throw new LayerArgumentException("Can't build a face on an empty surface");
        return TopoUtil.MakeFaceOnSurface(surface.Value, outerWire, inner);
    }

    internal static Face FromTopoFace(Face face) => face;

}

/// <summary>
/// The 2D chamfer of a face's corners, by two distances or by a distance and an angle (decision 3104, OPS-A review S2).
/// </summary>
internal static class Chamfers2D
{
    // Within this (radians) of 180°, an angle and the opening count as reaching it: the chamfer would be as long as the edges
    // are many times over, and the opening, read from the faces' normals, is itself rounded
    private const double ClosesNever = 1e-9;

    // Within this of square, a corner takes the second distance as distance·tan(angle), as before, bit for bit
    private const double SquareCosine = 1e-12;

    /// <summary>
    /// The face with each corner chamfered: <paramref name="distance"/> along its first edge, and along its second either
    /// <paramref name="secondDistance"/> or, with an <paramref name="angle"/> from the first edge, the side that closes the
    /// triangle: distance·sin(angle) / sin(corner + angle), the corner the angle its edges make. Corners with different
    /// second sides are chamfered one group after another, as the kernel's 2D chamfer takes one pair of distances.
    /// </summary>
    /// <exception cref="ModelingException">An angle that can't close at a corner: <see cref="ModelingDiagnostics.NoSolution"/>.</exception>
    /// <remarks>Each corner is passed down by its vertex: an arc and its chord meet at both ends, and a pair of edges alone
    /// chamfered whichever end the kernel found first (decision 3113).</remarks>
    internal static (Face Shape, Func<Shape, IEnumerable<Shape>> Modified) Corners(Face face, List<(Vertex Corner, Edge First, Edge Second)> corners,
                                                                                   double distance, double secondDistance, Angle? angle)
    {
        double[] seconds = [.. corners.Select(c => angle is { } a ? ByAngle(distance, a, c) : secondDistance)];
        double[] groups = [.. seconds.Distinct()];
        if (groups.Length <= 1)
        {
            var built = Failures.Get(face.Chamfer2D(corners.Select(static c => (c.Corner, c.First)), distance, groups.Length == 0 ? secondDistance : groups[0], checkResult: false),
                                     () => "2D chamfer");
            return (built.Shape, s => built.History.Modified(s));
        }
        // The way each edge leaves its corner, to find the corners again in the face each group leaves
        var leaving = corners.Select(c => (First: Leaving(c.First, c.Corner.Point), Second: Leaving(c.Second, c.Corner.Point))).ToList();
        var histories = new List<ShapeWithHistory<Face>>();
        Face current = face;
        foreach (double second in groups)
        {
            var graph = ShapeGraph.Of(current);
            var pairs = new List<(Vertex, Edge)>();
            for (int i = 0; i < corners.Count; i++)
            {
                if (seconds[i] != second)
                    continue;
                pairs.Add(histories.Count == 0 ? (corners[i].Corner, corners[i].First) : Again(current, graph, corners[i].Corner.Point, leaving[i]));
            }
            var built = Failures.Get(current.Chamfer2D(pairs, distance, second, checkResult: false), () => "2D chamfer");
            histories.Add(built);
            current = built.Shape;
        }
        return (current, s => Through(histories, s));
    }

    /// <summary>
    /// The corners of a face or a wire at <paramref name="vertices"/>, each with its two edges, <paramref name="edge"/> first where
    /// it is one of them. The smooth seam of a closed edge (a circle's one vertex) is no corner and is left out, as a fillet
    /// leaves it; a vertex with one edge otherwise can't be chamfered. A smooth joint of two edges is chamfered as asked, which
    /// cuts a flat there, and said (decision 83510).
    /// </summary>
    internal static List<(Vertex, Edge, Edge)> Found(Shape shape, IEnumerable<Vertex> vertices, Edge? edge)
    {
        var graph = ShapeGraph.Of(shape);
        var corners = new List<(Vertex, Edge, Edge)>();
        var smooth = new List<Shape>();
        foreach (var v in vertices)
        {
            if (v.IsEmpty)
                continue;
            var edges = graph.Ancestors(v, ShapeKind.Edge).DistinctBy(e => e, ShapeComparer.Same).Select(e => (Edge)e).ToList();
            if (edges.Count < 2)
            {
                bool closed = edges.Count == 1 && edges[0].FirstVertex.IsSame(edges[0].LastVertex);
                if (closed && WireFillet.SeamIsSmooth(edges[0]))
                    continue;
                throw Failures.Expected(ModelingDiagnostics.ChamferFailed, $"The vertex at {Formatting.Point(v.Point)} can't be chamfered: "
                    + (closed ? "both sides of its corner are one closed edge. Split that edge first."
                              : edges.Count == 1 ? "only one edge ends there, so it is no corner." : "no edge of the shape ends there."),
                    shapes: [v]);
            }
            var (edge1, edge2) = ShapeBuilders.ChamferEdgesInOrder(edge, (edges[0], edges[^1]));
            if (edge1.IsEmpty || edge2.IsEmpty)
                continue;
            corners.Add((v, edge1, edge2));
            if (IsSmoothJoint(edge1, edge2, v.Point))
                smooth.Add(v);
        }
        if (smooth.Count > 0)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.ChamferSmoothJoint,
                    $"{(smooth.Count == 1 ? "A vertex to chamfer is a smooth joint" : $"{smooth.Count.ToString(CultureInfo.InvariantCulture)} of the vertices to chamfer are smooth joints")}, "
                    + $"at {Formatting.Point(((Vertex)smooth[0]).Point)}, with no corner there, so the chamfer cuts a flat across the curve. Give only the corners.")
                .WithValue("count", smooth.Count).WithShapes([.. smooth]));
        return corners;
    }

    // Whether two edges run on into each other at a point, to a fillet's own tolerance; two in one line lose nothing to a chamfer,
    // so they aren't said
    private static bool IsSmoothJoint(Edge first, Edge second, Point3D at)
    {
        if (first.GeometryKind == GeometryKind.Line && second.GeometryKind == GeometryKind.Line)
            return false;
        return Out(first) is { } a && Out(second) is { } b && a.CrossMagnitude(b) <= Constants.Tolerance && a.Dot(b) < 0;

        // The unit way out of the point along an edge, or null where its curve stands still there
        Vector3D? Out(Edge edge)
        {
            if (!edge.TryGetCurve(out var curve, out var range))
                return null;
            bool start = curve.Evaluate(range.Minimum).DistanceTo(at) <= curve.Evaluate(range.Maximum).DistanceTo(at);
            var d = curve.Derivatives(start ? range.Minimum : range.Maximum, 1).FirstDerivative;
            return d.Magnitude <= Constants.Tolerance ? null : (start ? d : -d) / d.Magnitude;
        }
    }

    // A shape's descendants through each group's chamfer in turn: none where no group modified it
    private static IEnumerable<Shape> Through(List<ShapeWithHistory<Face>> histories, Shape shape)
    {
        List<Shape> current = [shape];
        bool changed = false;
        foreach (var step in histories)
        {
            var next = new List<Shape>();
            foreach (var s in current)
            {
                var modified = step.History.Modified(s);
                changed |= modified.Count > 0;
                next.AddRange(modified.Count > 0 ? modified : [s]);
            }
            current = next;
        }
        return changed ? current : [];
    }

    // The second side for an angle from the first edge, the reference, which is straight (a curved one is refused: an angle
    // from a curve is no one direction). Where the other edge is straight too, the triangle has the corner's angle at the
    // vertex and the angle at the first edge, so it closes only where they make less than 180°. Where it is curved, the
    // chamfer's line is drawn from the point at the distance along the reference, at the angle, and the side is the length
    // along the curve from the corner to where the line first meets it, as the kernel measures it (OPS-A re-review, RB1)
    private static double ByAngle(double distance, Angle angle, (Vertex Corner, Edge First, Edge Second) corner)
    {
        Point3D at = corner.Corner.Point;
        if (corner.First.GeometryKind != GeometryKind.Line)
            throw Failures.Expected(ModelingDiagnostics.NoSolution,
                $"A chamfer by an angle is measured from a straight edge, and the reference edge at the corner at {Formatting.Point(at)} "
                + "is curved: give two distances there, or a straight edge as the reference.",
                shapes: [corner.First, corner.Second]);
        Vector3D u1 = Leaving(corner.First, at), u2 = Leaving(corner.Second, at);
        double radians = angle.Radians;
        if (corner.Second.GeometryKind != GeometryKind.Line)
            return AlongCurve(distance, angle, corner, at, u1, u2);
        double cosine = Math.Clamp(u1.Dot(u2), -1, 1);
        if (Math.Abs(cosine) <= SquareCosine)
            return distance * Math.Tan(angle.Degrees * Constants.DegToRad);
        double opening = Math.Acos(cosine);
        if (opening + radians >= Math.PI - ClosesNever)
            throw Failures.Expected(ModelingDiagnostics.NoSolution,
                $"A chamfer at {Formatting.Number(angle.Degrees)}° from its edge can't be built at the corner at {Formatting.Point(at)}: its edges meet at "
                + $"{Formatting.Number(Math.Round(opening * 180 / Math.PI, 6))}°, so a line at that angle from one never meets the other. The angle has to be less "
                + $"than {Formatting.Number(Math.Round(180 - opening * 180 / Math.PI, 6))}° there.",
                shapes: [corner.First, corner.Second]);
        return distance * Math.Sin(radians) / Math.Sin(opening + radians);
    }

    // The length along a curved second edge, from the corner to where the chamfer's line first meets it
    private static double AlongCurve(double distance, Angle angle, (Vertex Corner, Edge First, Edge Second) corner, Point3D at, Vector3D u1, Vector3D u2)
    {
        // The line starts on the reference at the distance and turns from back along it toward the other edge's side
        Point3D start = at + u1 * distance;
        Vector3D across = u2 - u1 * u2.Dot(u1);
        if (across.Magnitude < 1e-9)
            throw Failures.Expected(ModelingDiagnostics.NoSolution,
                $"The edges at the corner at {Formatting.Point(at)} leave it tangent to each other, so there is no corner there for a chamfer by an angle.",
                shapes: [corner.First, corner.Second]);
        Vector3D direction = -u1 * Math.Cos(angle.Radians) + across.Normalized() * Math.Sin(angle.Radians);
        double reach = 4 * (corner.First.Length + corner.Second.Length + distance);
        Edge line = ShapeBuilders.LineEdge(start, start + direction * reach);
        var hits = line.FindIntersections(corner.Second)
                       .Where(p => p.DistanceTo(at) > Constants.Tolerance && p.DistanceTo(start) > Constants.Tolerance)
                       .OrderBy(p => p.DistanceTo(start)).ToList();
        if (hits.Count == 0)
            throw Failures.Expected(ModelingDiagnostics.NoSolution,
                $"A chamfer at {Formatting.Number(angle.Degrees)}° from its edge can't be built at the corner at {Formatting.Point(at)}: the line at that "
                + $"angle from {Formatting.Number(distance)} along the reference edge never meets the curved edge beside it.",
                shapes: [corner.First, corner.Second]);
        Edge other = corner.Second;
        bool fromStart = other.PositionAt(0).DistanceTo(at) <= other.PositionAt(1).DistanceTo(at);
        Edge piece = fromStart ? other.Trim(0.0, hits[0]) : other.Trim(hits[0], 1.0);
        return piece.Length;
    }

    // The unit direction in which an edge leaves its end at a point: the tangent there, turned to run into the edge
    private static Vector3D Leaving(Edge edge, Point3D at)
    {
        bool atStart = edge.PositionAt(0).DistanceTo(at) <= edge.PositionAt(1).DistanceTo(at);
        double end = atStart ? 0 : 1, inside = atStart ? 0.25 : 0.75;
        Vector3D tangent = edge.TangentAt(end);
        return tangent.Dot(new Vector3D(at, edge.PositionAt(inside))) < 0 ? -tangent : tangent;
    }

    // A corner found again in a face a group of chamfers made: its vertex by position, and its edges by the ways they leave it
    private static (Vertex, Edge) Again(Face face, ShapeGraph graph, Point3D at, (Vector3D First, Vector3D Second) leaving)
    {
        // Exactly one vertex at the corner's place, with its two edges: otherwise the corners chamfered before took it away,
        // or two vertices sit there, and which is meant isn't known (OPS-A re-review, Rn1)
        var there = face.Vertices().Where(v => v.Point.DistanceTo(at) <= Constants.Tolerance).ToList();
        var edges = there.Count == 1
            ? graph.Ancestors(there[0], ShapeKind.Edge).Select(e => (Edge)e).DistinctBy(e => e, ShapeComparer<Edge>.Same).ToList()
            : [];
        if (edges.Count != 2)
            throw Failures.Expected(ModelingDiagnostics.ChamferFailed,
                $"The corner at {Formatting.Point(at)} wasn't found again after the corners of another angle were chamfered before it "
                + $"({(there.Count == 0 ? "no vertex is left there" : there.Count > 1 ? $"{there.Count} vertices are there" : "its vertex hasn't two edges")}): "
                + "chamfer the corners of each angle in a call of their own.",
                shapes: [face]);
        var vertex = there[0];
        Vector3D a = Leaving(edges[0], vertex.Point);
        return (vertex, a.Dot(leaving.First) >= a.Dot(leaving.Second) ? edges[0] : edges[1]);
    }
}

/// <summary>The kind of planar polygon a face is (<see cref="FaceExtensions"/>' <c>PolygonKind</c>).</summary>
public enum PolygonKind
{
    /// <summary>A planar face bounded by straight edges.</summary>
    Polygon,

    /// <summary>A polygon of four edges meeting at right angles.</summary>
    Rectangle,

    /// <summary>A rectangle whose four edges are the same length.</summary>
    Square,
}
