using System.Diagnostics.CodeAnalysis;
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
                    if (shapeEdges.Any(e => e.GeomType != GeometryKind.Line))
                    {
                        var corners = (self.IsEmpty ? OrientedBox.Empty : Kerf.Measurement.MeasureOperations.OrientedBounds(self, optimal: false).ValueOrFailure()).DistinctCorners;
                        edges = edges.Concat(Enumerable.Range(0, 4).Select(i => Edge.MakeLine(corners[i], corners[(i + 1) % 4])));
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

        /// <summary>The kind of planar face: "POLYGON", "RECTANGLE" or "SQUARE"; null for others.</summary>
        public string? Geometry
        {
            get
            {
                if (self.IsEmpty || !self.TryGetPlane(out _))
                    return null;
                var flat = Frame3D.Of(self).ToLocalCoordinates(self);
                var flatEdges = flat.Edges();
                if (!flatEdges.All(e => e.GeomType == GeometryKind.Line))
                    return null;
                var result = "POLYGON";
                if (flatEdges.Count == 4)
                {
                    var pairs = flat.Vertices().Select(v => flatEdges.Where(e => e.Vertices().Contains(v, ShapeComparer<Vertex>.Same)).ToList()).ToList();
                    if (pairs.All(p => p[0].TangentAt(0).AngleTo(p[1].TangentAt(0)).Degrees == 90))
                    {
                        result = "RECTANGLE";
                        if (flatEdges.GroupBy(ShapeKey.Length).Count == 1)
                            result = "SQUARE";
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
        /// <c>IsPlanar</c>, a <c>Plane?</c>).
        /// </summary>
        public bool TryGetPlane([NotNullWhen(true)] out Frame3D? frame)
        {
            frame = null;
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
                if (self.GeomType != GeometryKind.Torus)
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
                switch (self.GeomType)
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
                if (self.GeomType != GeometryKind.Cone)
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
                throw new ArgumentException("orders must not be negative and must not both be zero");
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
                throw new ArgumentException($"point ({point.Describe()}) is {separation} from the face's surface");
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

        // The perimeter wire is the kernel's Face.OuterWire(), a result since 0.11 (kernel decision 42002): this layer's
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
        /// Whether a point lies on the face within a tolerance, its boundary included: the shorthand of the kernel's
        /// <c>IsOnFace</c>, whose result is a failure where the point can't be decided.
        /// </summary>
        /// <exception cref="ModelingException">It couldn't be decided (<see cref="MeasurementDiagnostics.ClassificationUnknown"/>):
        /// the kernel's <c>face.IsOnFace(point, tolerance)</c> gives that as a failed result.</exception>
        public bool IsInside(Point3D point, double tolerance = 1.0e-6) => TopoUtil.PointOnFace(self, point, tolerance);

        /// <summary>
        /// This face with holes cut by interior wires, which must lie wholly inside it. More efficient than a boolean; OCCT may
        /// fail if a wire runs the wrong way.
        /// </summary>
        public Face MakeHoles(IEnumerable<Wire> interiorWires)
        {
            var made = self.WithHoles(interiorWires.Select(w => w), checkResult: false);
            if (!made.TryGetValue(out var holed))
                throw Failures.Expected(ModelingDiagnostics.FaceFailed, "The inner wires can't be added as holes to the face.", made);
            return Failures.Valid(holed.Fix(), "The face with holes");
        }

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
        public Face Chamfer2D(double distance, double secondDistance, IEnumerable<Vertex> vertices, Edge? edge = null)
        {
            // The face's own MakeFillet2d, as build123d chamfered before it worked around OCCT's merging of a face's wires
            // (kernel decision 1474 keeps them apart)
            var list = vertices.Where(v => !v.IsEmpty).ToList();
            if (list.Count == 0)
                return self;
            var graph = ShapeGraph.Of(self);
            var corners = new List<(Edge, Edge)>();
            foreach (var v in list)
            {
                var edges = graph.Ancestors(v, ShapeKind.Edge);
                var (edge1, edge2) = Wire.OrderChamferEdges(edge, ((Edge)edges.First(),
                                                                   (Edge)edges.Last()));
                if (!edge1.IsEmpty && !edge2.IsEmpty)
                    corners.Add((edge1, edge2));
            }
            var built = Failures.Get(self.Chamfer2D(corners, distance, secondDistance, checkResult: false), () => "2D chamfer");
            var face = Failures.Valid(built.Shape.Fix(), "The 2D chamfer's result", "Try a smaller length.");
            if (!self.NormalAt().IsNear(face.NormalAt()))
                face = (Face)(-face);
            // The edges the chamfers trimmed are modified (OCCT's DescendantEdge); the builder answers nothing as generated
            var record = ModelHistory.FromAlgorithm(s => built.History.Modified(s), _ => [], [self], face);
            return (Face)face.MadeBy(record.WithModified(self, face));
        }

        /// <summary>This face with the given corners filleted.</summary>
        public Face Fillet2D(double radius, IEnumerable<Vertex> vertices) =>
            self.EditWires(vertices, (wire, inWire) => wire.Fillet2D(radius, inWire));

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
            var face = Face.Make(wires[0], wires.Skip(1));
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
                throw new ArgumentException("projection to a vertex is not supported");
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

    extension(Face)
    {

        /// <summary>A face on the plane, as large as OCCT's defaults allow (an infinite plane).</summary>
        public static Face FromPlane(Frame3D plane) => ShapeExtensions.MakePlaneFace(plane);

        // ---- Factories ----

        /// <summary>An edge extruded into a face.</summary>
        public static Face Extrude(Edge shape, Vector3D direction)
        {
            if (shape.IsEmpty)
                throw new ArgumentException("Can't extrude empty object");
            return (Face)TopoUtil.Extrude(shape, direction);
        }

        /// <summary>A Bézier surface from a 2D array of control points (up to 25 each way), rational with weights.</summary>
        public static Face MakeBezierSurface(IReadOnlyList<IReadOnlyList<Point3D>> points, IReadOnlyList<IReadOnlyList<double>>? weights = null)
        {
            if (points.Count < 2 || points[0].Count < 2)
                throw new ArgumentException("Give at least two control points, the start and the end.");
            if (points.Count > 25 || points[0].Count > 25)
                throw new ArgumentException("The maximum number of control points is 25");
            if (weights is { Count: > 0 } && (points.Count != weights.Count || points[0].Count != weights[0].Count))
                throw new ArgumentException("Give a weight for each control point.");
            var poles = FaceExtensions.Grid(points, p => p);
            BezierSurface bezier = weights is { Count: > 0 } ? new BezierSurface(poles, FaceExtensions.Grid(weights, w => w)) : new BezierSurface(poles);
            return Failures.Get(Face.FromSurface(bezier), () => "Bezier face");
        }

        /// <summary>A rectangle centred on the plane's origin (default XY).</summary>
        public static Face MakeRect(double width, double height, Frame3D? plane = null)
        {
            Frame3D planeFrame = plane ?? Frame3D.XY;
            var pln = new Plane3D(new CoordinateSystem(planeFrame));
            var bounds = (new Interval(-width * 0.5, width * 0.5), new Interval(-height * 0.5, height * 0.5));
            return Failures.Get(Face.FromSurface(new PlaneSurface(pln), bounds), () => "rectangle");
        }

        /// <summary>
        /// A possibly non-planar face bounded by a wire (or edges), optionally refined by points on the surface, with holes.
        /// </summary>
        /// <exception cref="ArgumentException">An edge of the exterior is empty, or there are none.</exception>
        /// <exception cref="ModelingException">The face can't be built, or isn't valid (<see cref="ModelingDiagnostics.FaceFailed"/>).</exception>
        public static Face MakeSurface(IEnumerable<Edge> exterior, IEnumerable<Point3D>? surfacePoints = null, IEnumerable<Wire>? interiorWires = null)
        {
            var edges = exterior.ToList();
            if (edges.Any(e => e.IsEmpty))
                throw new ArgumentException("exterior contains empty edges");
            // BRepOffsetAPI_MakeFilling(3, 15, 2, false, 1e-5, 1e-4, 0.01, 0.1, 8, 9): OCCT's defaults
            var boundaries = edges.Select(edge => new FillConstraint(edge, Continuity.C0)).ToList();
            var face = FaceExtensions.BuildFilling(boundaries, FillOptions.Default, "Error building non-planar face with provided exterior");
            var points = surfacePoints?.ToList();
            if (points is { Count: > 0 })
                face = FaceExtensions.BuildFilling(boundaries, FillOptions.Default with { Points = [.. points.Select(p => p)] },
                                    "Error building non-planar face with provided surface_points");
            if (interiorWires is not null)
            {
                var wires = interiorWires.ToList();
                if (wires.Count > 0)
                    face = FaceExtensions.AddSurfaceHoles(face, wires);
            }
            face = face.Fix();
            if (!face.IsValid)
                throw Failures.Expected(ModelingDiagnostics.FaceFailed, "The non-planar face made from the exterior isn't valid.", shapes: face);
            return face;
        }

        /// <inheritdoc cref="MakeSurface(IEnumerable{Edge}, IEnumerable{Point3D}?, IEnumerable{Wire}?)"/>
        public static Face MakeSurface(Wire exterior, IEnumerable<Point3D>? surfacePoints = null, IEnumerable<Wire>? interiorWires = null) =>
            Face.MakeSurface(exterior.Edges(), surfacePoints, interiorWires);

        /// <summary>
        /// A spline surface approximating a 2D array of points: the first index is v, the second u, in the face's parameters.
        /// <paramref name="smoothing"/> weights raise the maximum degree to at least 6.
        /// </summary>
        public static Face MakeSurfaceFromArrayOfPoints(IReadOnlyList<IReadOnlyList<Point3D>> points, double tolerance = 1e-2,
                                                        (double, double, double)? smoothing = null, int minDegree = 1, int maxDegree = 3)
        {
            var array = FaceExtensions.Grid(points, p => p);
            var options = smoothing is var (w1, w2, w3)
                // The smoothing asks for C2, whose Jacobi basis needs a degree of at least 6 (OCCT 8)
                ? new ApproximationOptions { Smoothing = (w1, w2, w3), MaxDegree = Math.Max(maxDegree, 6), Continuity = Continuity.C2, Tolerance = tolerance }
                : new ApproximationOptions { MinDegree = minDegree, MaxDegree = maxDegree, Continuity = Continuity.C2, Tolerance = tolerance };
            if (!BSplineSurface.Approximate(array, options).TryGetValue(out var surface))
                throw Failures.Expected(ModelingDiagnostics.SplineFailed, "No B-spline surface approximates the points.");
            return Failures.Get(Face.FromSurface(surface), () => "B-spline face");
        }

        /// <summary>A ruled surface between two edges.</summary>
        public static Face MakeSurfaceFromCurves(Edge edge1, Edge edge2) =>
            (Face)(Failures.Get(Sweeps.Ruled(edge1, edge2), () => "ruled surface").Shape);

        /// <summary>A ruled surface between two wires with the same number of edges: a face, or a shell of several.</summary>
        public static Shape MakeSurfaceFromCurves(Wire wire1, Wire wire2) =>
            (Failures.Get(Sweeps.Ruled(wire1, wire2), () => "ruled surface").Shape);

        /// <summary>
        /// A possibly non-planar patch bounded by edges, each optionally tangent (or curvature) continuous with a support face,
        /// optionally refined by points on the surface.
        /// </summary>
        /// <exception cref="ArgumentException">No edge constraints are given.</exception>
        /// <exception cref="ModelingException">The patch can't be built, or isn't valid (<see cref="ModelingDiagnostics.FaceFailed"/>).</exception>
        public static Face MakeSurfacePatch(IEnumerable<(Edge Edge, Face Face, Continuity Continuity)>? edgeFaceConstraints = null,
                                            IEnumerable<Edge>? edgeConstraints = null, IEnumerable<Point3D>? pointConstraints = null)
        {
            // The modelling layer's levels, C0, C1 and C2, as the fill's: positional, tangent and curvature (before 0.11
            // Kerf.Modeling's own ContinuityLevel; the others are refused)
            static Continuity Continuity(Continuity c) => ContinuityLevels.Checked(c, "edgeFaceConstraints") switch
            {
                Kerf.Geometry.Continuity.C0 => global::Kerf.Geometry.Continuity.C0,
                Kerf.Geometry.Continuity.C1 => global::Kerf.Geometry.Continuity.G1,
                _ => global::Kerf.Geometry.Continuity.G2,
            };
            var boundaries = new List<FillConstraint>();
            foreach (var (edge, face, continuity) in edgeFaceConstraints ?? [])
                boundaries.Add(new FillConstraint(edge, Continuity(continuity)) { AdjacentFace = face });
            foreach (var edge in edgeConstraints ?? [])
                boundaries.Add(new FillConstraint(edge, global::Kerf.Geometry.Continuity.C0));
            var options = FillOptions.Default with { Points = [.. (pointConstraints ?? []).Select(p => p)] };
            var result = FaceExtensions.BuildFilling(boundaries, options, "Error building non-planar face with provided constraints").Fix();
            if (!result.IsValid || result.IsEmpty)
                throw Failures.Expected(ModelingDiagnostics.FaceFailed, "The non-planar face made from the constraints isn't valid, or is empty.");
            return result;
        }

        /// <summary>An edge revolved through <paramref name="angle"/> about an axis.</summary>
        public static Face Revolve(Edge profile, Angle angle, Axis3D axis)
        {
            var ax1 = axis;
            // On a copy of the profile, as build123d revolves (BRepPrimAPI_MakeRevol with copy)
            var revolved = Failures.Get(profile.Revolve(ax1, angle, copyProfile: true), () => "revolve");
            return (Face)revolved.Shape;
        }

        /// <summary>The faces sewn together, as groups of contiguous faces.</summary>
        public static IReadOnlyList<ShapeList<Face>> SewFaces(IEnumerable<Face> faces)
        {
            var sewn = TopoUtil.SewFaces(faces.Select(f => (Shape)f));
            var groups = new List<ShapeList<Face>>();
            foreach (var top in TopoUtil.TopLevelShapes(sewn))
            {
                groups.Add(top.Type switch
                {
                    ShapeKind.Face => [(Face)top],
                    ShapeKind.Shell => top.Faces(),
                    ShapeKind.Solid => new ShapeList<Face>(TopoUtil.Entities(top, ShapeKind.Face).Select(f => (Face)f)),
                    _ => throw Failures.Expected(ModelingDiagnostics.FaceFailed, $"Sewing the faces made a {TopoUtil.TypeName(top)}, not faces or shells.", shapes: top),
                });
            }
            return groups;
        }

        /// <summary>A one-edge profile swept along a one-edge path (see <c>Shell.Sweep</c> for more edges).</summary>
        public static Face Sweep(Shape profile, Shape path, TransitionMode transition = Kerf.Construction.TransitionMode.Transformed)
        {
            if (profile.Edges().Count != 1 || path.Edges().Count != 1)
                throw new ArgumentException("Use Shell.sweep for multi Edge objects");
            var profileWire = Wire.Make([profile.SingleEdge()]);
            var pathWire = Wire.Make([path.SingleEdge()]);
            // BRepOffsetAPI_MakePipeShell's defaults (corrected Frenet), not closed into a solid
            var options = new SweepOptions { MakeSolid = false, Transition = FaceExtensions.TransitionMode(transition) };
            var built = Failures.GetWarned(Sweeps.Sweep(profileWire, pathWire, options), () => "sweep");
            // The pipe builds a shell holding the one face
            var swept = TopoUtil.Downcast(built.Shape);
            var result = swept.IsFace() ? (Face)swept
                                        : (Face)TopoUtil.Entities(swept, ShapeKind.Face).Single();
            return result.Clean();
        }
    }



    extension(Face)
    {
        /// <summary>
        /// A face bounded by a closed wire, with optional holes. It lies on <paramref name="surface"/>'s surface (used
        /// untrimmed, where that face places it), or on the plane the wires lie in when no surface is given. The wires must
        /// lie on the surface; they aren't projected onto it.
        /// </summary>
        /// <exception cref="ArgumentException">A wire isn't closed, or the surface is empty.</exception>
        /// <exception cref="ModelingException">The wires aren't planar (without a surface), <see cref="ModelingDiagnostics.NotPlanar"/>;
        /// or they bound no single face, or don't lie on the surface, <see cref="ModelingDiagnostics.FaceFailed"/>.</exception>
        public static Face Make(Wire outerWire, IEnumerable<Wire>? innerWires = null, Face? surface = null) => FaceExtensions.MakeFromWires(outerWire, innerWires, surface);
    }


    private static Face MakeFromWires(Wire outerWire, IEnumerable<Wire>? innerWires, Face? surface)
    {
        var inner = innerWires?.Select(w => w).ToList() ?? [];
        if (!outerWire.IsClosed || inner.Any(w => !w.IsClosed))
            throw new ArgumentException("Face can only be created with closed wires");
        if (surface is null)
            return TopoUtil.MakeFaceFromWires(outerWire, inner);
        if (surface.Value.IsEmpty)
            throw new ArgumentException("Can't build a face on an empty surface");
        return TopoUtil.MakeFaceOnSurface(surface.Value, outerWire, inner);
    }

    internal static Face FromTopoFace(Face face) => face;

    // Rows of values as a grid, each row as long as the first
    private static Grid<TOut> Grid<TIn, TOut>(IReadOnlyList<IReadOnlyList<TIn>> rows, Func<TIn, TOut> convert)
    {
        int columns = rows[0].Count;
        var values = new TOut[rows.Count * columns];
        for (int i = 0; i < rows.Count; i++)
            for (int j = 0; j < rows[i].Count; j++)
                values[i * columns + j] = convert(rows[i][j]);
        return new Grid<TOut>(values, rows.Count, columns);
    }

    private static Face BuildFilling(IReadOnlyList<FillConstraint> boundaries, FillOptions options, string error)
    {
        // OCCT's filling of no boundary isn't done; the kernel's refuses the argument
        if (boundaries.Count == 0)
            throw new ArgumentException(error);
        // The callers fix the face and check it
        var filled = Surfaces.Fill(boundaries, options with { CheckResult = false });
        if (!filled.TryGetValue(out var face))
            throw Failures.Expected(ModelingDiagnostics.FaceFailed, error, filled.Diagnostics);
        return face.Shape;
    }

    private static Face AddSurfaceHoles(Face surfaceFace, IEnumerable<Wire> interiorWires)
    {
        var holes = new List<Wire>();
        foreach (var wire in interiorWires)
        {
            if (wire.IsEmpty)
                throw new ArgumentException("An inner wire is empty.");
            holes.Add(wire);
        }
        // The caller fixes the face and checks it
        var made = surfaceFace.WithHoles(holes, checkResult: false);
        if (!made.TryGetValue(out var face))
            throw Failures.Expected(ModelingDiagnostics.FaceFailed, "The inner wires can't be added as holes to the non-planar face.", made);
        return face;
    }

    internal static global::Kerf.Construction.TransitionMode TransitionMode(TransitionMode transition) => transition switch
    {
        Kerf.Construction.TransitionMode.Transformed => global::Kerf.Construction.TransitionMode.Transformed,
        Kerf.Construction.TransitionMode.RoundCorner => global::Kerf.Construction.TransitionMode.RoundCorner,
        _ => global::Kerf.Construction.TransitionMode.RightCorner,
    };
}
