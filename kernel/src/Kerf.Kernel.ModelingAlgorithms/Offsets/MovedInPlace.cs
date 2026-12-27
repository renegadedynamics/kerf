// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Intersection;
using Kerf.Engine.Offsets;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Some faces of a solid moved along their normals where the solid keeps its faces, edges and corners and only their places change
/// (decision 86601): the moved faces go onto their surfaces' offsets, the corners and edges on them are found again where the
/// surfaces now meet, and the edges that end at such a corner are run on or cut back along their own curves. Every other face, edge
/// and corner is the solid's own, not made again, so features clear of the move can't be harmed by it.
/// </summary>
/// <remarks>
/// <para>Each corner is followed from where it was to where it is, the faces moved a step at a time, by Newton's method on the surfaces
/// that meet there, and so are points along each edge between two surfaces, so that the edge is the one that was there and not
/// another crossing of the same two surfaces. Where the two surfaces meet in a line or a conic the edge is that; otherwise it is a
/// cubic spline through points on both surfaces, as many as hold it within half the linear tolerance of them.</para>
/// <para>Where an edge closes up or turns round on the way, or anything can't be found, nothing is made (<see cref="Why"/>): the solid then
/// has other faces or edges than it had, which is <see cref="MakeOffset"/>'s to build. What is made isn't checked here: a face moved
/// past a hole beside it, say, is found by the validity check, and one through another face by <see cref="MovedFacesMeet"/>.</para>
/// </remarks>
internal sealed class MovedInPlace : History.IAlgorithm
{
    // How near the surfaces a point found must lie, and how near them a spline must run between its points
    private const double Exact = 1e-9, Fit = 0.5 * Tolerances.Linear;

    private static readonly BrepBuilder Builder = new();

    private readonly Shape _solid;
    private readonly double _distance;
    private readonly HashSet<Shape> _moved;
    private readonly Dictionary<Shape, Face> _own = new(ShapeHasher.Instance);      // the solid's faces, as they lie in it
    private readonly Dictionary<Shape, List<Face>> _facesOfEdge = new(ShapeHasher.Instance), _facesOfVertex = new(ShapeHasher.Instance);
    private readonly Dictionary<Shape, List<Edge>> _edgesOfVertex = new(ShapeHasher.Instance);
    private readonly Dictionary<Shape, Sheet> _sheets = new(ShapeHasher.Instance);
    private readonly Dictionary<Shape, Corner> _corners = new(ShapeHasher.Instance);
    private readonly Dictionary<Shape, Side> _sides = new(ShapeHasher.Instance);
    private readonly Dictionary<Shape, Shape> _images = new(ShapeHasher.Instance);

    private Side? _side;        // the edge being worked on, and the corner, to say where it stopped
    private Corner? _corner;

    private sealed class NotInPlace(string why) : Exception(why);

    private MovedInPlace(Shape solid, IEnumerable<Face> moved, double distance)
    {
        _solid = solid;
        _distance = distance;
        _moved = new HashSet<Shape>(moved.Select(static f => (Shape)f), ShapeHasher.Instance);
        foreach (Face face in solid.AllFaces())
        {
            _own.TryAdd(face, face);
            foreach (Edge edge in face.AllEdges())
            {
                Add(_facesOfEdge, edge, face);
                foreach (Vertex vertex in edge.AllVertices())
                {
                    Add(_facesOfVertex, vertex, face);
                    Add(_edgesOfVertex, vertex, edge);
                }
            }
            // A corner of no edge, as a Boolean leaves in a face that something only touches
            foreach (Shape vertex in face.AsShape().Children.Where(static c => c.Type == ShapeKind.Vertex))
            {
                Add(_facesOfVertex, vertex, face);
                _edgesOfVertex.TryAdd(vertex, []);
            }
        }

        static void Add<T>(Dictionary<Shape, List<T>> map, Shape key, T value) where T : struct, IShape<T>
        {
            if (!map.TryGetValue(key, out List<T>? list))
            {
                map[key] = list = [];
            }
            if (!list.Any(o => o.AsShape().IsSame(value.AsShape())))
            {
                list.Add(value);
            }
        }
    }

    /// <summary>The surface a face is on once moved by <paramref name="distance"/> out of the solid; null where that closes up.</summary>
    internal static Surface? SurfaceAt(Face face, double distance)
    {
        try
        {
            var sheet = new Sheet(face, moves: true);
            sheet.MoveTo(distance);
            return sheet.Now;
        }
        catch (NotInPlace)
        {
            return null;
        }
    }

    /// <summary>The solid with its faces moved, or null where it can't be made with the faces, edges and corners it has.</summary>
    public Solid? Solid { get; private set; }

    /// <summary>Why it couldn't be made, naming the faces it stopped at.</summary>
    public string? Why { get; private set; }

    /// <summary><paramref name="solid"/> with <paramref name="moved"/> of its faces moved by <paramref name="distance"/>.</summary>
    public static MovedInPlace Make(Shape solid, IEnumerable<Face> moved, double distance)
    {
        var made = new MovedInPlace(solid, moved, distance);
        try
        {
            made.Build();
        }
        catch (NotInPlace e)
        {
            made.Why = e.Message + made.Where();
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            made.Why = "a surface or curve couldn't be read";
        }
        return made;
    }

    private string Where()
    {
        Shape[] faces = [.. (_corner?.Sheets ?? _side?.Sheets ?? []).Select(static s => (Shape)s.Face)];
        string named = string.Join(faces.Length == 2 ? " and " : ", ", faces.Select(OffsetReach.Describe));
        return faces.Length == 0 ? "" : $" ({(_corner is not null ? "the corner of" : faces.Length == 1 ? "the seam of" : "the edge between")} {named})";
    }

    bool History.IAlgorithm.IsDeleted(in Shape s) => false;

    IEnumerable<Shape> History.IAlgorithm.Modified(in Shape s) => _images.TryGetValue(s, out Shape image) ? [image] : [];

    IEnumerable<Shape> History.IAlgorithm.Generated(in Shape s) => [];

    private void Build()
    {
        // The corners on the moved faces, and the edges that end at one, as they are
        foreach (Face face in _moved.Select(static s => ShapeCasts.Face(s)))
        {
            foreach (Vertex vertex in face.AllVertices())
            {
                _corners.TryAdd(vertex, new Corner(vertex.Point));
            }
        }
        foreach (Shape vertex in _corners.Keys)
        {
            foreach (Edge edge in _edgesOfVertex[vertex])
            {
                if (!_sides.ContainsKey(edge))
                {
                    _sides.Add(edge, SideOf(ShapeCasts.Edge(edge.Oriented(Orientation.Forward))));
                }
            }
        }
        foreach ((Shape vertex, Corner corner) in _corners)
        {
            corner.Sheets = [.. _facesOfVertex[vertex].Select(SheetOf)];
            if (_edgesOfVertex[vertex].Count == 0)
            {
                corner.Lone = corner.Sheets.Length == 1 ? OnOne(corner.Began, corner.Sheets[0])
                    : throw new NotInPlace("two faces share a corner that no edge ends at");
            }
            foreach (Edge edge in _edgesOfVertex[vertex])
            {
                Side side = _sides[edge];
                if (side.Kind == SideKind.Kept && !side.Edge.IsDegenerate && IsAnalytic(side.Curve!))
                {
                    corner.Curves.Add(side);
                }
                else if (side.Kind == SideKind.Smooth)
                {
                    corner.Smooth.Add(side);
                }
                else if (side.Kind == SideKind.Pole)
                {
                    corner.Pole = side;
                }
            }
        }

        // Moved a step at a time
        int steps = _sides.Values.Where(static s => s.Kind != SideKind.Kept || !s.Edge.IsDegenerate).SelectMany(static s => s.Sheets).Concat(_corners.Values.SelectMany(static c => c.Sheets))
                                 .All(static s => s.Kind == typeof(PlaneSurface)) ? 1 : 8;
        for (int step = 1; step <= steps; step++)
        {
            foreach (Sheet sheet in _sheets.Values)
            {
                sheet.MoveTo(_distance * step / steps);
            }
            foreach (Corner corner in _corners.Values)
            {
                _corner = corner;
                corner.Was = corner.At;
                corner.At = corner.Lone is { } lone ? corner.Sheets[0].Now.Value(lone.X, lone.Y) : corner.Pole is { } pole ? pole.Sheets[0].Pole(pole.PoleV) : Found(corner);
            }
            _corner = null;
            foreach (Side side in _sides.Values.Where(static s => s.Kind == SideKind.Crossing))
            {
                _side = side;
                Follow(side);
            }
            _side = null;
        }

        foreach ((Shape vertex, Corner corner) in _corners)
        {
            Vertex made = default;
            Builder.MakeVertex(ref made, corner.At, Tolerances.Linear);
            _images.Add(vertex, made);
        }
        foreach (Side side in _sides.Values)
        {
            _side = side;
            Edge edge = Made(side);
            _images.Add(side.Edge, edge);
            if (side.Kind is SideKind.Kept or SideKind.Crossing)
            {
                KeepsItsSide(side, edge);
            }
        }
        _side = null;
        foreach (Sheet sheet in _sheets.Values)
        {
            _images.TryAdd(sheet.Face, Made(sheet));
        }

        // The rest as it was, about the faces made
        // (made forward and turned after: what is added to a reversed shape is turned with it)
        Shape solid = _solid.EmptyCopied().Oriented(Orientation.Forward);
        foreach (Shape shell in _solid.Oriented(Orientation.Forward).Children)
        {
            if (shell.Type != ShapeKind.Shell || !shell.AllFaces().Any(f => _images.ContainsKey(f)))
            {
                Builder.Add(solid, shell);
                continue;
            }
            Shape copy = shell.EmptyCopied().Oriented(Orientation.Forward);
            foreach (Shape face in shell.Oriented(Orientation.Forward).Children)
            {
                Builder.Add(copy, _images.TryGetValue(face, out Shape image) ? image.Oriented(face.Orientation) : face);
            }
            copy.Closed(shell.ClosedFlag);
            copy = copy.Oriented(shell.Orientation);
            Builder.Add(solid, copy);
            _images.Add(shell, copy);
        }
        solid = solid.Oriented(_solid.Orientation);
        _images.Add(_solid, solid);
        Solid = ShapeCasts.Solid(solid);
    }

    // ------------------------------------------------------------------------------------------------ surfaces

    // A face's surface, the offset of it where the face moves
    private sealed class Sheet
    {
        private readonly Surface _own;      // the face's, where it is
        private readonly double _way;       // 1 where its offset's way points out of the solid, or -1
        private readonly bool _moves;
        private readonly double _u0, _u1, _v0, _v1;
        private Surface _now;

        public Sheet(Face face, bool moves)
        {
            // Forward, or a seam's two curves on it would change places
            Face = ShapeCasts.Face(face.Oriented(Orientation.Forward));
            _own = Tool.Surface(face) ?? throw new NotInPlace("a face has no surface");
            while (_own is TrimmedSurface trimmed)
            {
                _own = trimmed.BasisSurface;
            }
            Kind = _own.GetType();
            _now = _own;
            _moves = moves;
            _way = face.Orientation == Orientation.Reversed ? -1 : 1;
            if (_own is ConicalSurface cone)
            {
                // A cone's offset is taken along its normal in a right-handed frame on its own side of its point; in a left-handed one, or
                // past the point, the normal is the other way. The other surfaces' offsets look at their frames themselves
                Engine.Topology.Tools.BrepTools.UVBounds(Face, out _, out _, out double low, out double high);
                double wide = cone.ReferenceRadius + (low + high) / 2 * Math.Sin(cone.SemiAngle.Radians);
                _way *= wide < 0 == cone.CoordinateSystem.IsRightHanded ? -1 : 1;
            }
            _own.ParameterBounds(out _u0, out _u1, out _v0, out _v1);
            Elementary = _own is PlaneSurface or CylindricalSurface or ConicalSurface or SphericalSurface or ToroidalSurface;
            UPeriod = _own.IsUPeriodic ? _own.UPeriod : 0;
            VPeriod = _own.IsVPeriodic ? _own.VPeriod : 0;
        }

        public Face Face { get; }

        public Type Kind { get; }

        public bool Moves => _moves;

        public bool Elementary { get; }

        public double UPeriod { get; }

        public double VPeriod { get; }

        public Surface Now => _now;

        public void MoveTo(double distance)
        {
            if (!_moves)
            {
                return;
            }
            _now = Engine.Offsets.BRepOffset.Surface(_own, distance * _way, out OffsetStatus status);
            if (status != OffsetStatus.Good || _now is null || Elementary && _now.GetType() != Kind)
            {
                throw new NotInPlace("a moved face's surface closes up");
            }
        }

        // The point of the surface nearest a point, from one near it, and the normal there
        public Point3D Foot(in Point3D at, ref Point2D uv, out Vector3D normal)
        {
            double u = uv.X, v = uv.Y;
            switch (_now)
            {
                case PlaneSurface s:
                    ElSLib.Parameters(s.Plane, at, out u, out v);
                    break;
                case CylindricalSurface s:
                    ElSLib.Parameters(s.Cylinder, at, out u, out v);
                    break;
                case ConicalSurface s:
                    ElSLib.Parameters(s.Cone, at, out u, out v);
                    // Moved past its frame's origin, its half-angle turns about, and so does which side of its point is which
                    var before = (ConicalSurface)_own;
                    double sin = Math.Sin(s.SemiAngle.Radians), was = Math.Sin(before.SemiAngle.Radians);
                    if ((s.ReferenceRadius + v * sin) * (before.ReferenceRadius + uv.Y * was) * sin * was <= 0)
                    {
                        throw new NotInPlace("an edge or a corner reaches a cone's point");
                    }
                    break;
                case SphericalSurface s:
                    ElSLib.Parameters(s.Sphere, at, out u, out v);
                    break;
                case ToroidalSurface s:
                    ElSLib.Parameters(s.Torus, at, out u, out v);
                    break;
                default:
                    for (int i = 0; i < 20; i++)
                    {
                        _now.D1(u, v, out Point3D p, out Vector3D pu, out Vector3D pv);
                        var way = new Vector3D(p, at);
                        double a = pu.Dot(pu), b = pu.Dot(pv), c = pv.Dot(pv), e = way.Dot(pu), f = way.Dot(pv), det = a * c - b * b;
                        if (!(det > 1e-20 * a * c))
                        {
                            throw new NotInPlace("a surface has no normal where an edge or a corner goes");
                        }
                        double du = (c * e - b * f) / det, dv = (a * f - b * e) / det;
                        u += du;
                        v += dv;
                        if (UPeriod == 0)
                        {
                            u = Math.Clamp(u, _u0, _u1);
                        }
                        if (VPeriod == 0)
                        {
                            v = Math.Clamp(v, _v0, _v1);
                        }
                        if ((pu * du + pv * dv).Magnitude < 1e-3 * Exact)
                        {
                            break;
                        }
                    }
                    break;
            }
            uv = new Point2D(Near(u, uv.X, UPeriod), Near(v, uv.Y, VPeriod));
            _now.D1(uv.X, uv.Y, out Point3D foot, out Vector3D su, out Vector3D sv);
            normal = su.Cross(sv);
            double size = normal.Magnitude;
            if (!(size > 1e-12 * Math.Max(su.MagnitudeSquared, sv.MagnitudeSquared)))
            {
                throw new NotInPlace("a surface has no normal where an edge or a corner goes");
            }
            normal = normal / size;
            return foot;
        }

        // How far a point is off the surface as it was, or as it is, signed: from a foot near uv where it is no elementary one; none
        // where the surface ends short of the point
        public double? Off(in Point3D at, bool before, ref Point2D uv)
        {
            Surface surface = before ? _own : _now;
            if (!Elementary)
            {
                Surface held = _now;
                _now = surface;
                try
                {
                    var way = new Vector3D(Foot(at, ref uv, out Vector3D across), at);
                    double off = way.Dot(across);
                    return (way - across * off).Magnitude <= Tolerances.Linear + 1e-3 * Math.Abs(off) ? off : null;
                }
                finally
                {
                    _now = held;
                }
            }
            double u, v;
            switch (surface)
            {
                case PlaneSurface s:
                    ElSLib.Parameters(s.Plane, at, out u, out v);
                    break;
                case CylindricalSurface s:
                    ElSLib.Parameters(s.Cylinder, at, out u, out v);
                    break;
                case ConicalSurface s:
                    ElSLib.Parameters(s.Cone, at, out u, out v);
                    break;
                case SphericalSurface s:
                    ElSLib.Parameters(s.Sphere, at, out u, out v);
                    break;
                default:
                    ElSLib.Parameters(((ToroidalSurface)surface).Torus, at, out u, out v);
                    break;
            }
            surface.D1(u, v, out Point3D foot, out Vector3D pu, out Vector3D pv);
            Vector3D normal = pu.Cross(pv);
            return normal.Magnitude > 0 ? new Vector3D(foot, at).Dot(normal) / normal.Magnitude : 0;
        }

        private static double Near(double value, double to, double period) => period > 0 ? value + period * Math.Round((to - value) / period) : value;

        // The way across the parameters a curve on the surface takes, from the way it takes in space
        public Vector2D Along(Point2D uv, in Vector3D way)
        {
            _now.D1(uv.X, uv.Y, out _, out Vector3D pu, out Vector3D pv);
            double a = pu.Dot(pu), b = pu.Dot(pv), c = pv.Dot(pv), e = way.Dot(pu), f = way.Dot(pv), det = a * c - b * b;
            return new Vector2D((c * e - b * f) / det, (a * f - b * e) / det);
        }

        // Where the surface comes to a point: a sphere's pole, a cone's apex
        public Point3D Pole(double v)
        {
            if (_now is ConicalSurface cone)
            {
                return cone.Apex;
            }
            return _now is SphericalSurface ? _now.Value(0, v) : throw new NotInPlace("a moved face comes to a point that isn't a cone's or a sphere's");
        }

        public double PoleV(double v) => _now is ConicalSurface cone ? -cone.ReferenceRadius / Math.Sin(cone.SemiAngle.Radians) : v;
    }

    private Sheet SheetOf(Face face)
    {
        if (!_sheets.TryGetValue(face, out Sheet? sheet))
        {
            _sheets.Add(face, sheet = new Sheet(_own[face], _moved.Contains(face)));
        }
        return sheet;
    }

    // ------------------------------------------------------------------------------------------------ corners

    private sealed class Corner(Point3D at)
    {
        public Point3D At = at, Was = at;
        public Point3D Began { get; } = at;
        public Sheet[] Sheets = [];
        public List<Side> Curves { get; } = [];     // the edges of faces that stay, that it stays on
        public List<Side> Smooth { get; } = [];     // the edges it stays on where they have no crossing surfaces to say so
        public Side? Pole;
        public Point2D? Lone;                       // where on its one face it lies, if no edge ends at it: it goes along the normal
        public Dictionary<Sheet, Point2D> Uv { get; } = [];
    }

    // A corner where the surfaces that meet there now meet, near where it was
    private Point3D Found(Corner corner)
    {
        var rows = new List<(Vector3D Normal, double Off)>();
        return Newton(corner.At, rows, at =>
        {
            foreach (Sheet sheet in corner.Sheets)
            {
                if (!corner.Uv.TryGetValue(sheet, out Point2D uv))
                {
                    uv = UvAt(sheet, corner.Was);
                }
                Point3D foot = sheet.Foot(at, ref uv, out Vector3D normal);
                corner.Uv[sheet] = uv;
                rows.Add((normal, new Vector3D(at, foot).Dot(normal)));
            }
            foreach (Side side in corner.Curves)
            {
                (Point3D foot, Vector3D tangent) = CurveFoot(side.Curve!, at);
                Vector3D a = Across(tangent), b = tangent.Cross(a);
                rows.Add((a, new Vector3D(at, foot).Dot(a)));
                rows.Add((b, new Vector3D(at, foot).Dot(b)));
            }
            foreach (Side side in corner.Smooth)
            {
                // The plane along the edge and square to its faces there
                rows.Add((side.Beside(corner.Was, out Point3D on), new Vector3D(at, on).Dot(side.Beside(corner.Was, out _))));
            }
        });
    }

    // The parameters of the point of a face's surface nearest a corner of it that no edge ends at
    private static Point2D OnOne(Point3D at, Sheet sheet)
    {
        var project = new ProjectPointOnSurface(at, sheet.Now);
        if (!project.IsDone || project.NbPoints() == 0)
        {
            throw new NotInPlace("a corner isn't on its face");
        }
        project.LowerDistanceParameters(out double u, out double v);
        return new Point2D(u, v);
    }

    // The point's parameters on a face's surface as it was: the face's own vertex, by an edge's curve on it
    private Point2D UvAt(Sheet sheet, Point3D at)
    {
        foreach (Edge edge in sheet.Face.AllEdges())
        {
            if (Tool.CurveOnSurface(edge, sheet.Face, out double first, out double last) is not { } curve || edge.IsDegenerate)
            {
                continue;
            }
            foreach (double t in new[] { first, last })
            {
                Point2D uv = curve.Value(t);
                if (Tool.Surface(sheet.Face)!.Value(uv.X, uv.Y).DistanceTo(at) < 10 * Math.Max(Tolerances.Linear, Tool.Tolerance(edge)))
                {
                    return uv;
                }
            }
        }
        throw new NotInPlace("a corner isn't on its face");
    }

    private static Vector3D Across(Vector3D way)
    {
        Vector3D across = Math.Abs(way.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
        return way.Cross(across).Normalized();
    }

    // Newton's method: the least move that puts a point on every surface asked for, again until it's there
    private static Point3D Newton(Point3D at, List<(Vector3D Normal, double Off)> rows, Action<Point3D> ask)
    {
        double worst = double.PositiveInfinity;
        for (int i = 0; i < 40; i++)
        {
            rows.Clear();
            ask(at);
            double now = rows.Max(static r => Math.Abs(r.Off));
            double scale = 1 + Math.Abs(at.X) + Math.Abs(at.Y) + Math.Abs(at.Z);
            if (now <= 2e-15 * scale || now < Exact * Math.Max(1, 1e-3 * scale) && now >= 0.5 * worst)
            {
                return at;
            }
            worst = now;
            at += Least(rows);
        }
        return worst < Exact ? at : throw new NotInPlace("the surfaces that meet at an edge or a corner no longer meet near it");
    }

    // The least vector v with n · v = r for each row, by least squares; a way the rows say nothing of is left alone
    private static Vector3D Least(List<(Vector3D Normal, double Off)> rows)
    {
        // Orthonormal directions of the rows, the most telling first
        Span<Vector3D> basis = stackalloc Vector3D[3];
        int rank = 0;
        for (; rank < 3; rank++)
        {
            Vector3D best = default;
            double most = 1e-6;
            foreach ((Vector3D normal, _) in rows)
            {
                Vector3D left = normal;
                for (int k = 0; k < rank; k++)
                {
                    left -= basis[k] * left.Dot(basis[k]);
                }
                if (left.Magnitude > most)
                {
                    (best, most) = (left, left.Magnitude);
                }
            }
            if (most <= 1e-6)
            {
                break;
            }
            best = best / most;
            for (int k = 0; k < rank; k++)
            {
                best -= basis[k] * best.Dot(basis[k]);
            }
            basis[rank] = best / best.Magnitude;
        }
        // The normal equations in them
        Span<double> m = stackalloc double[12];
        foreach ((Vector3D normal, double off) in rows)
        {
            for (int i = 0; i < rank; i++)
            {
                double a = normal.Dot(basis[i]);
                for (int j = 0; j < rank; j++)
                {
                    m[i * 4 + j] += a * normal.Dot(basis[j]);
                }
                m[i * 4 + 3] += a * off;
            }
        }
        for (int i = 0; i < rank; i++)
        {
            int pivot = i;
            for (int r = i + 1; r < rank; r++)
            {
                pivot = Math.Abs(m[r * 4 + i]) > Math.Abs(m[pivot * 4 + i]) ? r : pivot;
            }
            for (int c = 0; c < 4; c++)
            {
                (m[i * 4 + c], m[pivot * 4 + c]) = (m[pivot * 4 + c], m[i * 4 + c]);
            }
            for (int r = 0; r < rank; r++)
            {
                double by = r == i ? 0 : m[r * 4 + i] / m[i * 4 + i];
                for (int c = i; c < 4 && by != 0; c++)
                {
                    m[r * 4 + c] -= by * m[i * 4 + c];
                }
            }
        }
        var way = new Vector3D(0, 0, 0);
        for (int i = 0; i < rank; i++)
        {
            way += basis[i] * (m[i * 4 + 3] / m[i * 4 + i]);
        }
        return way;
    }

    // ------------------------------------------------------------------------------------------------ edges

    private enum SideKind
    {
        Kept,       // between faces that stay: its own curve, run on or cut back
        Crossing,   // between two surfaces that cross, one moved at least
        Smooth,     // a moved face's seam, or between two moved faces that run into each other
        Pole,       // no length: at a moved face's point
    }

    private sealed class Side
    {
        public required Edge Edge;      // forward
        public required SideKind Kind;
        public required Sheet[] Sheets;
        public Curve3D? Curve;
        public double First, Last, PoleV;
        public Point3D[] Points = [];
        public Point2D[][] Uv = [];
        public double Sign;
        public Func<Point3D, (Vector3D Normal, Point3D On)>? Plane;

        // The normal of the plane it stays in at a corner of it, and a point of that
        public Vector3D Beside(Point3D at, out Point3D on)
        {
            (Vector3D normal, on) = Plane!(at);
            return normal;
        }
    }

    // What a curve is a part of
    private static Curve2D? Whole(Curve2D? curve)
    {
        while (curve is TrimmedCurve2D part)
        {
            curve = part.BasisCurve;
        }
        return curve;
    }

    // An edge's curve on one of its two faces, by the way it runs round that face: where the face closed up on itself along the edge before
    // it was cut there (a torus cut through the middle of its tube), the edge still has both its curves, and only one is where the face now is
    private static Curve2D? CurveOn(Edge edge, Sheet sheet, out double first, out double last)
    {
        foreach (Edge own in sheet.Face.AllEdges())
        {
            if (own.IsSame(edge))
            {
                return Tool.CurveOnSurface(own, sheet.Face, out first, out last);
            }
        }
        (first, last) = (0, 0);
        return null;
    }

    // Whether an edge runs forward round a face, as the face is on its surface
    private static bool RunsForward(Edge edge, Face face) =>
        face.Oriented(Orientation.Forward).AllEdges().First(e => e.IsSame(edge)).Orientation == Orientation.Forward;

    private Side SideOf(Edge edge)
    {
        List<Face> faces = _facesOfEdge[edge];
        Sheet[] sheets = [.. faces.Select(SheetOf)];
        bool moves = sheets.Any(static s => s.Moves);
        if (edge.IsDegenerate)
        {
            if (!moves)
            {
                throw new NotInPlace("a corner of a moved face is another face's point");
            }
            Curve2D at = Tool.CurveOnSurface(edge, sheets[0].Face, out double from, out _)!;
            return new Side { Edge = edge, Kind = SideKind.Pole, Sheets = sheets, PoleV = at.Value(from).Y };
        }
        Curve3D curve = Tool.Curve(edge, out double first, out double last) ?? throw new NotInPlace("an edge has no curve");
        while (curve is TrimmedCurve3D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        if (faces.Count > 2 || faces.Count == 1 && !Tool.IsClosed(edge, faces[0]))
        {
            throw new NotInPlace("an edge isn't between two faces");
        }
        if (!moves && (faces.Count == 1 || IsAnalytic(curve)))
        {
            return new Side { Edge = edge, Kind = SideKind.Kept, Sheets = sheets, Curve = curve, First = first, Last = last };
        }
        const int parts = 8;
        var points = new Point3D[parts + 1];
        var uv = new Point2D[sheets.Length][];
        for (int i = 0; i <= parts; i++)
        {
            points[i] = curve.Value(first + (last - first) * i / parts);
        }
        for (int s = 0; s < sheets.Length; s++)
        {
            Curve2D on = CurveOn(edge, sheets[s], out double from, out double to) ?? throw new NotInPlace("an edge has no curve on its face");
            uv[s] = [.. Enumerable.Range(0, parts + 1).Select(i => on.Value(from + (to - from) * i / parts))];
        }
        if (faces.Count == 1)
        {
            // A seam: it stays in the plane along it and the normals
            Sheet own = sheets[0];
            return new Side
            {
                Edge = edge, Kind = SideKind.Smooth, Sheets = sheets, Curve = curve, First = first, Last = last, Points = points, Uv = uv,
                Plane = at => PlaneAt(curve, first, last, own, uv[0], at),
            };
        }
        // Whether the two cross all along it
        double least = double.PositiveInfinity, most = 0, sign = 0;
        for (int i = 0; i <= parts; i++)
        {
            Point2D a = uv[0][i], b = uv[1][i];
            sheets[0].Foot(points[i], ref a, out Vector3D n1);
            sheets[1].Foot(points[i], ref b, out Vector3D n2);
            Vector3D cross = n1.Cross(n2);
            least = Math.Min(least, cross.Magnitude);
            most = Math.Max(most, cross.Magnitude);
            curve.D1(first + (last - first) * i / parts, out _, out Vector3D tangent);
            double side = Math.Sign(cross.Dot(tangent));
            sign = i == 0 ? side : side == sign ? sign : 0;
        }
        if (most < 1e-6 && sheets.All(static s => s.Moves))
        {
            return new Side
            {
                Edge = edge, Kind = SideKind.Smooth, Sheets = sheets, Curve = curve, First = first, Last = last, Points = points, Uv = uv,
                Plane = at => PlaneAt(curve, first, last, sheets[0], uv[0], at),
            };
        }
        if (!moves)
        {
            // With its points, where the two cross: a spline ends, and is made again where the edge runs on past there
            bool crosses = least > 1e-4 && sign != 0;
            return new Side
            {
                Edge = edge, Kind = SideKind.Kept, Sheets = sheets, Curve = curve, First = first, Last = last, Points = crosses ? points : [], Uv = crosses ? uv : [], Sign = sign,
            };
        }
        if (!(least > 1e-4) || sign == 0)
        {
            throw new NotInPlace("two faces run into each other along an edge that moves");
        }
        return new Side { Edge = edge, Kind = SideKind.Crossing, Sheets = sheets, Curve = curve, First = first, Last = last, Points = points, Uv = uv, Sign = sign };
    }

    // The plane through an edge's end, along the edge and the surface's normal there
    private static (Vector3D Normal, Point3D On) PlaneAt(Curve3D curve, double first, double last, Sheet sheet, Point2D[] uv, Point3D at)
    {
        bool start = curve.Value(first).DistanceTo(at) <= curve.Value(last).DistanceTo(at);
        curve.D1(start ? first : last, out Point3D on, out Vector3D tangent);
        Point2D p = start ? uv[0] : uv[^1];
        sheet.Now.D1(p.X, p.Y, out _, out Vector3D pu, out Vector3D pv);
        Vector3D normal = pu.Cross(pv).Cross(tangent);
        return normal.Magnitude > 0 ? (normal.Normalized(), on) : throw new NotInPlace("an edge has no way along it at its end");
    }

    // The points along an edge between two surfaces that cross, after a step: where they were, brought to the surfaces and moved with the ends
    private void Follow(Side side)
    {
        (Corner from, Corner to) = Ends(side);
        Point3D[] p = side.Points;
        int n = p.Length - 1;
        for (int i = 0; i <= n; i++)
        {
            p[i] = OnBoth(side, i, p[i]);
        }
        Vector3D first = new(p[0], from.At), last = new(p[n], to.At);
        for (int i = 0; i <= n; i++)
        {
            double part = (double)i / n;
            p[i] = i == 0 ? from.At : i == n ? to.At : p[i] + first * (1 - part) + last * part;
            p[i] = OnBoth(side, i, p[i]);
        }
    }

    private static Point3D OnBoth(Side side, int i, Point3D at) => OnBoth(side, at, ref side.Uv[0][i], ref side.Uv[1][i], out _);

    // The point on both of an edge's surfaces nearest one near it, and the way along them there
    private static Point3D OnBoth(Side side, Point3D at, ref Point2D a, ref Point2D b, out Vector3D tangent)
    {
        var rows = new List<(Vector3D Normal, double Off)>(2);
        Point2D p = a, q = b;
        at = Newton(at, rows, x =>
        {
            Point3D one = side.Sheets[0].Foot(x, ref p, out Vector3D n1), two = side.Sheets[1].Foot(x, ref q, out Vector3D n2);
            rows.Add((n1, new Vector3D(x, one).Dot(n1)));
            rows.Add((n2, new Vector3D(x, two).Dot(n2)));
        });
        (a, b) = (p, q);
        tangent = rows[0].Normal.Cross(rows[1].Normal) * side.Sign;
        return tangent.Magnitude > 1e-5 ? at : throw new NotInPlace("two faces run into each other along an edge that moves");
    }

    private (Corner From, Corner To) Ends(Side side)
    {
        Exploration.Vertices(side.Edge, out Vertex first, out Vertex last);
        return first.IsDefault || last.IsDefault ? throw new NotInPlace("an edge has no ends")
            : (_corners.TryGetValue(first, out Corner? a) ? a : new Corner(first.Point), _corners.TryGetValue(last, out Corner? b) ? b : new Corner(last.Point));
    }

    // An edge lies on one side of each other surface at its corners, where it did before: past one, the solid could as well end there
    // in a corner it hasn't (a pocket widened until its wall runs below its floor, through a bore the floor ends at)
    private void KeepsItsSide(Side side, Edge made)
    {
        // On through a corner of the same two faces, where only a seam ends
        var corners = new HashSet<Corner>();
        var open = new Stack<Side>([side]);
        var seen = new HashSet<Side> { side };
        while (open.TryPop(out Side? next))
        {
            foreach (Vertex vertex in next.Edge.AllVertices())
            {
                if (_corners.TryGetValue(vertex, out Corner? corner) && corners.Add(corner) && corner.Sheets.All(side.Sheets.Contains))
                {
                    foreach (Edge on in _edgesOfVertex[vertex])
                    {
                        if (_sides[on] is { } other && other.Sheets.Length == 2 && other.Sheets.All(side.Sheets.Contains) && seen.Add(other))
                        {
                            open.Push(other);
                        }
                    }
                }
            }
        }
        const int parts = 12;
        Curve3D now = Tool.Curve(made, out double from, out double to)!;
        Exploration.Vertices(side.Edge, out _, out Vertex end);
        var asked = new HashSet<Sheet>();
        foreach (Corner corner in corners)
        {
            // From the corner on, so that a foot on a free-form surface is followed from there
            bool back = _corners.TryGetValue(end, out Corner? last) && last == corner;
            foreach (Sheet third in corner.Sheets)
            {
                if (side.Sheets.Contains(third) || !asked.Add(third))
                {
                    continue;
                }
                Point2D uv = third.Elementary ? default : UvAt(third, corner.Began);
                Point2D at = uv;
                double was = 0;
                for (int i = 1; i < parts; i++)
                {
                    double off = third.Off(side.Curve!.Value(side.First + (side.Last - side.First) * (back ? parts - i : i) / parts), before: true, ref at) ?? 0;
                    was = i == 1 ? Math.Sign(off) : Math.Abs(off) > Tolerances.Linear && Math.Sign(off) == was ? was : 0;
                }
                at = uv;
                for (int i = 1; i < parts && was != 0; i++)
                {
                    if (third.Off(now.Value(from + (to - from) * (back ? parts - i : i) / parts), before: false, ref at) * was < -Tolerances.Linear)
                    {
                        throw new NotInPlace("an edge would run on through another of the faces at its corner");
                    }
                }
            }
        }
    }

    private static bool IsAnalytic(Curve3D curve) => curve is LineCurve3D or CircleCurve3D or EllipseCurve3D or HyperbolaCurve3D or ParabolaCurve3D;

    private static double? Parameter(Curve3D curve, in Point3D at) => curve switch
    {
        LineCurve3D c => ElCLib.Parameter(c.Line, at),
        CircleCurve3D c => ElCLib.Parameter(c.Circle, at),
        EllipseCurve3D c => ElCLib.Parameter(c.Ellipse, at),
        HyperbolaCurve3D c => ElCLib.Parameter(c.Hyperbola, at),
        ParabolaCurve3D c => ElCLib.Parameter(c.Parabola, at),
        _ => null,
    };

    private static (Point3D Foot, Vector3D Tangent) CurveFoot(Curve3D curve, Point3D at)
    {
        curve.D1(Parameter(curve, at)!.Value, out Point3D foot, out Vector3D tangent);
        return (foot, tangent.Normalized());
    }

    // ------------------------------------------------------------------------------------------------ what's made

    private Edge Made(Side side)
    {
        Exploration.Vertices(side.Edge, out Vertex first, out Vertex last);
        Vertex from = Image(first), to = Image(last);
        Edge edge = default;
        double t0, t1, tolerance = Tolerances.Linear;
        var onSheets = new List<(Sheet Sheet, Curve2D One, Curve2D? Two)>();
        switch (side.Kind)
        {
            case SideKind.Pole:
            {
                Sheet sheet = side.Sheets[0];
                Curve2D own = Tool.CurveOnSurface(side.Edge, sheet.Face, out t0, out t1)!;
                if (Whole(own) is not LineCurve2D line || Math.Abs(line.Line.Direction.Y) > 1e-9)
                {
                    throw new NotInPlace("a moved face comes to a point along no line of its parameters");
                }
                Builder.MakeEdge(ref edge);
                Builder.UpdateEdge(edge, new LineCurve2D(new Point2D(line.Line.Origin.X, sheet.PoleV(side.PoleV)), line.Line.Direction), sheet.Now, new Placement(), Tolerances.Linear);
                Builder.Range(edge, t0, t1);
                Builder.Degenerated(edge, true);
                return Ended(edge, from, to);
            }
            case SideKind.Kept when Range(side, first, last) is var (from0, to0):
            {
                (t0, t1) = (from0, to0);
                Builder.MakeEdge(ref edge, side.Curve, tolerance = Math.Max(tolerance, Tool.Tolerance(side.Edge)));
                foreach (Sheet sheet in side.Sheets)
                {
                    if (sheet.Kind == typeof(PlaneSurface))
                    {
                        continue;
                    }
                    Curve2D one = side.Sheets.Length == 1 ? Tool.CurveOnSurface(side.Edge, sheet.Face, out double a, out double b)! : CurveOn(side.Edge, sheet, out a, out b)!;
                    Curve2D? two = side.Sheets.Length == 1 ? Tool.CurveOnSurface(ShapeCasts.Edge(side.Edge.Oriented(Orientation.Reversed)), sheet.Face, out _, out _) : null;
                    // (a part that was copied has its lines trimmed)
                    if (Whole(one) is LineCurve2D whole && Whole(two) is null or LineCurve2D)
                    {
                        (one, two) = (whole, Whole(two));
                    }
                    if (one is LineCurve2D && two is null or LineCurve2D && Math.Abs(a - side.First) + Math.Abs(b - side.Last) < 1e-12 * (1 + Math.Abs(a) + Math.Abs(b))
                        || t0 >= side.First && t1 <= side.Last && a <= side.First && b >= side.Last)
                    {
                        onSheets.Add((sheet, one, two));
                    }
                    else
                    {
                        // A seam's two apart by the surface's period, as they were
                        Point2D start = one.Value(Math.Clamp(t0, a, b));
                        Curve2D run = On(side.Curve!, t0, t1, sheet, start);
                        onSheets.Add((sheet, run, two is null ? null : (Curve2D)run.Translated(new Vector2D(start, two.Value(Math.Clamp(t0, a, b))))));
                    }
                }
                break;
            }
            case SideKind.Smooth when side.Sheets.Length == 1:
            {
                (Curve3D curve, t0, t1, Curve2D one, Curve2D two) = Seam(side);
                Builder.MakeEdge(ref edge, curve, tolerance);
                onSheets.Add((side.Sheets[0], one, two));
                break;
            }
            default:
            {
                if (side.Kind == SideKind.Kept)
                {
                    Follow(side);
                }
                (Curve3D curve, t0, t1, tolerance) = side.Kind == SideKind.Smooth ? Between(side) : Crossing(side);
                Builder.MakeEdge(ref edge, curve, tolerance);
                for (int s = 0; s < 2; s++)
                {
                    if (side.Sheets[s].Kind != typeof(PlaneSurface))
                    {
                        onSheets.Add((side.Sheets[s], On(curve, t0, t1, side.Sheets[s], side.Uv[s][0]), null));
                    }
                }
                break;
            }
        }
        Builder.Range(edge, t0, t1);
        if (onSheets.Count == 2 && Of(onSheets[0].Sheet) is var its && ReferenceEquals(its.Surface, Of(onSheets[1].Sheet).Surface) && its.At.Equals(Of(onSheets[1].Sheet).At)
            && Tool.IsClosed(side.Edge, onSheets[0].Sheet.Face))
        {
            // Two faces of one surface that meet along its old seam: the edge has a curve for each on it, first the one of the face it runs
            // forward round. Written one after the other, the last would stand for both
            bool forward = RunsForward(side.Edge, onSheets[0].Sheet.Face);
            onSheets = [(onSheets[0].Sheet, onSheets[forward ? 0 : 1].One, onSheets[forward ? 1 : 0].One)];
        }
        foreach ((Sheet sheet, Curve2D one, Curve2D? two) in onSheets)
        {
            (Surface surface, Placement at) = Of(sheet);
            if (two is null)
            {
                Builder.UpdateEdge(edge, one, surface, at, tolerance);
            }
            else
            {
                Builder.UpdateEdge(edge, one, two, surface, at, tolerance);
            }
        }
        Builder.Range(edge, t0, t1);
        Builder.SameRange(edge, true);
        Builder.SameParameter(edge, true);
        return Ended(edge, from, to);

        Vertex Image(Vertex vertex) => ShapeCasts.Vertex(_images.TryGetValue(vertex, out Shape image) ? image : vertex.Oriented(Orientation.Forward));

        static Edge Ended(Edge edge, Vertex from, Vertex to)
        {
            Builder.Add(edge, from.Oriented(Orientation.Forward));
            Builder.Add(edge, to.Oriented(Orientation.Reversed));
            return edge;
        }
    }

    // The surface an edge's curve on a face is held against: the face's own where it stays
    private static (Surface Surface, Placement At) Of(Sheet sheet)
    {
        if (sheet.Moves)
        {
            return (sheet.Now, new Placement());
        }
        Surface surface = Tool.Surface(sheet.Face, out Placement at)!;
        return (surface, at);
    }

    // The part of its own curve an edge that stays now takes; null where it runs on past the curve's end and can be made again
    private (double, double)? Range(Side side, Vertex first, Vertex last)
    {
        double? t0 = _corners.TryGetValue(first, out Corner? from) ? At(from.At, side.First) : side.First;
        double? t1 = _corners.TryGetValue(last, out Corner? to) ? At(to.At, side.Last) : side.Last;
        return t0 is { } a && t1 is { } b ? Runs(a, b, side.Curve!.IsPeriodic ? side.Curve.Period : 0)
            : side.Points.Length > 0 ? null : throw new NotInPlace("an edge doesn't reach its corner along its own curve");

        double? At(Point3D at, double was)
        {
            double t = Parameter(side.Curve!, at) ?? Nearest(side.Curve!, at, was);
            if (side.Curve!.IsPeriodic)
            {
                t += side.Curve.Period * Math.Round((was - t) / side.Curve.Period);
            }
            return side.Curve.Value(t).DistanceTo(at) < Tolerances.Linear ? t : null;
        }

        static double Nearest(Curve3D curve, Point3D at, double t)
        {
            for (int i = 0; i < 40; i++)
            {
                curve.D1(t, out Point3D p, out Vector3D d);
                double by = new Vector3D(p, at).Dot(d) / d.MagnitudeSquared;
                double next = curve.IsPeriodic ? t + by : Math.Clamp(t + by, curve.FirstParameter, curve.LastParameter);
                if (Math.Abs(next - t) * d.Magnitude < 1e-3 * Exact)
                {
                    return next;
                }
                t = next;
            }
            return t;
        }
    }

    // A range that runs on from its start, or none
    private static (double, double) Runs(double t0, double t1, double period)
    {
        if (t1 - t0 <= Tolerances.Linear || period > 0 && t1 - t0 > period * (1 + 1e-12))
        {
            throw new NotInPlace("an edge closes up or turns round");
        }
        return (t0, t1);
    }

    // A moved face's seam, along the same line of its parameters
    private (Curve3D Curve, double First, double Last, Curve2D One, Curve2D Two) Seam(Side side)
    {
        Sheet sheet = side.Sheets[0];
        Curve2D? one = Tool.CurveOnSurface(side.Edge, sheet.Face, out double a, out _),
                 two = Tool.CurveOnSurface(ShapeCasts.Edge(side.Edge.Oriented(Orientation.Reversed)), sheet.Face, out _, out _);
        if (Whole(one) is not LineCurve2D first || Whole(two) is not LineCurve2D second)
        {
            throw new NotInPlace("a moved face's seam isn't a line of its parameters");
        }
        Direction2D way = first.Line.Direction;
        bool alongV = Math.Abs(way.X) < 1e-9;
        if (!alongV && Math.Abs(way.Y) > 1e-9 || way.Dot(second.Line.Direction) < 1 - 1e-9)
        {
            throw new NotInPlace("a moved face's seam isn't a line of its parameters");
        }
        Point2D start = first.Value(a), other = second.Value(a);
        Curve3D curve = alongV ? sheet.Now.UIsoCurve(start.X) : sheet.Now.VIsoCurve(start.Y);
        double sense = alongV ? Math.Sign(way.Y) : Math.Sign(way.X);
        (Corner from, Corner to) = Ends(side);
        double p0 = Along(from, side.Uv[0][0]), p1 = Along(to, side.Uv[0][^1]);
        double t0 = p0, t1 = p1;
        if (sense < 0)
        {
            (t0, t1) = (curve.ReversedParameter(p0), curve.ReversedParameter(p1));
            curve = curve.Reversed();
        }
        (t0, t1) = Runs(t0, t1, 0);
        // At t the parameter along the seam is p0 + sense (t - t0)
        double origin = p0 - sense * t0;
        LineCurve2D Line(Point2D through) => new(alongV ? new Point2D(through.X, origin) : new Point2D(origin, through.Y), way);
        return (curve, t0, t1, Line(start), Line(other));

        double Along(Corner corner, Point2D near)
        {
            if (corner.Pole is { } pole)
            {
                return sheet.PoleV(pole.PoleV);
            }
            sheet.Foot(corner.At, ref near, out _);
            return alongV ? near.Y : near.X;
        }
    }

    // The edge between two moved faces that run into each other: a line or an arc
    private (Curve3D Curve, double First, double Last, double Tolerance) Between(Side side)
    {
        (Corner from, Corner to) = Ends(side);
        int middle = side.Points.Length / 2;
        Point3D On(int i)
        {
            side.Sheets[0].Now.D0(side.Uv[0][i].X, side.Uv[0][i].Y, out Point3D p);
            return p;
        }
        Curve3D curve;
        double t0, t1;
        if (side.Curve is LineCurve3D)
        {
            (curve, t0, t1) = Line(from.At, to.At, side.Curve);
        }
        else if (side.Curve is CircleCurve3D)
        {
            // (by three points well apart, a whole circle's ends being one)
            bool closed = from == to || from.At.DistanceTo(to.At) < 1e-12;
            (curve, t0, t1) = Circle(On(0), On(closed ? 3 : middle), On(closed ? 6 : side.Points.Length - 1), from.At, to.At, closed);
        }
        else
        {
            throw new NotInPlace("two moved faces run into each other along a curve that isn't a line or a circle");
        }
        // On both surfaces
        for (int i = 0; i <= 8; i++)
        {
            Point3D p = curve.Value(t0 + (t1 - t0) * i / 8);
            for (int s = 0; s < 2; s++)
            {
                Point2D uv = side.Uv[s][i];
                if (side.Sheets[s].Foot(p, ref uv, out _).DistanceTo(p) > 0.1 * Tolerances.Linear)
                {
                    throw new NotInPlace("two moved faces part along the edge they share");
                }
            }
        }
        return (curve, t0, t1, Tolerances.Linear);
    }

    private (Curve3D, double, double) Line(Point3D from, Point3D to, Curve3D was)
    {
        was.D1(0, out _, out Vector3D way);
        double length = new Vector3D(from, to).Dot(way);
        (double t0, double t1) = Runs(0, length, 0);
        return (new LineCurve3D(from, new Direction3D(new Vector3D(from, to))), t0, t1);
    }

    private (Curve3D, double, double) Circle(Point3D a, Point3D b, Point3D c, Point3D from, Point3D to, bool closed)
    {
        Vector3D ab = new(a, b), ac = new(a, c);
        Vector3D normal = ab.Cross(ac);
        Vector3D toCenter = (normal.Cross(ab) * ac.MagnitudeSquared + ac.Cross(normal) * ab.MagnitudeSquared) / (2 * normal.MagnitudeSquared);
        Point3D center = a + toCenter;
        var circle = new Circle3D(new CoordinateSystem(center, new Direction3D(normal), new Direction3D(new Vector3D(center, from))).Frame, toCenter.Magnitude);
        (double t0, double t1) = Runs(0, closed ? 2 * Math.PI : ElCLib.Parameter(circle, to), 2 * Math.PI);
        return (new CircleCurve3D(circle), t0, t1);
    }

    // The edge where two surfaces cross, from one of its corners to the other: the line or conic they cross in, or a spline
    private (Curve3D Curve, double First, double Last, double Tolerance) Crossing(Side side)
    {
        Point3D[] p = side.Points;
        // It still runs the way it ran, all along
        for (int i = 0; i < p.Length; i++)
        {
            OnBoth(side, p[i], ref side.Uv[0][i], ref side.Uv[1][i], out Vector3D tangent);
            if (i > 0 && !(new Vector3D(p[i - 1], p[i]).Dot(tangent) > 0) || i < p.Length - 1 && !(new Vector3D(p[i], p[i + 1]).Dot(tangent) > 0))
            {
                throw new NotInPlace("an edge closes up or turns round");
            }
        }
        if (side.Sheets.All(static s => s.Kind == typeof(PlaneSurface)))
        {
            Curve3D line = new LineCurve3D(p[0], new Direction3D(new Vector3D(p[0], p[^1])));
            (double t0, double t1) = Runs(0, p[0].DistanceTo(p[^1]), 0);
            return (line, t0, t1, Tolerances.Linear);
        }
        foreach (Curve3D curve in Conics(side.Sheets[0].Now, side.Sheets[1].Now))
        {
            if (p.All(q => curve.Value(Parameter(curve, q)!.Value).DistanceTo(q) < 1e-2 * Tolerances.Linear))
            {
                return Fitted(curve, side);
            }
        }
        return Spline(side);
    }

    // The conic, from the edge's start, the way it runs
    private (Curve3D Curve, double First, double Last, double Tolerance) Fitted(Curve3D curve, Side side)
    {
        Point3D[] p = side.Points;
        double t0 = Parameter(curve, p[0])!.Value;
        curve.D1(t0, out _, out Vector3D way);
        if (way.Dot(new Vector3D(p[0], p[1])) < 0)
        {
            curve = curve.Reversed();
        }
        if (curve is CircleCurve3D circle)
        {
            CoordinateSystem at = new(circle.Circle.Frame);
            curve = new CircleCurve3D(new Circle3D(new CoordinateSystem(at.Origin, at.ZDirection, new Direction3D(new Vector3D(at.Origin, p[0]))).Frame, circle.Circle.Radius));
        }
        t0 = Parameter(curve, p[0])!.Value;
        double period = curve.IsPeriodic ? curve.Period : 0, t = t0;
        if (period > 0 && Math.Abs(t0 - period) < 1e-9)
        {
            t = t0 -= period;
        }
        // Along the points, so that the part of a closed curve is the one they run over
        for (int i = 1; i < p.Length; i++)
        {
            double next = Parameter(curve, p[i])!.Value;
            if (period > 0)
            {
                next += period * Math.Ceiling((t - next) / period);
            }
            t = next;
        }
        (Corner from, Corner to) = Ends(side);
        t = from == to && period > 0 ? t0 + period : t;
        (t0, t) = Runs(t0, t, period);
        return (curve, t0, t, Tolerances.Linear);
    }

    // The lines and conics two surfaces cross in, where they cross in such
    private static List<Curve3D> Conics(Surface one, Surface two)
    {
        var found = new List<Curve3D>();
        const double angle = 1e-10, near = 1e-8;
        QuadQuadGeo? Crossed(Surface a, Surface b) => (a, b) switch
        {
            (PlaneSurface p, CylindricalSurface c) => new QuadQuadGeo(p.Plane, c.Cylinder, angle, near),
            (PlaneSurface p, ConicalSurface c) => new QuadQuadGeo(p.Plane, c.Cone, angle, near),
            (PlaneSurface p, SphericalSurface c) => new QuadQuadGeo(p.Plane, c.Sphere),
            (PlaneSurface p, ToroidalSurface c) => new QuadQuadGeo(p.Plane, c.Torus, near),
            (CylindricalSurface p, CylindricalSurface c) => new QuadQuadGeo(p.Cylinder, c.Cylinder, near),
            (CylindricalSurface p, ConicalSurface c) => new QuadQuadGeo(p.Cylinder, c.Cone, near),
            (CylindricalSurface p, SphericalSurface c) => new QuadQuadGeo(p.Cylinder, c.Sphere, near),
            (CylindricalSurface p, ToroidalSurface c) => new QuadQuadGeo(p.Cylinder, c.Torus, near),
            (ConicalSurface p, ConicalSurface c) => new QuadQuadGeo(p.Cone, c.Cone, near),
            (ConicalSurface p, ToroidalSurface c) => new QuadQuadGeo(p.Cone, c.Torus, near),
            (SphericalSurface p, ConicalSurface c) => new QuadQuadGeo(p.Sphere, c.Cone, near),
            (SphericalSurface p, SphericalSurface c) => new QuadQuadGeo(p.Sphere, c.Sphere, near),
            (SphericalSurface p, ToroidalSurface c) => new QuadQuadGeo(p.Sphere, c.Torus, near),
            (ToroidalSurface p, ToroidalSurface c) => new QuadQuadGeo(p.Torus, c.Torus, near),
            _ => null,
        };
        if ((Crossed(one, two) ?? Crossed(two, one)) is not { IsDone: true } crossed)
        {
            return found;
        }
        ResultType kind = crossed.TypeInter();
        if (kind is ResultType.Empty or ResultType.Same or ResultType.NoGeometricSolution or ResultType.Point)
        {
            return found;
        }
        for (int i = 1; i <= crossed.SolutionCount; i++)
        {
            switch (kind)
            {
                case ResultType.Line:
                    found.Add(new LineCurve3D(crossed.Line(i)));
                    break;
                case ResultType.Circle or ResultType.PointAndCircle:
                    found.Add(new CircleCurve3D(crossed.Circle(i)));
                    break;
                case ResultType.Ellipse:
                    found.Add(new EllipseCurve3D(crossed.Ellipse(i)));
                    break;
                case ResultType.Parabola:
                    found.Add(new ParabolaCurve3D(crossed.Parabola(i)));
                    break;
                case ResultType.Hyperbola:
                    found.Add(new HyperbolaCurve3D(crossed.Hyperbola(i)));
                    break;
            }
        }
        return found;
    }

    // A spline through points of both surfaces, their number doubled where it strays between two of them
    private static (Curve3D Curve, double First, double Last, double Tolerance) Spline(Side side)
    {
        var points = new List<(Point3D At, Vector3D Way, Point2D A, Point2D B)>();
        for (int i = 0; i < side.Points.Length; i++)
        {
            points.Add(On(side.Points[i], side.Uv[0][i], side.Uv[1][i]));
        }
        while (true)
        {
            var t = new double[points.Count];
            for (int i = 1; i < t.Length; i++)
            {
                // The arc's length, near enough, from the chord's and the turn
                double chord = points[i - 1].At.DistanceTo(points[i].At), cos = points[i - 1].Way.Dot(points[i].Way);
                double turn = Math.Acos(Math.Clamp(cos, -1, 1));
                t[i] = t[i - 1] + (turn > 1e-6 ? chord * (turn / 2) / Math.Sin(turn / 2) : chord);
                if (!(cos > -0.5))
                {
                    throw new NotInPlace("an edge turns too sharply to be followed");
                }
            }
            Cubic cubic = Cubic.Through(t, [.. points.Select(static p => new[] { p.At.X, p.At.Y, p.At.Z })], [points[0].Way.X, points[0].Way.Y, points[0].Way.Z],
                                        [points[^1].Way.X, points[^1].Way.Y, points[^1].Way.Z]);
            BSplineCurve3D curve = cubic.Curve3D();
            var next = new List<(Point3D At, Vector3D Way, Point2D A, Point2D B)> { points[0] };
            double worst = 0;
            for (int i = 1; i < t.Length; i++)
            {
                Point3D guess = curve.Value((t[i - 1] + t[i]) / 2);
                var between = On(guess, Middle(points[i - 1].A, points[i].A), Middle(points[i - 1].B, points[i].B));
                double off = between.At.DistanceTo(guess);
                worst = Math.Max(worst, off);
                if (off > Fit)
                {
                    next.Add(between);
                }
                next.Add(points[i]);
            }
            if (next.Count == points.Count)
            {
                return (curve, 0, t[^1], Tolerances.Linear);
            }
            if (next.Count > 4000)
            {
                throw new NotInPlace("an edge between two surfaces needs too many points");
            }
            points = next;
        }

        (Point3D At, Vector3D Way, Point2D A, Point2D B) On(Point3D at, Point2D a, Point2D b)
        {
            at = OnBoth(side, at, ref a, ref b, out Vector3D way);
            return (at, way.Normalized(), a, b);
        }

        static Point2D Middle(Point2D a, Point2D b) => new((a.X + b.X) / 2, (a.Y + b.Y) / 2);
    }

    // A curve's own on a surface it lies on: a line where it is one, or a spline as close as the one in space
    private static Curve2D On(Curve3D curve, double t0, double t1, Sheet sheet, Point2D start)
    {
        var t = new List<double>();
        const int parts = 16;
        for (int i = 0; i <= parts; i++)
        {
            t.Add(t0 + (t1 - t0) * i / parts);
        }
        var uv = new List<Point2D>();
        foreach (double at in t)
        {
            uv.Add(Foot(at, uv.Count == 0 ? start : uv[^1]));
        }
        var way = new Vector2D(uv[0], uv[^1]);
        if (Math.Abs(way.Magnitude / (t1 - t0) - 1) < 1e-10 && Enumerable.Range(0, parts + 1).All(i => (uv[i] - (uv[0] + way * ((double)i / parts))).Magnitude < 1e-10 * (1 + way.Magnitude)))
        {
            var along = new Direction2D(way);
            return new LineCurve2D(uv[0] + new Vector2D(along) * -t0, along);
        }
        while (true)
        {
            Vector2D first = Way(t[0], uv[0]), last = Way(t[^1], uv[^1]);
            BSplineCurve2D made = Cubic.Through([.. t], [.. uv.Select(static p => new[] { p.X, p.Y })], [first.X, first.Y], [last.X, last.Y]).Curve2D();
            var nextT = new List<double> { t[0] };
            var next = new List<Point2D> { uv[0] };
            for (int i = 1; i < t.Count; i++)
            {
                double middle = (t[i - 1] + t[i]) / 2;
                Point2D guess = made.Value(middle);
                if (sheet.Now.Value(guess.X, guess.Y).DistanceTo(curve.Value(middle)) > Fit + 0.5 * Tolerances.Linear)
                {
                    nextT.Add(middle);
                    next.Add(Foot(middle, guess));
                }
                nextT.Add(t[i]);
                next.Add(uv[i]);
            }
            if (next.Count == uv.Count)
            {
                return made;
            }
            if (next.Count > 4000)
            {
                throw new NotInPlace("an edge's curve on its face needs too many points");
            }
            (t, uv) = (nextT, next);
        }

        Point2D Foot(double at, Point2D near)
        {
            Point3D p = curve.Value(at);
            return sheet.Foot(p, ref near, out _).DistanceTo(p) < Tolerances.Linear ? near : throw new NotInPlace("an edge's curve leaves its face's surface");
        }

        Vector2D Way(double at, Point2D on)
        {
            curve.D1(at, out _, out Vector3D way);
            return sheet.Along(on, way);
        }
    }

    // A cubic spline through points at given parameters, smooth to its second derivative, its way at the ends given
    private sealed class Cubic(double[] t, double[][] poles)
    {
        public static Cubic Through(double[] t, double[][] p, double[] first, double[] last)
        {
            int n = t.Length - 1, size = first.Length;
            var d = new double[n + 1][];
            // The derivatives at the points: h[i] d[i-1] + 2 (h[i-1] + h[i]) d[i] + h[i-1] d[i+1] = 3 (h[i] s[i-1] + h[i-1] s[i])
            var over = new double[n + 1];
            d[0] = first;
            for (int i = 1; i < n; i++)
            {
                double h0 = t[i] - t[i - 1], h1 = t[i + 1] - t[i], pivot = 2 * (h0 + h1) - h1 * over[i - 1];
                over[i] = h0 / pivot;
                d[i] = new double[size];
                for (int k = 0; k < size; k++)
                {
                    d[i][k] = (3 * (h1 * (p[i][k] - p[i - 1][k]) / h0 + h0 * (p[i + 1][k] - p[i][k]) / h1) - h1 * d[i - 1][k]) / pivot;
                }
            }
            d[n] = last;
            for (int i = n - 1; i > 0; i--)
            {
                for (int k = 0; k < size; k++)
                {
                    d[i][k] -= over[i] * d[i + 1][k];
                }
            }
            // The spline's poles from each part's own
            var poles = new double[n + 3][];
            for (int i = 0; i < poles.Length; i++)
            {
                poles[i] = new double[size];
            }
            for (int k = 0; k < size; k++)
            {
                poles[0][k] = p[0][k];
                poles[1][k] = p[0][k] + d[0][k] * (t[1] - t[0]) / 3;
                for (int i = 1; i < n; i++)
                {
                    double h = t[i + 1] - t[i], b1 = p[i][k] + d[i][k] * h / 3, b2 = p[i + 1][k] - d[i + 1][k] * h / 3;
                    poles[i + 1][k] = b1 + (t[i - 1] - t[i]) / h * (b2 - b1);
                }
                poles[n + 1][k] = p[n][k] - d[n][k] * (t[n] - t[n - 1]) / 3;
                poles[n + 2][k] = p[n][k];
            }
            return new Cubic(t, poles);
        }

        private (NCollection_Array1<double> Knots, NCollection_Array1<int> Times) Knots()
        {
            var knots = new NCollection_Array1<double>(1, t.Length);
            var times = new NCollection_Array1<int>(1, t.Length);
            for (int i = 0; i < t.Length; i++)
            {
                knots.SetValue(i + 1, t[i]);
                times.SetValue(i + 1, i == 0 || i == t.Length - 1 ? 4 : 1);
            }
            return (knots, times);
        }

        public BSplineCurve3D Curve3D()
        {
            var at = new NCollection_Array1<Point3D>(1, poles.Length);
            for (int i = 0; i < poles.Length; i++)
            {
                at.SetValue(i + 1, new Point3D(poles[i][0], poles[i][1], poles[i][2]));
            }
            (NCollection_Array1<double> knots, NCollection_Array1<int> times) = Knots();
            return new BSplineCurve3D(at, knots, times, 3);
        }

        public BSplineCurve2D Curve2D()
        {
            var at = new NCollection_Array1<Point2D>(1, poles.Length);
            for (int i = 0; i < poles.Length; i++)
            {
                at.SetValue(i + 1, new Point2D(poles[i][0], poles[i][1]));
            }
            (NCollection_Array1<double> knots, NCollection_Array1<int> times) = Knots();
            return new BSplineCurve2D(at, knots, times, 3);
        }
    }

    // A face on its surface as it now is, its loops with the edges made in place of those that changed
    private Shape Made(Sheet sheet)
    {
        Face face = default;
        (Surface surface, Placement at) = Of(sheet);
        Builder.MakeFace(ref face, surface, at, Tool.Tolerance(sheet.Face));
        Shape own = sheet.Face.Oriented(Orientation.Forward);
        foreach (Shape wire in own.Children)
        {
            if (wire.Type == ShapeKind.Vertex && _images.TryGetValue(wire, out Shape lone))
            {
                lone = lone.Oriented(wire.Orientation);
                Point2D uv = _corners[wire].Lone ?? OnOne(_corners[wire].At, sheet);
                Builder.UpdateVertex(ShapeCasts.Vertex(lone), uv.X, uv.Y, face, Tolerances.Linear);
                Builder.Add(face, lone);
                continue;
            }
            if (wire.Type != ShapeKind.Wire || !wire.AllEdges().Any(e => _images.ContainsKey(e)))
            {
                Builder.Add(face, wire);
                continue;
            }
            Shape copy = wire.EmptyCopied().Oriented(Orientation.Forward);
            foreach (Shape edge in wire.Oriented(Orientation.Forward).Children)
            {
                Builder.Add(copy, _images.TryGetValue(edge, out Shape image) ? image.Oriented(edge.Orientation) : edge);
            }
            copy.Closed(wire.ClosedFlag);
            Builder.Add(face, copy.Oriented(wire.Orientation));
        }
        return face;
    }
}
