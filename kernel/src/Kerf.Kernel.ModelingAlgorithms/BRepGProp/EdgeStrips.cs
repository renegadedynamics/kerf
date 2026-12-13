// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;
using Kerf.Engine.Numerics;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Measurement;

/// <summary>
/// What closes a set of faces across their edges' tolerances, for the measures of the volume they bound and of their area
/// (decisions 90401 and 90402, placeholders).
/// </summary>
/// <remarks>
/// <para>
/// A face is integrated over its parameters, inside its edges' curves on its surface; its neighbour inside its own. Where an
/// edge's tolerance has grown (a Boolean's section edge, an import), those curves, mapped onto the two surfaces, lie apart
/// and off the edge's 3D curve by up to the tolerance, so the faces don't close: the volume they bound about a point then
/// depends on the point, by the gaps' vector area times its distance (the 400-hole plate split at a scale of 1e-3: ±0.4%
/// over its box, and 5e-4 to 9e-4 short about the default point). The faces' figures are each right; what lies between
/// them is missing.
/// </para>
/// <para>
/// So each face is joined to its edges' 3D curves by a strip: the ruled surface from each point of the face's boundary (the
/// edge's curve on the face, on its surface) to the point of the edge's 3D curve at the same parameter, which the same
/// parameter ties it to; and each strip's ends are joined to the edge's vertices by two triangles. The two faces of an edge
/// meet its 3D curve from either side, and the strips' ends meet at the vertices, so faces and strips close, and the volume
/// they bound is the same about any point: the volume of the solid as its edges' 3D curves bound it, along which the mesher
/// joins its faces too. A strip's volume, centre and moments about a point are integrals along the edge, in closed form
/// across the strip, by Gauss's points on each span of the two curves, checked against more points.
/// </para>
/// <para>
/// Edges whose tolerance is past the model's precision (1e-7) are joined; in a shape under 1 across, an edge within it too
/// where its gap, read at three points, could matter to the figure (1e-7 is 1e-4 of a part 1e-3 across). A face's area is joined the same way, by the strips' width across its boundary on its surface:
/// the area of the face as its edges' 3D curves bound it.
/// </para>
/// <para>
/// The same pass finds where the faces don't close at all: an edge used by them more one way than the other (a free edge;
/// not a seam, used both ways by its face, nor a degenerate one). The faces' vector area is then half the integral of
/// r × dr round those edges, and the volume they bound about a point moves by a third of its dot product with the point's
/// move (<see cref="OpeningSpread"/>).
/// </para>
/// </remarks>
internal sealed class EdgeStrips
{
    // Gauss's points and weights on [-1, 1], two orders to check one against the other
    private static readonly (double[] X, double[] W) LowRule = Rule(6), HighRule = Rule(10);

    // The points an edge within the model's precision is read at for its gap
    private static readonly (double[] X, double[] W) ScreenRule = Rule(3);

    // How many times a span is halved at most where the two orders disagree
    private const int MaxDepth = 8;

    private readonly Point3D _about;
    private readonly bool _moments;
    private readonly bool _forArea;

    // The volume, about _about: mass, first moments, second moments (∫ r rᵀ)
    private double _mass;
    private Xyz _first;
    private double _sxx, _syy, _szz, _sxy, _sxz, _syz;

    // The area, likewise
    private double _area;
    private Xyz _areaFirst;
    private double _axx, _ayy, _azz, _axy, _axz, _ayz;

    // The free edges' half integral of r × dr, about _about
    private Xyz _opening;

    // The vertices' extent: how far a point the volume could be taken about can be from the faces
    private double _minX = double.MaxValue, _minY = double.MaxValue, _minZ = double.MaxValue;
    private double _maxX = double.MinValue, _maxY = double.MinValue, _maxZ = double.MinValue;

    private EdgeStrips(in Point3D about, bool moments, bool forArea)
    {
        _about = about;
        _moments = moments;
        _forArea = forArea;
    }

    /// <summary>How many edge uses were joined by a strip.</summary>
    public int Joined { get; private set; }

    /// <summary>How many edges the faces use more one way than the other (free edges).</summary>
    public int FreeEdges { get; private set; }

    /// <summary>The volume the strips and their ends bound about the point.</summary>
    public double Volume => _mass;

    /// <summary>The area of the strips across the faces' boundaries, on their surfaces.</summary>
    public double Area => _area;

    /// <summary>How far the strips' figures may be out: the sum of the differences between the two orders.</summary>
    public double Doubt { get; private set; }

    /// <summary>The strips' figures' sizes, added: what their doubt is judged against, as a face's is against its own.</summary>
    public double Parts { get; private set; }

    /// <summary>The diagonal of the faces' vertices' box.</summary>
    public double Extent => _minX > _maxX ? 0.0
        : Math.Sqrt((_maxX - _minX) * (_maxX - _minX) + (_maxY - _minY) * (_maxY - _minY) + (_maxZ - _minZ) * (_maxZ - _minZ));

    /// <summary>
    /// The vector area of the faces with their strips: nought where they close, otherwise half the integral of r × dr round
    /// their free edges.
    /// </summary>
    public Vector3D Opening => new(_opening.X(), _opening.Y(), _opening.Z());

    /// <summary>
    /// How far the volume about a point anywhere in the faces' vertices' box could be from the volume about the point taken: a
    /// third of the opening's size times the furthest corner's distance; nought where no edge is free.
    /// </summary>
    public double OpeningSpread
    {
        get
        {
            if (FreeEdges == 0 || _minX > _maxX)
            {
                return 0.0;
            }

            double furthest = 0.0;
            for (int i = 0; i < 8; i++)
            {
                var corner = new Point3D((i & 1) == 0 ? _minX : _maxX, (i & 2) == 0 ? _minY : _maxY, (i & 4) == 0 ? _minZ : _maxZ);
                furthest = Math.Max(furthest, corner.DistanceTo(_about));
            }

            return furthest * _opening.Modulus() / 3.0;
        }
    }

    /// <summary>
    /// The strips and the opening of the faces of <paramref name="s"/>, taken as <see cref="MassPropertiesBuilder"/> takes them
    /// (forward and reversed faces with a surface, each once where <paramref name="skipShared"/> says), about
    /// <paramref name="about"/>; the strips integrated until the two orders agree to <paramref name="target"/>, shared out
    /// among them.
    /// </summary>
    /// <param name="s">The faces.</param>
    /// <param name="about">The point the faces' volume is taken about.</param>
    /// <param name="target">How far all the strips together may be out.</param>
    /// <param name="skipShared">A face met again with the same orientation is counted once.</param>
    /// <param name="useTriangulation">A face measured on its mesh is bounded by it, and left out.</param>
    /// <param name="moments">The centre and moments are wanted too.</param>
    /// <param name="forArea">The area is wanted, and judged against the target, rather than the volume.</param>
    public static EdgeStrips Of(in Shape s, in Point3D about, double target, bool skipShared, bool useTriangulation, bool moments,
                                bool forArea = false)
    {
        var strips = new EdgeStrips(about, moments, forArea);
        double confusion = global::Kerf.Engine.Foundation.Precision.Confusion();
        var uses = new Dictionary<Shape, (int Count, Edge Edge)>(ShapeHasher.Instance);
        var faced = new Dictionary<Shape, int>(ShapeHasher.Instance);
        var joined = new List<Use>();
        var screened = new List<Use>();
        var fwdFMap = new HashSet<Shape>(ShapeHasher.Instance);
        var rvsFMap = new HashSet<Shape>(ShapeHasher.Instance);
        for (var faces = new Explorer(s, ShapeKind.Face); faces.More(); faces.Next())
        {
            Face f = ShapeCasts.Face(faces.Current());
            bool isFwd = f.Orientation == Forward, isRvs = f.Orientation == Reversed;
            if (!isFwd && !isRvs)
            {
                continue;
            }

            if (skipShared && ((isFwd && !fwdFMap.Add(f)) || (isRvs && !rvsFMap.Add(f))))
            {
                continue;
            }

            if (Tool.Surface(f, out _) is null
                || (useTriangulation && Tool.Triangulation(f, out _) is { NodeCount: > 0, TriangleCount: > 0 }))
            {
                continue;
            }

            Face forward = ShapeCasts.Face(f.Oriented(Forward));
            Surface surface = Tool.Surface(forward, out Placement surfacePlacement)!;
            for (var edges = new Explorer(forward, ShapeKind.Edge); edges.More(); edges.Next())
            {
                Edge e = ShapeCasts.Edge(edges.Current());
                bool reversed = e.Orientation == Reversed;
                if (!reversed && e.Orientation != Forward)
                {
                    continue;
                }

                Exploration.Vertices(e, out Vertex v1, out Vertex v2);
                strips.Extend(v1);
                strips.Extend(v2);
                if (Tool.Degenerated(e))
                {
                    continue;
                }

                // Counted as the face uses it in the shell: forward +1, reversed -1, a reversed face's uses turned round
                int way = reversed == isRvs ? 1 : -1;
                uses[e] = uses.TryGetValue(e, out var counted) ? (counted.Count + way, counted.Edge) : (way, ShapeCasts.Edge(e.Oriented(Forward)));
                faced[e] = faced.GetValueOrDefault(e) + 1;
                (Tool.Tolerance(e) > confusion ? joined : screened).Add(new Use(f, forward, surface, surfacePlacement, e, reversed));
            }
        }

        // Only an edge two faces (or a seam's two sides) use is joined: a strip closes one face's boundary to another's, and
        // an edge only one face uses has nothing to close to, so its face's area is its own (a lone face's is as before)
        joined.RemoveAll(use => faced[use.Edge] < 2);
        screened.RemoveAll(use => faced[use.Edge] < 2);

        // In a shape under 1 across an edge within the model's precision is joined too where its gap could matter: at a scale
        // of 1e-3 a gap of 1e-7 is 1e-4 of the part, and a common of two cylinders there moved 3.6e-5 with the point. Its gap is
        // read at three points, and it is joined where the gap times its length times the furthest the point is from the faces
        // could pass its share of ten times the target; an exact edge (a primitive's, its curves one) is left out at that
        // cost. From 1 across, such an edge is taken as exact, as the rest of Kerf takes it (and as the gaps at its vertices
        // are, GapClosures.SmallestGap)
        if (screened.Count > 0 && strips.Extent < 1.0)
        {
            double share = 10.0 * target / screened.Count, furthest = strips.Furthest();
            foreach (var use in screened)
            {
                if (strips.Bound(use, furthest) > share)
                {
                    joined.Add(use);
                }
            }
        }

        double each = joined.Count == 0 ? 0.0 : target / joined.Count;
        foreach (Use use in joined)
        {
            strips.Join(use, each);
        }

        strips.Joined = joined.Count;
        foreach ((int count, Edge edge) in uses.Values)
        {
            if (count != 0)
            {
                strips.FreeEdges++;
                strips.AddOpening(edge, count);
            }
        }

        return strips;
    }

    /// <summary>
    /// Whether the faces of <paramref name="s"/>, whose volume measured <paramref name="faces"/>, could need closing at all
    /// (decision 90401, placeholder): read from its TShapes alone, without composing a placement or a hash, as a part with
    /// none of these costs a fraction of its faces' measure. True where an edge of a face has grown past the model's
    /// precision (it may need a strip); where the figure is under 1, so the shape may be under 1 across (where an edge within
    /// the precision is screened: a shape whose vertices' box has a diagonal d holds at most d³/√27 of volume, so 1 needs d
    /// past 1.7); and where a face lies outside a shell marked closed, or a shell isn't marked so, beside a solid or a shell
    /// (its faces may not close: decision 90403). False only for faces all in shells marked closed, every edge within the
    /// precision, and a figure of 1 or more: their strips are all nought (no edge is joined, none screened) and no edge is
    /// free, taking a shell marked closed as closed, as OCCT's builders mark it and its classifiers and Booleans take it.
    /// </summary>
    public static bool MayNeedClosing(in Shape s, double faces)
    {
        if (!(Math.Abs(faces) >= 1.0) || s.IsDefault)
        {
            return true;
        }

        var reach = new Reach();
        return reach.Needs(s.TShape()!, inShell: false) || (reach.LooseFace && reach.Part);
    }

    // What MayNeedClosing reads, TShape by TShape, each solid and shell once: true at the first thing that needs the full pass
    private sealed class Reach
    {
        private static readonly double Confusion = global::Kerf.Engine.Foundation.Precision.Confusion();
        private HashSet<TShape>? _seen;

        // A face outside a shell, and a solid or shell, seen
        public bool LooseFace, Part;

        public bool Needs(TShape t, bool inShell)
        {
            var children = WorkingOverlay.View(t)._shapes;
            switch (t.ShapeType())
            {
                case ShapeKind.Compound:
                    for (int i = 0; i < children.Extent(); i++)
                    {
                        if (Needs(children.ItemAt(i).TShape()!, inShell: false))
                        {
                            return true;
                        }
                    }

                    return false;
                case ShapeKind.CompositeSolid:
                case ShapeKind.Solid:
                case ShapeKind.Shell:
                    Part = true;
                    if (!(_seen ??= new HashSet<TShape>(ReferenceEqualityComparer.Instance)).Add(t))
                    {
                        return false;
                    }

                    // A shell not marked closed may have free edges: the full pass counts them
                    if (t.ShapeType() == ShapeKind.Shell && !t.Closed())
                    {
                        return true;
                    }

                    for (int i = 0; i < children.Extent(); i++)
                    {
                        if (Needs(children.ItemAt(i).TShape()!, inShell: t.ShapeType() == ShapeKind.Shell))
                        {
                            return true;
                        }
                    }

                    return false;
                case ShapeKind.Face:
                    LooseFace |= !inShell;
                    for (int i = 0; i < children.Extent(); i++)
                    {
                        TShape child = children.ItemAt(i).TShape()!;
                        if (child.ShapeType() != ShapeKind.Wire)
                        {
                            if (child is BrepTEdge loose && loose.Tolerance() > Confusion)
                            {
                                return true;
                            }

                            continue;
                        }

                        var edges = WorkingOverlay.View(child)._shapes;
                        for (int j = 0; j < edges.Extent(); j++)
                        {
                            if (edges.ItemAt(j).TShape() is BrepTEdge edge && edge.Tolerance() > Confusion)
                            {
                                return true;
                            }
                        }
                    }

                    return false;
                default:
                    return false;
            }
        }
    }

    /// <summary>
    /// Adds the strips' volume (and centre and moments, where they were wanted) to <paramref name="props"/>, a system of the
    /// faces' volume, about any point, and their doubt.
    /// </summary>
    public void AddVolumeTo(Properties props)
    {
        if (_moments)
        {
            props.AddAbout(_about, _mass, _first, _sxx, _syy, _szz, _sxy, _sxz, _syz);
        }
        else
        {
            props.AddMass(_mass);
        }

        props.Doubt += Doubt;
    }

    /// <summary>Adds the strips' area (and its centre and moments, where wanted) to <paramref name="props"/>, a system of the faces' area.</summary>
    public void AddAreaTo(Properties props)
    {
        if (_moments)
        {
            props.AddAbout(_about, _area, _areaFirst, _axx, _ayy, _azz, _axy, _axz, _ayz);
        }
        else
        {
            props.AddMass(_area);
        }
    }

    private void Extend(in Vertex v)
    {
        if (v.IsDefault)
        {
            return;
        }

        Point3D p = Tool.Pnt(v);
        _minX = Math.Min(_minX, p.X);
        _minY = Math.Min(_minY, p.Y);
        _minZ = Math.Min(_minZ, p.Z);
        _maxX = Math.Max(_maxX, p.X);
        _maxY = Math.Max(_maxY, p.Y);
        _maxZ = Math.Max(_maxZ, p.Z);
    }

    // The furthest corner of the vertices' box from the point
    private double Furthest()
    {
        if (_minX > _maxX)
        {
            return 0.0;
        }

        double furthest = 0.0;
        for (int i = 0; i < 8; i++)
        {
            var corner = new Point3D((i & 1) == 0 ? _minX : _maxX, (i & 2) == 0 ? _minY : _maxY, (i & 4) == 0 ? _minZ : _maxZ);
            furthest = Math.Max(furthest, corner.DistanceTo(_about));
        }

        return furthest;
    }

    // How large a strip along an edge within the model's precision could be, read at the low order's points: its largest gap
    // times its length, times how far the point is (its area: without); infinite where it can't be read
    private double Bound(in Use use, double furthest)
    {
        Curve2D? onFace = Tool.CurveOnSurface(use.Edge, use.Forward, out double t0, out double t1);
        Curve3D? curve = Tool.Curve(use.Edge, out Placement curvePlacement, out double c0, out double c1);
        if (onFace is null || curve is null || !(t1 > t0) || !(c1 > c0))
        {
            return 0.0;
        }

        var span = new Span(use.Surface, use.Placement, onFace, curve, curvePlacement, t0, t1, c0, c1);
        double half = 0.5 * (t1 - t0), mid = 0.5 * (t1 + t0), gap = 0.0, length = 0.0;
        for (int g = 0; g < ScreenRule.X.Length; g++)
        {
            span.At(mid + half * ScreenRule.X[g], out Point3D a, out Vector3D da, out Point3D b, out _, out _);
            gap = Math.Max(gap, a.DistanceTo(b));
            length += half * ScreenRule.W[g] * da.Magnitude;
        }

        double bound = gap * length * (_forArea ? 1.0 : furthest);
        return double.IsFinite(bound) ? bound : double.PositiveInfinity;
    }

    // One strip: the face's boundary along the edge to the edge's 3D curve, and its ends to the vertices
    private void Join(in Use use, double target)
    {
        Edge edge = use.Edge;
        Curve2D? onFace = Tool.CurveOnSurface(edge, use.Forward, out double t0, out double t1);
        Curve3D? curve = Tool.Curve(edge, out Placement curvePlacement, out double c0, out double c1);
        if (onFace is null || curve is null || !(t1 > t0) || !(c1 > c0))
        {
            return;
        }

        var span = new Span(use.Surface, use.Placement, onFace, curve, curvePlacement, t0, t1, c0, c1);
        // In the forward face's frame, along the edge's own way: the volume turns with the face and the edge's way in it, the
        // area only with the way
        double way = use.Reversed ? -1.0 : 1.0, sign = way * (use.Face.Orientation == Reversed ? -1.0 : 1.0);

        // The whole edge by both orders first: a strip across a tolerance is smooth enough along most edges that they agree
        // to a tenth of its share at once (a section edge's B-splines have scores of spans); otherwise span by span
        var sum = new Sums();
        Sums low = Rule(span, t0, t1, LowRule), high = Rule(span, t0, t1, HighRule);
        double whole = _forArea ? Math.Abs(high.Area - low.Area) : Math.Abs(high.Mass - low.Mass);
        if (whole <= 0.1 * target)
        {
            sum.Add(high);
            sum.Doubt += whole;
        }
        else
        {
            // The breaks of the two curves, the 3D curve's mapped to the face's curve's parameter
            double[] own = IntegrationSpans.OfCurve(curve, c0, c1);
            for (int i = 0; i < own.Length; i++)
            {
                own[i] = t0 + (own[i] - c0) / (c1 - c0) * (t1 - t0);
            }

            double[] breaks = IntegrationSpans.Merge(IntegrationSpans.OfCurve(onFace, t0, t1), own);
            for (int i = 0; i + 1 < breaks.Length; i++)
            {
                double lo = breaks[i], hi = breaks[i + 1];
                if (hi > lo)
                {
                    Integrate(span, lo, hi, target * (hi - lo) / (t1 - t0), 0, ref sum);
                }
            }
        }

        // The ends, from where the boundary and the curve start and end to the vertex there: along the edge's own way,
        // (vertex, curve, boundary) at its start and (vertex, boundary, curve) at its end
        Exploration.Vertices(edge, out Vertex first, out Vertex last);
        if (!first.IsDefault && !last.IsDefault)
        {
            span.At(t0, out Point3D a0, out _, out Point3D b0, out _, out _);
            span.At(t1, out Point3D a1, out _, out Point3D b1, out _, out _);
            Tetrahedron(Tool.Pnt(first), b0, a0, ref sum);
            Tetrahedron(Tool.Pnt(last), a1, b1, ref sum);
        }

        Doubt += sum.Doubt;
        Parts += Math.Abs(_forArea ? sum.Area : sum.Mass);
        _mass += sign * sum.Mass;
        _area += way * sum.Area;
        if (_moments)
        {
            _first = _first + new Xyz(sum.Fx, sum.Fy, sum.Fz) * sign;
            _sxx += sign * sum.Sxx;
            _syy += sign * sum.Syy;
            _szz += sign * sum.Szz;
            _sxy += sign * sum.Sxy;
            _sxz += sign * sum.Sxz;
            _syz += sign * sum.Syz;
            _areaFirst = _areaFirst + new Xyz(sum.AFx, sum.AFy, sum.AFz) * way;
            _axx += way * sum.Axx;
            _ayy += way * sum.Ayy;
            _azz += way * sum.Azz;
            _axy += way * sum.Axy;
            _axz += way * sum.Axz;
            _ayz += way * sum.Ayz;
        }
    }

    // The span [lo, hi] by both orders, halved where they disagree past the target
    private void Integrate(Span span, double lo, double hi, double target, int depth, ref Sums sum)
    {
        Sums low = Rule(span, lo, hi, LowRule), high = Rule(span, lo, hi, HighRule);
        double differs = _forArea ? Math.Abs(high.Area - low.Area) : Math.Abs(high.Mass - low.Mass);
        if (differs > target && depth < MaxDepth)
        {
            double mid = 0.5 * (lo + hi);
            Integrate(span, lo, mid, 0.5 * target, depth + 1, ref sum);
            Integrate(span, mid, hi, 0.5 * target, depth + 1, ref sum);
            return;
        }

        sum.Add(high);
        sum.Doubt += differs;
    }

    private Sums Rule(Span span, double lo, double hi, (double[] X, double[] W) rule)
    {
        var sum = new Sums();
        double half = 0.5 * (hi - lo), mid = 0.5 * (hi + lo);
        for (int g = 0; g < rule.X.Length; g++)
        {
            double t = mid + half * rule.X[g], w = half * rule.W[g];
            span.At(t, out Point3D a, out Vector3D da, out Point3D b, out Vector3D db, out Vector3D normal);
            Vector3D r = a - _about, d = b - a, dd = db - da;
            // The strip r + s d, s from 0 (the face's boundary) to 1 (the edge's curve): the cone from the point over it has
            // (r + s d) · (d × (r' + s d')) = w0 + s w1, times λ² dλ, to its volume element
            double w0 = r.Dot(d.Cross(da)), w1 = r.Dot(d.Cross(dd));
            sum.Mass += w * (w0 + 0.5 * w1) / 3.0;
            // Across the boundary on the face's surface, outwards: r' × n
            double across = w * d.Dot(da.Cross(normal));
            sum.Area += across;
            if (!_moments)
            {
                continue;
            }

            // λ³ dλ for the first moments, λ⁴ dλ for the second, and across s as above
            double m0 = (w0 + 0.5 * w1) / 4.0, m1 = (0.5 * w0 + w1 / 3.0) / 4.0;
            sum.Fx += w * (r.X * m0 + d.X * m1);
            sum.Fy += w * (r.Y * m0 + d.Y * m1);
            sum.Fz += w * (r.Z * m0 + d.Z * m1);
            double q0 = (w0 + 0.5 * w1) / 5.0, q1 = (0.5 * w0 + w1 / 3.0) / 5.0, q2 = (w0 / 3.0 + 0.25 * w1) / 5.0;
            sum.Sxx += w * (r.X * r.X * q0 + 2 * r.X * d.X * q1 + d.X * d.X * q2);
            sum.Syy += w * (r.Y * r.Y * q0 + 2 * r.Y * d.Y * q1 + d.Y * d.Y * q2);
            sum.Szz += w * (r.Z * r.Z * q0 + 2 * r.Z * d.Z * q1 + d.Z * d.Z * q2);
            sum.Sxy += w * (r.X * r.Y * q0 + (r.X * d.Y + d.X * r.Y) * q1 + d.X * d.Y * q2);
            sum.Sxz += w * (r.X * r.Z * q0 + (r.X * d.Z + d.X * r.Z) * q1 + d.X * d.Z * q2);
            sum.Syz += w * (r.Y * r.Z * q0 + (r.Y * d.Z + d.Y * r.Z) * q1 + d.Y * d.Z * q2);
            // The area's at the strip's middle: it is as wide as the tolerance, which is as near as the area is known
            double ox = r.X + 0.5 * d.X, oy = r.Y + 0.5 * d.Y, oz = r.Z + 0.5 * d.Z;
            sum.AFx += across * ox;
            sum.AFy += across * oy;
            sum.AFz += across * oz;
            sum.Axx += across * ox * ox;
            sum.Ayy += across * oy * oy;
            sum.Azz += across * oz * oz;
            sum.Axy += across * ox * oy;
            sum.Axz += across * ox * oz;
            sum.Ayz += across * oy * oz;
        }

        return sum;
    }

    // The cone from the point over the triangle (v, x, y): a tetrahedron
    private void Tetrahedron(in Point3D v, in Point3D x, in Point3D y, ref Sums sum)
    {
        Vector3D r1 = v - _about, r2 = x - _about, r3 = y - _about;
        double mass = r1.Dot(r2.Cross(r3)) / 6.0;
        sum.Mass += mass;
        if (!_moments)
        {
            return;
        }

        double sx = r1.X + r2.X + r3.X, sy = r1.Y + r2.Y + r3.Y, sz = r1.Z + r2.Z + r3.Z;
        sum.Fx += mass * sx / 4.0;
        sum.Fy += mass * sy / 4.0;
        sum.Fz += mass * sz / 4.0;
        double k = mass / 20.0;
        sum.Sxx += k * (r1.X * r1.X + r2.X * r2.X + r3.X * r3.X + sx * sx);
        sum.Syy += k * (r1.Y * r1.Y + r2.Y * r2.Y + r3.Y * r3.Y + sy * sy);
        sum.Szz += k * (r1.Z * r1.Z + r2.Z * r2.Z + r3.Z * r3.Z + sz * sz);
        sum.Sxy += k * (r1.X * r1.Y + r2.X * r2.Y + r3.X * r3.Y + sx * sy);
        sum.Sxz += k * (r1.X * r1.Z + r2.X * r2.Z + r3.X * r3.Z + sx * sz);
        sum.Syz += k * (r1.Y * r1.Z + r2.Y * r2.Z + r3.Y * r3.Z + sy * sz);
    }

    // Half the integral of r × dr along a free edge, as many times as it's used more one way than the other
    private void AddOpening(in Edge edge, int count)
    {
        Curve3D? curve = Tool.Curve(edge, out Placement placement, out double c0, out double c1);
        if (curve is null || !(c1 > c0))
        {
            return;
        }

        double[] breaks = IntegrationSpans.OfCurve(curve, c0, c1);
        double x = 0, y = 0, z = 0;
        for (int i = 0; i + 1 < breaks.Length; i++)
        {
            double half = 0.5 * (breaks[i + 1] - breaks[i]), mid = 0.5 * (breaks[i + 1] + breaks[i]);
            for (int g = 0; g < HighRule.X.Length; g++)
            {
                curve.D1(mid + half * HighRule.X[g], out Point3D p, out Vector3D dp);
                if (!placement.IsIdentity)
                {
                    p = p.Transformed(placement.Transform);
                    dp = dp.Transformed(placement.Transform);
                }

                Vector3D c = (p - _about).Cross(dp);
                double w = half * HighRule.W[g];
                x += w * c.X;
                y += w * c.Y;
                z += w * c.Z;
            }
        }

        _opening = _opening + new Xyz(x, y, z) * (0.5 * count);
    }

    private static (double[] X, double[] W) Rule(int order)
    {
        var points = new math_Vector(1, order);
        var weights = new math_Vector(1, order);
        NumericTables.GaussPoints(order, points);
        NumericTables.GaussWeights(order, weights);
        double[] x = new double[order], w = new double[order];
        for (int i = 0; i < order; i++)
        {
            x[i] = points[i + 1];
            w[i] = weights[i + 1];
        }

        return (x, w);
    }

    // An edge as a face uses it: the face, forward, its surface, and the edge as the forward face holds it
    private readonly record struct Use(Face Face, Face Forward, Surface Surface, Placement Placement, Edge Edge, bool Reversed);

    // A face's boundary along an edge and the edge's 3D curve, at a parameter of the edge's curve on the face
    private sealed class Span(Surface surface, Placement surfacePlacement, Curve2D onFace, Curve3D curve, Placement curvePlacement,
                              double t0, double t1, double c0, double c1)
    {
        private readonly double _scale = (c1 - c0) / (t1 - t0);

        public void At(double t, out Point3D a, out Vector3D da, out Point3D b, out Vector3D db, out Vector3D normal)
        {
            onFace.D1(t, out Point2D uv, out Vector2D duv);
            surface.D1(uv.X, uv.Y, out a, out Vector3D su, out Vector3D sv);
            da = su * duv.X + sv * duv.Y;
            Vector3D n = su.Cross(sv);
            double length = n.Magnitude;
            normal = length > 0 ? n / length : n;
            if (!surfacePlacement.IsIdentity)
            {
                a = a.Transformed(surfacePlacement.Transform);
                da = da.Transformed(surfacePlacement.Transform);
                normal = normal.Transformed(surfacePlacement.Transform);
            }

            curve.D1(c0 + (t - t0) * _scale, out b, out db);
            db *= _scale;
            if (!curvePlacement.IsIdentity)
            {
                b = b.Transformed(curvePlacement.Transform);
                db = db.Transformed(curvePlacement.Transform);
            }
        }
    }

    private struct Sums
    {
        public double Mass, Area, Doubt;
        public double Fx, Fy, Fz, Sxx, Syy, Szz, Sxy, Sxz, Syz;
        public double AFx, AFy, AFz, Axx, Ayy, Azz, Axy, Axz, Ayz;

        public void Add(in Sums other)
        {
            Mass += other.Mass;
            Area += other.Area;
            Doubt += other.Doubt;
            Fx += other.Fx;
            Fy += other.Fy;
            Fz += other.Fz;
            Sxx += other.Sxx;
            Syy += other.Syy;
            Szz += other.Szz;
            Sxy += other.Sxy;
            Sxz += other.Sxz;
            Syz += other.Syz;
            AFx += other.AFx;
            AFy += other.AFy;
            AFz += other.AFz;
            Axx += other.Axx;
            Ayy += other.Ayy;
            Azz += other.Azz;
            Axy += other.Axy;
            Axz += other.Axz;
            Ayz += other.Ayz;
        }
    }
}

/// <summary>
/// The closure of a shape's faces across their edges' tolerances, gathered set by set as <see cref="MassPropertiesBuilder"/>
/// takes them (decision 90401, placeholder): how close the strips are integrated, whether their moments are wanted, and what
/// was found.
/// </summary>
internal sealed class EdgeClosure(double target, bool moments)
{
    /// <summary>How far all the strips of a set together may be out.</summary>
    public double Target { get; } = target;

    /// <summary>Whether the centre and moments are wanted, besides the volume.</summary>
    public bool Moments { get; } = moments;

    /// <summary>The sum of the sets' <see cref="EdgeStrips.OpeningSpread"/>.</summary>
    public double Spread { get; private set; }

    /// <summary>The free edges found.</summary>
    public int FreeEdges { get; private set; }

    /// <summary>The edge uses joined by a strip.</summary>
    public int Joined { get; private set; }

    /// <summary>The strips' doubt.</summary>
    public double Doubt { get; private set; }

    /// <summary>The strips' figures' sizes, added.</summary>
    public double Parts { get; private set; }

    /// <summary>The largest diagonal of a set's vertices' box.</summary>
    public double Extent { get; private set; }

    /// <summary>Adds a set's strips to <paramref name="into"/> and what was found to this.</summary>
    public void Add(EdgeStrips strips, Properties into)
    {
        strips.AddVolumeTo(into);
        Spread += strips.OpeningSpread;
        FreeEdges += strips.FreeEdges;
        Joined += strips.Joined;
        Doubt += strips.Doubt;
        Parts += strips.Parts;
        Extent = Math.Max(Extent, strips.Extent);
    }
}
