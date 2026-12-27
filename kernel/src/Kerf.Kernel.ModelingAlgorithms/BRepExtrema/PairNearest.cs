// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.InteropServices;
using Kerf.Engine.Classification;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// Kerf (decision 2719): the nearest points of two edges or faces (edge–edge, edge–face, face–face), looked for over both
/// shapes' parameters by branch and bound, as <see cref="FaceNearest"/> does for a point, so that a pair of basins OCCT's
/// sampled extrema step over (Extrema_GenExtSS, Extrema_GenExtCS, Extrema_GenExtCC) is found, and what can't be searched
/// is known.
/// </summary>
/// <remarks>
/// <para>
/// A box of the pair is a box of each shape's parameters (an edge's one, a face's two). Over it the distance squared, g,
/// is at least its value at the boxes' centres less its gradient times the half-widths less half its second derivatives'
/// bound (from each shape's first and second derivatives' bounds: <see cref="PoleBounds"/> for B-splines, Béziers and
/// their sweeps, closed forms for lines, conics, planes, cylinders, cones, spheres and tori); and the distance is at
/// least the centres' distance less how far each shape's box can come towards the other along the line between them,
/// which is its centre's first derivatives along that line times the half-widths plus its bend: second order, so the
/// search settles at a nearest pair. Where g slopes all across a box (some partial derivative bounded away from nothing)
/// the box holds no stationary pair, so not the nearest, which is a stationary pair inside both shapes or on a boundary,
/// whose distance the vertices and edges measured first bound (<see cref="DistanceShapeShape"/>).
/// </para>
/// <para>
/// Some pairs are searched in fewer parameters: a whole sphere as its centre (<see cref="FaceNearest"/>, less the radius),
/// a plane face as heights over its plane, and two sweeps along one direction (extrusions, cylinders), or an edge and such
/// a sweep, as their curves seen along it, where a distance reached all along the sweeps (a peg in its offset hole) is a
/// point's. Two analytic shapes are left to OCCT (<see cref="IsLeft"/>).
/// </para>
/// </remarks>
internal static partial class PairNearest
{

    /// <summary>A point on one of the shapes and its parameters (an edge's in U).</summary>
    internal readonly record struct Foot(double U, double V, Point3D Point);

    /// <summary>
    /// What the search found: a pair nearer than the limit by more than the tolerance, if any, and whether none nearer
    /// than it is left; where not, <see cref="Lower"/> is a bound below the distance of every pair left unsearched.
    /// <see cref="CoversA"/> (<see cref="CoversB"/>): the proof holds for every point of the first (second) shape, its
    /// boundary too, not only for those inside it, whose boundary's pairs are measured apart (decision 2729).
    /// <see cref="Floor"/>: the least distance the outcome proves every pair inside both shapes that could be the nearest
    /// no nearer than, its boundaries' pairs being measured apart (decision 2852): a search's least bound over the boxes it
    /// set aside or left, a closed form's figure; NaN where it proves none, the search's share then standing (decision
    /// 2721). It holds whatever the limit, and may be above <see cref="Distance"/>. <see cref="Whole"/>: the proof holds over both faces' own
    /// regions, bounded by their pcurves, without taking their boundaries to be their edges' curves (the screw's strips
    /// over the faces' parameters, and its round faces with their edges' gaps taken off), so their edges' gaps from their
    /// pcurves aren't added for this pair (decision 2949). <see cref="OnBoundary"/>: the nearest pair not taken because one
    /// of its points is on its face's boundary, whose distance is its edges' (decision 3473), or infinity.
    /// </summary>
    internal readonly record struct Outcome(Foot? OnA, Foot? OnB, double Distance, bool Proven, double Lower, bool CoversA = false,
                                            bool CoversB = false, Bound Floor = default, bool Whole = false, double OnBoundary = double.PositiveInfinity);

    /// <summary>
    /// What an outcome proves no pair inside both shapes nearer than (decision 2852, as its review amended): a bound, or
    /// none. Its figure is read only through <see cref="Read"/>, which gives nothing for an outcome that isn't proven, so
    /// no figure a search couldn't settle reaches the proved floor, alone or combined with another outcome's.
    /// </summary>
    internal readonly struct Bound
    {
        private readonly double _at;
        private readonly bool _known;

        private Bound(double at) => (_at, _known) = (Math.Max(0, at), true);

        /// <summary>No bound: a proven outcome's share then stands.</summary>
        public static Bound None => default;

        /// <summary>A bound below the distance of every pair inside both shapes that could be the nearest; NaN is none.</summary>
        public static Bound Of(double at) => double.IsNaN(at) ? default : new Bound(at);

        /// <summary>
        /// The floor a proven outcome proves: its bound, or where it shows none its distance less the search's share
        /// (decision 2721); NaN for an outcome that isn't proven, whatever its bound says.
        /// </summary>
        public static double Read(in Outcome outcome, double tolerance) =>
            !outcome.Proven ? double.NaN
            : outcome.Floor._known ? outcome.Floor._at
            : outcome.Distance - Math.Max(tolerance, Share * outcome.Distance);
    }

    /// <summary>
    /// The floor a proven outcome proves (decision 2852): its own, or, where it shows none, its distance less the search's
    /// share (decision 2721).
    /// </summary>
    internal static double FloorOf(in Outcome outcome, double tolerance) => Bound.Read(outcome, tolerance);

    /// <summary>
    /// Two edges' curves searched over both their parameters, without the closed forms first (decision 2853): for two
    /// circles OCCT's extrema find by an iteration, whose result nothing bounds. Their derivatives' bounds are the circles'
    /// closed forms. Null where a curve can't be bounded.
    /// </summary>
    public static Outcome? SearchCurves(in Edge a, in Edge b, double limit, double tolerance)
    {
        if (Element.Of(a) is not { } ea || Element.Of(b) is not { } eb)
        {
            return null;
        }

        var search = new State(ea, eb, limit, tolerance);
        search.Run();
        return new Outcome(search.FoundA, search.FoundB, search.Best, search.Unsettled >= search.Best - search.Proof,
                           Math.Max(0.0, Math.Min(search.Unsettled, search.Best)), Floor: Bound.Of(search.Floor));
    }

    /// <summary>
    /// The boxes of a face's pcurves that the outside test reads (decision 2856), or null where it doesn't decide the face:
    /// for the tests, which check every point of every pcurve is in one.
    /// </summary>
    internal static IReadOnlyList<(double U0, double U1, double V0, double V1)>? TrimBoxes(in Shape face) =>
        Element.Of(face) is { IsFace: true } e ? e.TrimBoxes : null;

    // The most boxes a point's search along an edge divides its run into
    private const int PointBudget = 4000;

    /// <summary>
    /// A point's distance from an edge, searched along the edge's run (decision 2853): the nearest foot found nearer than
    /// <paramref name="limit"/> by more than the tolerance (refined by Newton's method within the run), if any, and the least
    /// bound of the run's boxes, which no point of the edge is nearer than. A box is no nearer than the root of its middle's
    /// squared distance less its slope and its second derivative's bound allow, |C − p|² ≥ g − |g′| h − (S₁² + R S₂) h² with
    /// S₁ and S₂ the bounds on the curve's first and second derivatives over the box and R the most |C − p| reaches on it,
    /// nor than its middle's distance less S₁ h, nor than its cut poles' box (whose hull holds it). Null where no bound holds
    /// for the curve (an offset curve's).
    /// </summary>
    public static (double Floor, double Distance, double T, Point3D At)? PointFloor(in Point3D p, in Edge edge, double limit, double tolerance)
    {
        if (Element.Of(edge) is not { } e || e.OwnCurve is not { } curve)
        {
            return null;
        }

        double best = limit, bestT = double.NaN, floor = double.PositiveInfinity;
        Point3D bestAt = default;
        var boxes = new PriorityQueue<(double T0, double T1), double>();
        boxes.Enqueue((e.U0, e.U1), 0.0);
        int count = 0;
        while (boxes.TryDequeue(out var box, out double below))
        {
            if (below >= best - tolerance || ++count > PointBudget)
            {
                // Every box left is no nearer than this one
                floor = Math.Min(floor, below);
                break;
            }

            double c = 0.5 * (box.T0 + box.T1), h = 0.5 * (box.T1 - box.T0);
            curve.D1(c, out Point3D q, out Vector3D d1);
            var r = new Vector3D(p, q);
            double g = r.MagnitudeSquared, d = Math.Sqrt(g);
            if (d < best - tolerance && Refined(curve, p, c, e.U0, e.U1) is var (t, at, dt) && dt < best - tolerance)
            {
                (best, bestT, bestAt) = (dt, t, at);
            }

            PoleBounds.Sizes sizes = e.Over(box.T0, box.T1, 0, 0, out Point3D[]? poles);
            double reach = d + sizes.U * h;
            double square = g - 2 * Math.Abs(r.Dot(d1)) * h - (sizes.U * sizes.U + reach * sizes.UU) * h * h;
            double? crease = e.Creases?.InsideU(box.T0, box.T1);
            if (crease is { } corner)
            {
                // The second derivative's bound doesn't hold across a corner (decision 3454): divided there, once it is a
                // candidate itself, which Newton's method stops short of
                (square, c) = (0, corner);
                Point3D there = curve.Value(corner);
                if (there.DistanceTo(p) is var away && away < best - tolerance)
                {
                    (best, bestT, bestAt) = (away, corner, there);
                }
            }

            double lower = Math.Max(d - sizes.U * h, Math.Sqrt(Math.Max(0, square)));
            if (poles is { Length: > 0 })
            {
                var hull = new Kerf.Engine.Geometry.Bounds.Box();
                foreach (Point3D x in poles)
                {
                    hull.Add(x);
                }

                hull.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
                double dx = Math.Max(0, Math.Max(x0 - p.X, p.X - x1)), dy = Math.Max(0, Math.Max(y0 - p.Y, p.Y - y1)), dz = Math.Max(0, Math.Max(z0 - p.Z, p.Z - z1));
                lower = Math.Max(lower, Math.Sqrt(dx * dx + dy * dy + dz * dz));
            }

            lower = Math.Max(below, lower);
            if (!double.IsFinite(lower))
            {
                return (0, best, bestT, bestAt);
            }

            if (lower >= best - tolerance || h <= 1e-15 * (1 + Math.Abs(c)))
            {
                floor = Math.Min(floor, lower);
                continue;
            }

            boxes.Enqueue((box.T0, c), lower);
            boxes.Enqueue((c, box.T1), lower);
        }

        return (Math.Max(0, floor), best, bestT, bestAt);

        // Newton's method on |C(t) − p|² within the run, each step kept only if nearer
        static (double T, Point3D At, double Distance) Refined(CurveAdaptorBase curve, in Point3D p, double t, double t0, double t1)
        {
            Point3D at = curve.Value(t);
            double d = at.DistanceTo(p);
            for (int k = 0; k < 30; k++)
            {
                curve.D2(t, out Point3D x, out Vector3D d1, out Vector3D d2);
                var r = new Vector3D(p, x);
                double slope = r.Dot(d1), bend = d1.Dot(d1) + r.Dot(d2);
                if (!(bend > 0))
                {
                    break;
                }

                double next = Math.Clamp(t - slope / bend, t0, t1);
                Point3D q = curve.Value(next);
                double dq = q.DistanceTo(p);
                if (!(dq < d))
                {
                    break;
                }

                (t, at, d) = (next, q, dq);
            }

            return (t, at, d);
        }
    }

    // The boxes a tightening may divide besides as many as the settling took (decision 2854)
    private const int TightenBudget = 256;

    // The most boxes one search divides the pair into: more for two curves, whose boxes are cheap and whose distance is
    // the one most often reached all along them (two sweeps seen as curves)
    private const int Budget = 8000, CurvesBudget = 30000;

    // The share of the distance within which a pair is proved the least, besides the tolerance: a distance reached all
    // along a curve (a peg in its offset hole) is proved in boxes about as long as the root of this share, not the
    // tolerance's (decision 2721)
    internal const double Share = 1e-3;

    /// <summary>
    /// Whether OCCT's extrema for the pair are its own closed forms, complete (decision 2726): two planes
    /// (Extrema_ExtElSS); a line or a circle against a plane, a cylinder or a sphere (Extrema_ExtElCS); two lines or circles
    /// (Extrema_ExtElC). Every other pair is answered exactly (PairExact) or searched.
    /// </summary>
    public static bool IsLeft(in Shape a, in Shape b)
    {
        static CurveKind? Curve(in Shape s) => s.Type == ShapeKind.Edge ? new EdgeCurveAdaptor(ShapeCasts.Edge(s)).GetType() : null;
        static SurfaceKind? Surface(in Shape s) => s.Type == ShapeKind.Face ? new FaceSurfaceAdaptor(ShapeCasts.Face(s), false).GetType() : null;
        static bool Conic(CurveKind? k) => k is CurveKind.Line or CurveKind.Circle;
        static bool Simple(SurfaceKind? k) => k is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Sphere;
        return (Surface(a), Surface(b), Curve(a), Curve(b)) switch
        {
            (SurfaceKind.Plane, SurfaceKind.Plane, _, _) => true,
            (null, null, var ca, var cb) => Conic(ca) && Conic(cb),
            (null, var sb, var ca, _) => Conic(ca) && Simple(sb),
            (var sa, null, _, var cb) => Conic(cb) && Simple(sa),
            _ => false,
        };
    }

    /// <summary>
    /// Kerf (decision 2795, as the review of it amended): of the pairs <see cref="IsLeft"/> leaves to OCCT, those whose
    /// extrema OCCT finds by an iteration, not a closed form: two circles neither coplanar nor coaxial (Extrema_ExtCC's
    /// iterative solver), proved only to the search's share, as nothing bounds how near the iteration came.
    /// </summary>
    public static bool IsIterativeLeft(in Shape a, in Shape b)
    {
        if (a.Type != ShapeKind.Edge || b.Type != ShapeKind.Edge)
        {
            return false;
        }

        var ca = new EdgeCurveAdaptor(ShapeCasts.Edge(a));
        var cb = new EdgeCurveAdaptor(ShapeCasts.Edge(b));
        if (ca.GetType() != CurveKind.Circle || cb.GetType() != CurveKind.Circle)
        {
            return false;
        }

        Circle3D x = ca.Circle(), y = cb.Circle();
        var nx = new Vector3D(x.Axis.Direction);
        var ny = new Vector3D(y.Axis.Direction);
        bool parallel = Math.Abs(Math.Abs(nx.Dot(ny)) - 1) < 1e-12;
        var between = new Vector3D(x.Origin, y.Origin);
        // Coplanar: parallel axes and the centres in one plane; coaxial: parallel axes through both centres
        bool coplanar = parallel && Math.Abs(between.Dot(nx)) <= 1e-12 * (1 + between.Magnitude);
        bool coaxial = parallel && between.Cross(nx).Magnitude <= 1e-12 * (1 + between.Magnitude);
        return !coplanar && !coaxial;
    }

    /// <summary>
    /// Searches the pair for points nearer than <paramref name="limit"/> (a distance already found, to this pair or
    /// another, and no greater than the distance of either's boundary from the other), to within
    /// <paramref name="tolerance"/>. The distance between the shapes' boxes, <paramref name="boxDistance"/>, is the bound
    /// given where a shape can't be searched.
    /// </summary>
    public static Outcome Search(in Shape a, in Shape b, double limit, double tolerance, double boxDistance)
    {
        AssertLimit(a, b, limit, tolerance);
        State? search = null;
        try
        {
            // A degenerate edge (a pole's) is a point, its vertex, measured already
            if ((a.Type == ShapeKind.Edge && Tool.Degenerated(ShapeCasts.Edge(a))) || (b.Type == ShapeKind.Edge && Tool.Degenerated(ShapeCasts.Edge(b))))
            {
                return new Outcome(null, null, limit, true, limit, Floor: Bound.Of(limit - tolerance));
            }

            if (Element.Of(a) is not { } ea || Element.Of(b) is not { } eb)
            {
                return new Outcome(null, null, limit, false, Math.Max(0.0, boxDistance));
            }

            // A thread's pair by its screw, where one of them is a helicoid or a helix (decision 2750); else as before
            Shape sa = a, sb = b;
            return WithScrew(ea, eb, sa, sb, limit, tolerance, () => Searched(ea, eb, sa, sb, limit, tolerance, ref search)) ?? Searched(ea, eb, sa, sb, limit, tolerance, ref search);
        }
        catch (Exception e) when (Foundation.Refusal.IsFailure(e))
        {
            // A shape that couldn't be evaluated somewhere: nothing more is proved, but a pair found is real
            return new Outcome(search?.FoundA, search?.FoundB, search?.Best ?? limit, false,
                               Math.Max(0.0, Math.Min(boxDistance, search?.Best ?? double.PositiveInfinity)));
        }
    }

    // The limit's contract: no greater than either shape's boundary's distance from the other, which a proven outcome's
    // claim, no pair nearer than its distance less the share, relies on, as a box that slopes all across is set aside
    // unbounded, its pairs' nearest being on a boundary. An outcome's Floor doesn't rely on it: it bounds the pairs inside
    // both, and the boundaries' pairs are measured apart, each with its own floor in DistanceSS's proved floor (decision
    // 2852). Checked where it can be cheaply, in debug builds: the boundary's distance is no more than any two vertices'
    // (DistanceShapeShape measures those first), within the tolerance a distance is kept to
    [System.Diagnostics.Conditional("DEBUG")]
    private static void AssertLimit(in Shape a, in Shape b, double limit, double tolerance)
    {
        System.Diagnostics.Debug.Assert(limit >= 0, $"a search's limit, {limit}, is a distance");
        var others = b.SubShapes<Vertex>().Select(v => Tool.Pnt(v)).ToList();
        double least = double.PositiveInfinity;
        foreach (Vertex v in a.SubShapes<Vertex>())
        {
            Point3D p = Tool.Pnt(v);
            foreach (Point3D q in others)
            {
                least = Math.Min(least, p.DistanceTo(q));
            }
        }

        System.Diagnostics.Debug.Assert(limit <= least + 2 * tolerance,
                                        $"a search's limit, {limit}, is further than two of the shapes' vertices are apart, {least}");
    }

    // The pair by closed forms where it has one, else searched over both shapes' parameters
    private static Outcome Searched(Element ea, Element eb, in Shape a, in Shape b, double limit, double tolerance, ref State? search)
    {
        // A closed form, where the pair has one (decision 2726)
        if (Exact(ea, eb, a, b, limit, tolerance) is { } exact && !IsSideUndecided(ea, eb))
        {
            return exact;
        }

        // A sphere is its centre's points r away: a pair is no nearer than the centre's distance from the other less r
        if (Ball.Of(ea, eb, a, b) is var (sphere, other, sphereFirst)
            && Ball.Search(sphere, other, sphereFirst, limit, tolerance) is { } ball && !IsSideUndecided(ea, eb))
        {
            return ball;
        }

        // A plane face is searched as heights over its plane: a pair is at least as far apart as the other's point's
        // height and its distance, in the plane, from the face's parameters' box; where that doesn't settle the pair is
        // searched over both
        if (Flat.Of(ea, eb) is var (plane, against, planeFirst) && Flat.Search(plane, against, planeFirst, limit, tolerance) is { } flat && !IsSideUndecided(ea, eb))
        {
            return flat;
        }

        // Two sweeps along one direction (extrusions, cylinders) are as far apart as their curves seen along it, where
        // their heights meet, and no nearer anywhere: searched as those curves, a distance reached all along the sweeps
        // (a peg in its offset hole) is a point's of the curves, not a line's
        if (Sweeps.Along(ea, eb) is var (pa, pb, realise, apart))
        {
            search = new State(pa, pb, limit, tolerance, realise, planar: true, apart: apart);
            search.Run();
            if (search.IsUnsettledAcrossCreases)
            {
                search.TakeNearerOf(new State(pa.WithoutCreases(), pb.WithoutCreases(), limit, tolerance, realise, planar: true, apart: apart));
            }

            if (!IsSideUndecided(ea, eb))
            {
                return new Outcome(search.FoundA, search.FoundB, search.Best, search.Unsettled >= search.Best - search.Proof,
                                   Math.Max(0.0, Math.Min(search.Unsettled, search.Best)), Floor: Bound.Of(search.Floor));
            }
        }

        search = new State(ea, eb, limit, tolerance);

        search.Run();
        if (search.IsUnsettledAcrossCreases)
        {
            Element pa1 = ea.WithoutCreases(), pb1 = eb.WithoutCreases();
            search.TakeNearerOf(new State(pa1, pb1, limit, tolerance));
            (ea.IsSideUndecided, eb.IsSideUndecided) = (ea.IsSideUndecided || pa1.IsSideUndecided, eb.IsSideUndecided || pb1.IsSideUndecided);
        }

        return new Outcome(search.FoundA, search.FoundB, search.Best, search.Unsettled >= search.Best - search.Proof,
                           Math.Max(0.0, Math.Min(search.Unsettled, search.Best)), Floor: Bound.Of(search.Floor), OnBoundary: search.OnBoundary);
    }

    // Decision 3474: a point of one of the faces couldn't be told in or out. What a closed form or a search in fewer
    // parameters made of it isn't kept: the search over both leaves such a pair unsettled, at its distance
    private static bool IsSideUndecided(Element a, Element b) => a.IsSideUndecided || b.IsSideUndecided;

    /// <summary>The points whose side of a trimmed face's boundary was worked out on this thread, for the tests (decision 84201).</summary>
    [ThreadStatic]
    internal static int s_sidesClassified;

    // One of the pair: an edge's curve or a face's surface over its parameters, the bounds on its derivatives, and for an
    // offset face the surface it is offset from, searched in its place (each offset point is within |d| of its basis point)
    private sealed class Element
    {
        public readonly bool IsFace;
        public readonly Face Face;
        public readonly double U0, U1, V0, V1;
        public readonly double Shift;
        public readonly SurfaceAdaptorBase? Analytic;
        private readonly SurfaceAdaptorBase? _surface;
        private readonly SurfaceAdaptorBase? _own;
        private readonly CurveAdaptorBase? _curve;
        private readonly PoleBounds? _poles;
        private readonly Func<double, double, double, double, PoleBounds.Sizes>? _closed;
        private readonly double _faceTolerance;
        private readonly FaceClassifier _classifier = new();
        private FaceExplorer? _explorer;
        private bool? _natural;
        private bool _secondDerivatives = true;
        // The points classified, or put by (Defer), their states then not worked out: the first Remembered of them
        private readonly List<(double U, double V, Containment? State)> _classified = [];
        private const int Remembered = 64;

        /// <summary>Whether a point's side of the face's boundary couldn't be told (decision 3474).</summary>
        public bool IsSideUndecided;

        private Element(in Face face, SurfaceAdaptorBase surface, SurfaceAdaptorBase own, PoleBounds? poles,
                        Func<double, double, double, double, PoleBounds.Sizes>? closed, double shift, SurfaceAdaptorBase? analytic)
        {
            (IsFace, Face, _surface, _own, _poles, _closed, Shift, Analytic) = (true, face, surface, own, poles, closed, shift, analytic);
            Creases = poles?.Creases;
            BrepTools.UVBounds(face, out U0, out U1, out V0, out V1);
            _faceTolerance = FootSide.Tolerance(face, own);
        }

        private Element(CurveAdaptorBase curve, PoleBounds? poles, Func<double, double, double, double, PoleBounds.Sizes>? closed)
        {
            (IsFace, _curve, _poles, _closed) = (false, curve, poles, closed);
            Creases = poles?.Creases;
            (U0, U1, V0, V1) = (curve.FirstParameter(), curve.LastParameter(), 0, 0);
        }

        public SurfaceAdaptorBase? OwnSurface => IsFace ? _own : null;

        public bool IsNatural => IsFace && (_natural ??= Natural());

        public static Element OfProjected(CurveAdaptorBase curve, PoleBounds.Sizes sizes) =>
            new(curve, null, (_, _, _, _) => sizes);

        public static Element OfProjected(CurveAdaptorBase curve, PoleBounds poles) => new(curve, poles, null);

        public static Element OfProjected(CurveAdaptorBase curve, Func<double, double, double, double, PoleBounds.Sizes> sizes, Creases? creases) =>
            new(curve, null, sizes) { Creases = creases };

        public CurveAdaptorBase? OwnCurve => IsFace ? null : _curve;

        public PoleBounds? Poles => _poles;

        /// <summary>Where the searched shape is only continuous (decision 3454); null where nowhere, as every closed form is.</summary>
        public Creases? Creases { get; private set; }

        /// <summary>The same shape searched as if it had no crease: what is found is real, what is proved is not.</summary>
        public Element WithoutCreases()
        {
            var same = (Element)MemberwiseClone();
            same.Creases = null;
            return same;
        }

        public static Element? Of(in Shape shape)
        {
            if (shape.Type == ShapeKind.Edge)
            {
                Edge edge = ShapeCasts.Edge(shape);
                if (Tool.Degenerated(edge) || !Tool.IsGeometric(edge))
                {
                    return null;
                }

                var curve = new EdgeCurveAdaptor(edge);
                Tool.Curve(edge, out Placement location, out _, out _);
                double scale = Math.Abs(location.Transform.ScaleFactor);
                Func<double, double, double, double, PoleBounds.Sizes>? closed = curve.GetType() switch
                {
                    // A line's parameter is its length; a conic's derivatives are no larger than its larger radius
                    CurveKind.Line => (_, _, _, _) => new PoleBounds.Sizes(scale, 0, 0, 0, 0),
                    CurveKind.Circle => Constant(curve.Circle().Radius, curve.Circle().Radius),
                    CurveKind.Ellipse => Constant(curve.Ellipse().MajorRadius, curve.Ellipse().MajorRadius),
                    _ => null,
                };
                if (closed is not null)
                {
                    return new Element(curve, null, closed);
                }

                return PoleBounds.OfCurve(edge) is { } bounds && Within(bounds, curve.FirstParameter(), curve.LastParameter(), 0, 0)
                    ? new Element(curve, bounds, null) : null;
            }

            if (shape.Type != ShapeKind.Face)
            {
                return null;
            }

            Face face = ShapeCasts.Face(shape);
            var own = new FaceSurfaceAdaptor(face, false);
            Surface? geometry = Tool.Surface(face, out Placement placed);
            if (geometry is null)
            {
                return null;
            }

            double s = Math.Abs(placed.Transform.ScaleFactor);
            BrepTools.UVBounds(face, out double fu0, out double fu1, out double fv0, out double fv1);
            switch (own.GetType())
            {
                case SurfaceKind.Plane:
                    return new Element(face, own, own, null, (_, _, _, _) => new PoleBounds.Sizes(s, s, 0, 0, 0), 0, own);
                case SurfaceKind.Cylinder:
                {
                    double r = own.Cylinder().Radius;
                    return new Element(face, own, own, null, (_, _, _, _) => new PoleBounds.Sizes(r, s, r, 0, 0), 0, own);
                }
                case SurfaceKind.Sphere:
                {
                    double r = own.Sphere().Radius;
                    return new Element(face, own, own, null, Constant2(r, r, r, r, r), 0, own);
                }
                case SurfaceKind.Torus:
                {
                    double big = own.Torus().MajorRadius + own.Torus().MinorRadius, r = own.Torus().MinorRadius;
                    return new Element(face, own, own, null, Constant2(big, r, big, r, r), 0, own);
                }
                case SurfaceKind.Cone:
                {
                    // S = O + (R + v sin a)(cos u X + sin u Y) + v cos a Z: |S_u| is the radius, at most at an end of v
                    Cone3D cone = own.Cone();
                    double sine = Math.Abs(Math.Sin(cone.SemiAngle.Radians)), radius = cone.ReferenceRadius;
                    return new Element(face, own, own, null, (_, _, v0, v1) =>
                    {
                        double most = Math.Max(Math.Abs(radius + v0 * Math.Sin(cone.SemiAngle.Radians)), Math.Abs(radius + v1 * Math.Sin(cone.SemiAngle.Radians)));
                        return new PoleBounds.Sizes(most, s, most, 0, sine);
                    }, 0, own);
                }
            }

            if (PoleBounds.OfAny(face) is { } poles)
            {
                return Within(poles, fu0, fu1, fv0, fv1) ? new Element(face, own, own, poles, null, 0, null) : null;
            }

            if (PoleBounds.OfOffsetBasis(face) is var (basisPoles, basis, distance) && Within(basisPoles, fu0, fu1, fv0, fv1))
            {
                return new Element(face, new TransformedSurface(basis, placed.Transform), own, basisPoles, null, Math.Abs(distance), null);
            }

            return null;
        }

        private static Func<double, double, double, double, PoleBounds.Sizes> Constant(double speed, double bend) =>
            (_, _, _, _) => new PoleBounds.Sizes(speed, 0, bend, 0, 0);

        private static Func<double, double, double, double, PoleBounds.Sizes> Constant2(double u, double v, double uu, double vv, double uv) =>
            (_, _, _, _) => new PoleBounds.Sizes(u, v, uu, vv, uv);

        // The bounds hold over the poles' knots only
        private static bool Within(PoleBounds poles, double u0, double u1, double v0, double v1)
        {
            var (a, b, c, d) = poles.Domain;
            double slack = 1e-9 * (1 + Math.Max(Math.Abs(u1), Math.Abs(v1)));
            return u0 >= a - slack && u1 <= b + slack && (v0 == v1 || (v0 >= c - slack && v1 <= d + slack));
        }

        public PoleBounds.Sizes Over(double u0, double u1, double v0, double v1) =>
            _closed is { } c ? c(u0, u1, v0, v1) : IsFace ? _poles!.Over(u0, u1, v0, v1) : _poles!.Over(u0, u1, 0, 1);

        private readonly List<Point3D> _cut = [];

        // As Over, with the poles cut to the box where the shape is a B-spline's or a Bézier's own (their convex hull holds
        // it there); null otherwise
        public PoleBounds.Sizes Over(double u0, double u1, double v0, double v1, out Point3D[]? poles)
        {
            if (_closed is { } c || _poles is null)
            {
                poles = null;
                return Over(u0, u1, v0, v1);
            }

            PoleBounds.Sizes sizes = IsFace ? _poles.Over(u0, u1, v0, v1, _cut) : _poles.Over(u0, u1, 0, 1, _cut);
            poles = _cut.Count > 0 ? [.. _cut] : null;
            return sizes;
        }

        // The searched point and first derivatives (a curve's in U)
        public void D1(double u, double v, out Point3D p, out Vector3D du, out Vector3D dv)
        {
            if (IsFace)
            {
                _surface!.D1(u, v, out p, out du, out dv);
            }
            else
            {
                _curve!.D1(u, out p, out du);
                dv = default;
            }
        }

        // The shape's own point
        public Point3D Own(double u, double v) => IsFace ? _own!.Value(u, v) : _curve!.Value(u);

        // The nearest point of the shape's own geometry to a point, by Newton's method from (u, v), within its parameters
        public (double U, double V) Project(in Point3D target, double u, double v) => Project(target, u, v, (U0, U1, V0, V1));

        // Within a part of them: a crease, where one of the ranges is a point
        public (double U, double V) Project(in Point3D target, double u, double v, (double U0, double U1, double V0, double V1) within)
        {
            if (!IsFace)
            {
                double f = _curve!.Value(u).DistanceSquaredTo(target);
                for (int step = 0; step < 50; step++)
                {
                    _curve.D2(u, out Point3D at, out Vector3D d1, out Vector3D d2);
                    var r = new Vector3D(target, at);
                    double g = r.Dot(d1), h = d1.Dot(d1) + r.Dot(d2);
                    double du = h > 0 ? -g / h : -g / Math.Max(1e-300, d1.Dot(d1));
                    double scale = 1, nu = u, nf = f;
                    for (int halving = 0; halving < 30; halving++)
                    {
                        nu = Math.Clamp(u + scale * du, within.U0, within.U1);
                        nf = _curve.Value(nu).DistanceSquaredTo(target);
                        if (nf <= f)
                        {
                            break;
                        }

                        scale /= 2;
                    }

                    if (!(nf <= f))
                    {
                        break;
                    }

                    bool settled = Math.Abs(nu - u) <= 1e-15 * (1 + Math.Abs(u));
                    (u, f) = (nu, nf);
                    if (settled)
                    {
                        break;
                    }
                }

                return (u, 0);
            }

            double fs = _own!.Value(u, v).DistanceSquaredTo(target);
            for (int step = 0; step < 50; step++)
            {
                Point3D at;
                Vector3D su, sv, suu = default, svv = default, suv = default;
                if (_secondDerivatives)
                {
                    try
                    {
                        _own.D2(u, v, out at, out su, out sv, out suu, out svv, out suv);
                    }
                    catch (Exception e) when (Foundation.Refusal.IsFailure(e))
                    {
                        _secondDerivatives = false;
                        _own.D1(u, v, out at, out su, out sv);
                    }
                }
                else
                {
                    _own.D1(u, v, out at, out su, out sv);
                }

                var r = new Vector3D(target, at);
                double gu = r.Dot(su), gv = r.Dot(sv);
                double huu = su.Dot(su) + r.Dot(suu), hvv = sv.Dot(sv) + r.Dot(svv), huv = su.Dot(sv) + r.Dot(suv);
                double det = huu * hvv - huv * huv, du, dv;
                if (within.U0 == within.U1 || within.V0 == within.V1)
                {
                    // Along one parameter only (or none): the other's slope and bend are a crease's one side's
                    du = within.U0 == within.U1 ? 0 : -gu / (huu > 0 ? huu : Math.Max(1e-300, su.Dot(su)));
                    dv = within.V0 == within.V1 ? 0 : -gv / (hvv > 0 ? hvv : Math.Max(1e-300, sv.Dot(sv)));
                }
                else if (det > 0 && huu > 0)
                {
                    (du, dv) = (-(hvv * gu - huv * gv) / det, -(huu * gv - huv * gu) / det);
                }
                else
                {
                    double k = 1 / Math.Max(1e-300, su.Dot(su) + sv.Dot(sv));
                    (du, dv) = (-gu * k, -gv * k);
                }

                double scale = 1, nu = u, nv = v, nf = fs;
                for (int halving = 0; halving < 30; halving++)
                {
                    nu = Math.Clamp(u + scale * du, within.U0, within.U1);
                    nv = Math.Clamp(v + scale * dv, within.V0, within.V1);
                    nf = _own.Value(nu, nv).DistanceSquaredTo(target);
                    if (nf <= fs)
                    {
                        break;
                    }

                    scale /= 2;
                }

                if (!(nf <= fs))
                {
                    break;
                }

                bool settled = Math.Abs(nu - u) <= 1e-15 * (1 + Math.Abs(u)) && Math.Abs(nv - v) <= 1e-15 * (1 + Math.Abs(v));
                (u, v, fs) = (nu, nv, nf);
                if (settled)
                {
                    break;
                }
            }

            return (u, v);
        }

        // The shape's own point and its first and second derivatives (a face's in d[0], d[1] and dd[0] = uu, dd[1] = uv,
        // dd[2] = vv; a curve's in d[0] and dd[0]); false where the second derivatives aren't to be had
        public bool D2Own(double u, double v, out Point3D p, Span<Vector3D> d, Span<Vector3D> dd)
        {
            try
            {
                if (IsFace)
                {
                    _own!.D2(u, v, out p, out Vector3D su, out Vector3D sv, out Vector3D suu, out Vector3D svv, out Vector3D suv);
                    (d[0], d[1], dd[0], dd[1], dd[2]) = (su, sv, suu, suv, svv);
                }
                else
                {
                    _curve!.D2(u, out p, out Vector3D c1, out Vector3D c2);
                    (d[0], dd[0]) = (c1, c2);
                }

                return true;
            }
            catch (Exception e) when (Foundation.Refusal.IsFailure(e))
            {
                p = default;
                return false;
            }
        }

        // Whether a point of the parameters is inside the shape (an edge's always is; a point on a face's boundary is the
        // edges', so not)
        public Containment Classify(double u, double v)
        {
            if (!IsFace)
            {
                return Containment.In;
            }

            // Nothing more to remember, and the side of a face that is its parameters' box is cheaper worked out than found
            if (RemembersAll && IsNatural)
            {
                return Classified(u, v);
            }

            ReadOnlySpan<(double U, double V, Containment? State)> known = CollectionsMarshal.AsSpan(_classified);
            for (int i = 0; i < known.Length; i++)
            {
                ref readonly var at = ref known[i];
                if (at.U == u && at.V == v)
                {
                    return StateAt(i);
                }
            }

            Containment state = Classified(u, v);
            if (_classified.Count < Remembered)
            {
                _classified.Add((u, v, state));
            }

            return state;
        }

        // Decision 84201: puts a point by for KnownOut and Side, which read the points classified before, without working
        // out its state, which they do only where the point is in the box they are asked about
        public void Defer(double u, double v)
        {
            if (RemembersAll)
            {
                return;
            }

            foreach (ref readonly var at in CollectionsMarshal.AsSpan(_classified))
            {
                if (at.U == u && at.V == v)
                {
                    return;
                }
            }

            // On a face that is its parameters' box the side is a few comparisons, fewer than asking later
            _classified.Add((u, v, IsNatural ? Classified(u, v) : (Containment?)null));
        }

        // Whether no point classified from here on is kept for KnownOut and Side
        public bool RemembersAll => !IsFace || _classified.Count >= Remembered;

        private Containment StateAt(int i)
        {
            var (u, v, known) = _classified[i];
            if (known is { } state)
            {
                return state;
            }

            state = Classified(u, v);
            _classified[i] = (u, v, state);
            return state;
        }

        private Containment Classified(double u, double v)
        {
            Containment state;
            _natural ??= Natural();
            if (_natural.Value)
            {
                double su = 1e-12 * (1 + Math.Abs(U0) + Math.Abs(U1)), sv = 1e-12 * (1 + Math.Abs(V0) + Math.Abs(V1));
                // Outside the box is out: a natural face's foot found off its own parameters isn't on it
                state = u > U0 + su && u < U1 - su && v > V0 + sv && v < V1 - sv ? Containment.In
                    : u >= U0 - su && u <= U1 + su && v >= V0 - sv && v <= V1 + sv ? Containment.On : Containment.Out;
            }
            else
            {
                _explorer ??= FootSide.Explorer(Face);
                s_sidesClassified++;
                _classifier.Perform(_explorer, new Point2D(u, v), _faceTolerance);
                state = _classifier.State();
                IsSideUndecided |= _classifier.IsUndecided;
            }

            return state;
        }

        // The side of the face a box all of whose pairs are nearer than the nearest found lies on (it holds no boundary
        // point): a point already classified in it tells; else its centre
        public Containment Side(double u0, double u1, double v0, double v1, double cu, double cv)
        {
            if (!IsFace)
            {
                return Containment.In;
            }

            ReadOnlySpan<(double U, double V, Containment? State)> known = CollectionsMarshal.AsSpan(_classified);
            for (int i = 0; i < known.Length; i++)
            {
                ref readonly var at = ref known[i];
                if (at.U >= u0 && at.U <= u1 && at.V >= v0 && at.V <= v1 && StateAt(i) is var state and (Containment.In or Containment.Out))
                {
                    return state;
                }
            }

            return Classify(cu, cv);
        }

        // Decision 2852, as its review amended: whether a box of the face's parameters is wholly outside it, known without
        // the search's limit: no piece of any edge's pcurve meets the box (each piece's box from its curve's bounds, the
        // poles' hull for a B-spline), so the box is wholly in or wholly out, and its centre says which. A face whose
        // pcurves can't all be had isn't decided
        public bool WhollyOut(double u0, double u1, double v0, double v1, double cu, double cv)
        {
            if (!IsFace || (_trims ??= Trims()) is not { } trims)
            {
                return false;
            }

            foreach (var (a0, a1, b0, b1) in trims)
            {
                if (a0 <= u1 && a1 >= u0 && b0 <= v1 && b1 >= v0)
                {
                    return false;
                }
            }

            return Side(u0, u1, v0, v1, cu, cv) == Containment.Out;
        }

        private List<(double U0, double U1, double V0, double V1)>? _trims;
        private bool _noTrims;

        /// <summary>The boxes the outside test reads (null where it doesn't decide the face), for the tests.</summary>
        internal IReadOnlyList<(double U0, double U1, double V0, double V1)>? TrimBoxes => _trims ??= Trims();

        // The boxes of the face's pcurves, each edge's in sixteen pieces, enlarged by a little more than their rounding;
        // null where an edge has no pcurve on the face, or one whose box isn't proved (decision 2856, round 3)
        private List<(double U0, double U1, double V0, double V1)>? Trims()
        {
            if (_noTrims)
            {
                return null;
            }

            var trims = new List<(double, double, double, double)>();
            foreach (Edge edge in Face.SubShapes<Edge>())
            {
                if (Tool.CurveOnSurface(edge, Face, out double first, out double last) is not { } curve)
                {
                    _noTrims = true;
                    return null;
                }

                for (int i = 0; i < 16; i++)
                {
                    var box = new Kerf.Engine.Geometry.Bounds.Box2d();
                    // The bounds' own word whether the box is proved, not a list of kinds kept here (decision 2857): a box
                    // from samples anywhere in the chain leaves the face undecided
                    Kerf.Engine.Geometry.Bounds.Add2dCurve.Add(curve, first + (last - first) * i / 16, first + (last - first) * (i + 1) / 16, 0, ref box, out bool proved);
                    if (box.IsVoid || !proved)
                    {
                        _noTrims = true;
                        return null;
                    }

                    box.Get(out double a0, out double b0, out double a1, out double b1);
                    double slack = 1e-9 * (1 + Math.Abs(a0) + Math.Abs(a1) + Math.Abs(b0) + Math.Abs(b1));
                    trims.Add((a0 - slack, a1 + slack, b0 - slack, b1 + slack));
                }
            }

            return trims;
        }

        public bool KnownOut(double u0, double u1, double v0, double v1)
        {
            // Asked for every pair of boxes: a point known to be in or on is passed over first
            ReadOnlySpan<(double U, double V, Containment? State)> known = CollectionsMarshal.AsSpan(_classified);
            for (int i = 0; i < known.Length; i++)
            {
                ref readonly var at = ref known[i];
                if (at.State is null or Containment.Out && at.U >= u0 && at.U <= u1 && at.V >= v0 && at.V <= v1 && StateAt(i) == Containment.Out)
                {
                    return true;
                }
            }

            return false;
        }

        // Whether the face is the whole of its parameters' box (every edge's curve on it along a side)
        private bool Natural()
        {
            double su = 1e-9 * (1 + Math.Abs(U0) + Math.Abs(U1)), sv = 1e-9 * (1 + Math.Abs(V0) + Math.Abs(V1));
            foreach (Edge edge in Face.SubShapes<Edge>())
            {
                if (Tool.CurveOnSurface(edge, Face, out double first, out double last) is not { } curve)
                {
                    return false;
                }

                bool onU0 = true, onU1 = true, onV0 = true, onV1 = true;
                for (int i = 0; i <= 8; i++)
                {
                    Point2D q = curve.Evaluate(first + (last - first) * i / 8);
                    onU0 &= Math.Abs(q.X - U0) <= su;
                    onU1 &= Math.Abs(q.X - U1) <= su;
                    onV0 &= Math.Abs(q.Y - V0) <= sv;
                    onV1 &= Math.Abs(q.Y - V1) <= sv;
                }

                if (!(onU0 || onU1 || onV0 || onV1))
                {
                    return false;
                }
            }

            return true;
        }
    }

    private readonly record struct Box(double U0, double U1, double V0, double V1, PoleBounds.Sizes Sizes, double Area, Point3D[]? Poles = null)
    {
        public double CU => 0.5 * (U0 + U1);
        public double CV => 0.5 * (V0 + V1);
        public double HU => 0.5 * (U1 - U0);
        public double HV => 0.5 * (V1 - V0);
        public double Measure => (Along.U ? 1 : U1 - U0) * Math.Max(V1 - V0, 1e-300);

        // Whether it is a crease's (decision 3454), of no width in U, or in V: a point or a line of the shape, not a part
        public (bool U, bool V) Along { get; init; }

        public bool IsCrease => Along.U || Along.V;

        // The parameters a search from it may move in: the shape's, but along a crease the crease's
        public (double U0, double U1, double V0, double V1) Free(Element e) =>
            (Along.U ? U0 : e.U0, Along.U ? U1 : e.U1, Along.V ? V0 : e.V0, Along.V ? V1 : e.V1);

        // Its creases inside it, where it is to be divided, and across which no bound with a second derivative holds
        public (double? U, double? V) Inside(Element e) => e.Creases is { } c
            ? (c.InsideU(U0, U1), e.IsFace ? c.InsideV(V0, V1) : null) : default;

        // Where the distance slopes all across it, down in U and V as given (0: it doesn't): the crease it slopes to, on
        // which its least then is, as past a crease the distance can rise again; null where a side it slopes to is
        // none, or the shape's own end, so its nearest isn't in it
        public Box? Down(Element e, int u, int v)
        {
            if (e.Creases is not { } c)
            {
                return u == 0 && v == 0 ? this : null;
            }

            double toU = u < 0 ? U0 : U1, toV = v < 0 ? V0 : V1;
            if ((u != 0 && !(toU > e.U0 && toU < e.U1 && c.AtU(toU))) || (v != 0 && !(toV > e.V0 && toV < e.V1 && c.AtV(toV))))
            {
                return null;
            }

            Box box = u != 0 ? OnU(toU) : this;
            return v != 0 ? box.OnV(toV) : box;
        }

        private Box OnU(double at) => this with { U0 = at, U1 = at, Area = double.NaN, Along = (true, Along.V) };

        private Box OnV(double at) => this with { V0 = at, V1 = at, Area = double.NaN, Along = (Along.U, true) };

        /// <summary>The box's sides that are creases inside the shape's parameters, each as the crease's own box.</summary>
        public Box[] CreaseSides(Element e)
        {
            if (e.Creases is not { } c)
            {
                return [];
            }

            var sides = new List<Box>(4);
            foreach (double at in new[] { U0, U1 })
            {
                if (!Along.U && at > e.U0 && at < e.U1 && c.AtU(at))
                {
                    sides.Add(OnU(at));
                }
            }

            foreach (double at in new[] { V0, V1 })
            {
                if (e.IsFace && !Along.V && at > e.V0 && at < e.V1 && c.AtV(at))
                {
                    sides.Add(OnV(at));
                }
            }

            return [.. sides];
        }
    }

    private sealed class State(Element a, Element b, double limit, double tolerance, Func<Foot, Foot, (Foot A, Foot B)?>? realise = null,
                               bool planar = false, Func<Box, Box, double>? apart = null)
    {
        // Within what the search proves no pair nearer than the nearest found: the tolerance, or the share of the distance
        public double Proof => Math.Max(tolerance, Share * Best);

        private readonly double _shift = a.Shift + b.Shift;
        private int _boxes;

        // A pair found, as the shapes' own points: for two sweeps along one direction searched as their curves seen along
        // it, the points of the faces at one height, where there are any
        private bool Keep(double distance, Foot onA, Foot onB)
        {
            if (realise is null)
            {
                (Best, FoundA, FoundB) = (distance, onA, onB);
                return true;
            }

            if (realise(onA, onB) is not var (ra, rb))
            {
                return false;
            }

            (Best, FoundA, FoundB) = (distance, ra, rb);
            return true;
        }

        public double Best = limit;
        public double Unsettled = double.PositiveInfinity;
        public Foot? FoundA, FoundB;

        /// <summary>The nearest pair with a point on its face's boundary (decision 3473), so not kept; infinity where none was met.</summary>
        public double OnBoundary = double.PositiveInfinity;

        // A pair nearer than any kept, with a point on a face's boundary: the edges' distance stands for it, and where the
        // point is there only as its side couldn't be told (decision 3474) the pair is left, not proved further
        private void NoteBoundary(Containment sideA, Containment sideB, double distance)
        {
            if ((sideA == Containment.On || sideB == Containment.On) && sideA != Containment.Out && sideB != Containment.Out)
            {
                OnBoundary = Math.Min(OnBoundary, distance);
                if (IsSideUndecided(a, b))
                {
                    Unsettled = Math.Min(Unsettled, distance);
                }
            }
        }

        // The least bound of the boxes set aside by it (decision 2752): those set aside as holding no nearest pair inside
        // both (sloping, apart, outside) need none, their pairs' nearest being a boundary's, measured apart
        private double _setAside = double.PositiveInfinity;

        /// <summary>The least distance the search proved its pairs inside both shapes no nearer than (decision 2852): its
        /// boxes' bounds where it set them aside by them, and what it left; the boxes set aside as holding no nearest pair
        /// inside both need none. Infinity where every box was of those.</summary>
        public double Floor => Math.Max(0, Math.Min(_setAside, Unsettled));

        public void Run()
        {
            var boxes = new PriorityQueue<(Box A, Box B), double>();
            boxes.Enqueue((new Box(a.U0, a.U1, a.V0, a.V1, default, double.NaN), new Box(b.U0, b.U1, b.V0, b.V1, default, double.NaN)), 0.0);
            if (Divide(boxes, tightening: false, a.IsFace || b.IsFace ? Budget : CurvesBudget) && _shift == 0)
            {
                // Decision 2854: settled to the share, the boxes set aside within the tolerance of the nearest found are
                // divided further, with those still queued, for what that proves, within a budget of as many boxes as
                // the settling took (and some). Nothing nearer is looked for, so the distance found stands; where
                // the budget runs out, the boxes left bound the floor as they are
                foreach (var (pa, pb, lower) in _parked ?? [])
                {
                    if (lower < Best - tolerance)
                    {
                        boxes.Enqueue((pa, pb), lower);
                    }
                    else
                    {
                        _setAside = Math.Min(_setAside, lower);
                    }
                }

                _parked = null;
                Divide(boxes, tightening: true, TightenBudget + _boxes);
                return;
            }

            // The boxes left as they are: the queue's least bound holds for every box still in it
            if (boxes.TryPeek(out _, out double least))
            {
                _setAside = Math.Min(_setAside, least - _shift);
            }

            foreach (var (_, _, lower) in _parked ?? [])
            {
                _setAside = Math.Min(_setAside, lower);
            }

            _parked = null;
        }

        /// <summary>Whether the budget ran out before the nearest found was proved, on a shape with a crease.</summary>
        public bool IsUnsettledAcrossCreases => (a.Creases ?? b.Creases) is not null && Unsettled < Best - Proof;

        /// <summary>
        /// Runs a search that takes no heed of creases, for a pair nearer than this one's, and nothing else of it. Its boxes
        /// thin out faster, so where neither settles it can come on a nearer pair (decision 3454).
        /// </summary>
        public void TakeNearerOf(State careless)
        {
            careless.Run();
            OnBoundary = Math.Min(OnBoundary, careless.OnBoundary);
            if (careless.Best < Best && careless.FoundA is not null)
            {
                (Best, FoundA, FoundB) = (careless.Best, careless.FoundA, careless.FoundB);
            }
        }

        // The boxes set aside by their bounds but within the tolerance of the nearest found, kept for the tightening
        private List<(Box A, Box B, double Lower)>? _parked;


        // Divides the queued box pairs until the least left is within the proof of the nearest found (true), or the budget
        // runs out or a bound fails (false). Tightening, the proof is the tolerance, nothing nearer is looked for, and what
        // isn't settled is left with its bound, not unsettled: the outcome's proof is the settling's (decision 2854)
        private bool Divide(PriorityQueue<(Box A, Box B), double> boxes, bool tightening, int budget)
        {
            Span<double> m = stackalloc double[16];
            Span<double> spread = stackalloc double[4];
            double Within() => tightening ? tolerance : Proof;
            int count = 0;
            // With a crease (decision 3454) a nearer pair is taken when the tightening meets one: Newton's method stops
            // short at a crease, so the settling, done within its share, leaves more of them than on smooth shapes
            bool creased = (a.Creases ?? b.Creases) is not null;
            while (boxes.TryDequeue(out var pair, out double below))
            {
                if (below >= Best + _shift - Within())
                {
                    // Every box still queued is no nearer than this one: settling, it is queued again for the tightening
                    if (tightening)
                    {
                        _setAside = Math.Min(_setAside, below - _shift);
                    }
                    else
                    {
                        boxes.Enqueue(pair, below);
                    }

                    return true;
                }

                if (++count > budget)
                {
                    if (tightening)
                    {
                        _setAside = Math.Min(_setAside, below);
                    }
                    else
                    {
                        Unsettled = Math.Min(Unsettled, below - _shift);
                    }

                    return false;
                }

                if (!tightening)
                {
                    _boxes++;
                }

                Box ba = Bounded(a, pair.A), bb = Bounded(b, pair.B);
                PoleBounds.Sizes sa = ba.Sizes, sb = bb.Sizes;
                double hau = ba.HU, hav = ba.HV, hbu = bb.HU, hbv = bb.HV;
                a.D1(ba.CU, ba.CV, out Point3D pa, out Vector3D au, out Vector3D av);
                b.D1(bb.CU, bb.CV, out Point3D pb, out Vector3D bu, out Vector3D bv);
                var r = new Vector3D(pa, pb);
                double d = r.Magnitude;
                double reachA = sa.U * hau + sa.V * hav, reachB = sb.U * hbu + sb.V * hbv;
                var (creaseAU, creaseAV) = ba.Inside(a);
                var (creaseBU, creaseBV) = bb.Inside(b);
                bool sharpA = (creaseAU ?? creaseAV) is not null, sharpB = (creaseBU ?? creaseBV) is not null;
                double lower = d - reachA - reachB;
                if (d > 1e-300)
                {
                    // Each box comes towards the other along the line between the centres by at most its centre's first
                    // derivatives along it times the half-widths, plus its bend
                    Vector3D e = r / d;
                    double towardsA = Math.Abs(au.Dot(e)) * hau + Math.Abs(av.Dot(e)) * hav + 0.5 * (sa.UU * hau * hau + 2 * sa.UV * hau * hav + sa.VV * hav * hav);
                    double towardsB = Math.Abs(bu.Dot(e)) * hbu + Math.Abs(bv.Dot(e)) * hbv + 0.5 * (sb.UU * hbu * hbu + 2 * sb.UV * hbu * hbv + sb.VV * hbv * hbv);
                    (towardsA, towardsB) = (sharpA ? reachA : towardsA, sharpB ? reachB : towardsB);
                    lower = Math.Max(lower, d - towardsA - towardsB);
                    // A shape's box with its poles cut to it lies in their convex hull: it comes no further along the line
                    // than its furthest pole
                    if (ba.Poles is { } poleA || bb.Poles is { } poleB0)
                    {
                        double comesA = ba.Poles is { } pa2 ? Furthest(pa2, pa, e) : towardsA;
                        double comesB = bb.Poles is { } pb2 ? Furthest(pb2, pb, -e) : towardsB;
                        lower = Math.Max(lower, d - comesA - comesB);
                    }
                }

                // g = |B − A|²: its gradient, and its second derivatives' bounds (2 |X_i| |Y_j| + 2 |r| |X_ij| within a shape,
                // 2 |A_i| |B_j| across)
                double far = d + reachA + reachB;
                Span<double> g = [2 * Math.Abs(r.Dot(au)), 2 * Math.Abs(r.Dot(av)), 2 * Math.Abs(r.Dot(bu)), 2 * Math.Abs(r.Dot(bv))];
                Span<double> h = [hau, hav, hbu, hbv];
                Span<double> size = [sa.U, sa.V, sb.U, sb.V];
                for (int i = 0; i < 4; i++)
                {
                    for (int j = 0; j < 4; j++)
                    {
                        m[i * 4 + j] = 2 * size[i] * size[j];
                    }
                }

                m[0] += 2 * far * sa.UU; m[1] += 2 * far * sa.UV; m[4] += 2 * far * sa.UV; m[5] += 2 * far * sa.VV;
                m[10] += 2 * far * sb.UU; m[11] += 2 * far * sb.UV; m[14] += 2 * far * sb.UV; m[15] += 2 * far * sb.VV;
                double linear = 0, quadratic = 0;
                bool sloping = false;
                int slopes = 0; // the parameters it slopes in, a bit each
                // The rounding of a slope: a box as small as that about a least slopes one way or the other by chance
                double noise = creased ? 2e-14 * (d + new Vector3D(pa.XYZ()).Magnitude + new Vector3D(pb.XYZ()).Magnitude) : 0;
                for (int i = 0; i < 4; i++)
                {
                    double row = 0;
                    for (int j = 0; j < 4; j++)
                    {
                        row += m[i * 4 + j] * h[j];
                    }

                    linear += g[i] * h[i];
                    quadratic += row * h[i];
                    if (h[i] > 0 && g[i] > row + size[i] * noise && !(i < 2 ? sharpA : sharpB))
                    {
                        (sloping, slopes) = (true, slopes | 1 << i);
                    }
                }

                if (!sharpA && !sharpB)
                {
                    lower = Math.Max(lower, Math.Sqrt(Math.Max(0, d * d - linear - 0.5 * quadratic)));
                }

                // Seen along a direction, the pair is also apart along it by at least the gap between their heights
                if (apart?.Invoke(ba, bb) is > 0 and var gap)
                {
                    lower = Math.Sqrt(Math.Max(0, lower) * Math.Max(0, lower) + gap * gap);
                }

                lower = Math.Max(below, lower);
                if (!double.IsFinite(lower))
                {
                    if (tightening)
                    {
                        _setAside = 0;
                    }
                    else
                    {
                        Unsettled = 0;
                    }

                    return false;
                }

                double own = _shift == 0 ? d : a.Own(ba.CU, ba.CV).DistanceTo(b.Own(bb.CU, bb.CV));
                if ((!tightening || creased) && own < Best - tolerance)
                {
                    Candidate(ba, bb, own, _shift == 0 && far < Best);
                }

                if (_shift > 0 && d < Best + _shift - Proof)
                {
                    // A pair of the searched surfaces nearer than Best + the offsets: the offsets can't be settled this way
                    Unsettled = Math.Min(Unsettled, below - _shift);
                    return false;
                }

                if (sloping)
                {
                    // The way down: g's derivatives are -2 r·A_i and 2 r·B_i
                    int Way(int i, double slope) => (slopes >> i & 1) == 0 ? 0 : slope > 0 ? 1 : -1;
                    if ((a.Creases ?? b.Creases) is not null
                        && ba.Down(a, Way(0, r.Dot(au)), Way(1, r.Dot(av))) is { } downA && bb.Down(b, Way(2, -r.Dot(bu)), Way(3, -r.Dot(bv))) is { } downB)
                    {
                        boxes.Enqueue((downA, downB), lower);
                    }

                    continue;
                }

                if (lower >= Best + _shift - Within())
                {
                    if (!tightening && _shift == 0 && lower < Best - tolerance)
                    {
                        (_parked ??= []).Add((ba, bb, lower));
                    }
                    else
                    {
                        _setAside = Math.Min(_setAside, lower - _shift);
                    }

                    continue;
                }

                // A nearest pair inside both shapes, apart, is where the line between them is normal to both: a face's
                // normal and an edge's tangent turn over a box by at most their derivatives' bounds allow, so where the
                // normals (or a tangent and a normal) can't be parallel (perpendicular) the box holds none
                // (Two faces crossing inside both are looked for after the search, decision 1926, so a face pair needn't be
                // apart for this; a curve's crossing a face isn't, so it must)
                // (On a crease a nearest pair is square to the crease only)
                if ((lower - _shift > 0 || (a.IsFace && b.IsFace)) && !sharpA && !sharpB && !ba.IsCrease && !bb.IsCrease && Apart(a, b, au, av, bu, bv, sa, sb, hau, hav, hbu, hbv, planar))
                {
                    // But one with a point on a crease at the box's side needs no such normal: the crease is kept
                    foreach (Box side in ba.CreaseSides(a))
                    {
                        boxes.Enqueue((side, bb), lower);
                    }

                    foreach (Box side in bb.CreaseSides(b))
                    {
                        boxes.Enqueue((ba, side), lower);
                    }

                    continue;
                }

                // A box wholly outside its face holds no point of it: known from the face's pcurves, not from the limit, so the
                // floor needs nothing of the limit (decision 2852, as its review amended). It was the limit's contract that
                // let any box whose pairs are all nearer than the nearest found be taken as wholly in or out
                if (_shift == 0 && far < Best
                    && (a.WhollyOut(ba.U0, ba.U1, ba.V0, ba.V1, ba.CU, ba.CV) || b.WhollyOut(bb.U0, bb.U1, bb.V0, bb.V1, bb.CU, bb.CV)))
                {
                    continue;
                }

                // Divided across the longest side of the four, as the shapes measure them
                // What each side costs the bound along the line between the centres: its first derivative along it times
                // its half-width and its bend; far from a nearest pair the first, near one the second
                if (d > 1e-300)
                {
                    Vector3D e = r / d;
                    spread[0] = Math.Abs(au.Dot(e)) * hau + 0.5 * sa.UU * hau * hau + 1e-3 * sa.U * hau;
                    spread[1] = Math.Abs(av.Dot(e)) * hav + 0.5 * sa.VV * hav * hav + 1e-3 * sa.V * hav;
                    spread[2] = Math.Abs(bu.Dot(e)) * hbu + 0.5 * sb.UU * hbu * hbu + 1e-3 * sb.U * hbu;
                    spread[3] = Math.Abs(bv.Dot(e)) * hbv + 0.5 * sb.VV * hbv * hbv + 1e-3 * sb.V * hbv;
                    // Across a crease the bound is its first derivative's
                    (spread[0], spread[1]) = (creaseAU is null ? spread[0] : sa.U * hau, creaseAV is null ? spread[1] : sa.V * hav);
                    (spread[2], spread[3]) = (creaseBU is null ? spread[2] : sb.U * hbu, creaseBV is null ? spread[3] : sb.V * hbv);
                }
                else
                {
                    (spread[0], spread[1], spread[2], spread[3]) = (sa.U * hau, sa.V * hav, sb.U * hbu, sb.V * hbv);
                }

                int at = 0;
                for (int i = 1; i < 4; i++)
                {
                    if (h[i] > 0 && (h[at] == 0 || spread[i] > spread[at]))
                    {
                        at = i;
                    }
                }

                if (h[at] <= 1e-15 * (1 + Math.Abs(at switch { 0 => ba.CU, 1 => ba.CV, 2 => bb.CU, _ => bb.CV })))
                {
                    if (tightening)
                    {
                        _setAside = Math.Min(_setAside, lower);
                    }
                    else if (h[at] > 0 || realise is not null || _shift > 0)
                    {
                        // (Two points of creases' are one pair, which Candidate has taken if it is inside both)
                        Unsettled = Math.Min(Unsettled, lower - _shift);
                    }

                    continue;
                }

                // Both halves queued in place: a list of them per cut was much of the search's allocation
                switch (at)
                {
                    case 0:
                        boxes.Enqueue((ba with { U1 = creaseAU ?? ba.CU }, bb), lower);
                        boxes.Enqueue((ba with { U0 = creaseAU ?? ba.CU }, bb), lower);
                        break;
                    case 1:
                        boxes.Enqueue((ba with { V1 = creaseAV ?? ba.CV }, bb), lower);
                        boxes.Enqueue((ba with { V0 = creaseAV ?? ba.CV }, bb), lower);
                        break;
                    case 2:
                        boxes.Enqueue((ba, bb with { U1 = creaseBU ?? bb.CU }), lower);
                        boxes.Enqueue((ba, bb with { U0 = creaseBU ?? bb.CU }), lower);
                        break;
                    default:
                        boxes.Enqueue((ba, bb with { V1 = creaseBV ?? bb.CV }), lower);
                        boxes.Enqueue((ba, bb with { V0 = creaseBV ?? bb.CV }), lower);
                        break;
                }
            }

            return true;
        }

        // Newton's method on g = |B − A|² over both shapes' parameters, damped where its Hessian isn't positive (Levenberg),
        // each step taken only if nearer and kept within the shapes' parameters
        // Joint's derivatives, kept for the search rather than made for each candidate
        private readonly Vector3D[] _da = new Vector3D[2], _db = new Vector3D[2], _dda = new Vector3D[3], _ddb = new Vector3D[3];

        private void Joint(ref double ua, ref double va, ref double ub, ref double vb, Box ba, Box bb)
        {
            int n = (a.IsFace ? 2 : 1) + (b.IsFace ? 2 : 1);
            double f = a.Own(ua, va).DistanceSquaredTo(b.Own(ub, vb));
            double damping = 0;
            Span<double> grad = stackalloc double[4], step = stackalloc double[4], hess = stackalloc double[16], work = stackalloc double[20];
            Vector3D[] da = _da, db = _db, dda = _dda, ddb = _ddb;
            var (freeA, freeB) = (ba.Free(a), bb.Free(b));
            for (int iteration = 0; iteration < 40 && f > 0; iteration++)
            {
                if (!a.D2Own(ua, va, out Point3D pa, da, dda) || !b.D2Own(ub, vb, out Point3D pb, db, ddb))
                {
                    return;
                }

                var r = new Vector3D(pa, pb);
                // The parameters in order: A's u (and v), then B's u (and v)
                int na = a.IsFace ? 2 : 1;
                Vector3D D(int i) => i < na ? -da[i] : db[i - na];
                Vector3D DD(int i, int j)
                {
                    if (i < na && j < na)
                    {
                        return -dda[i + j];
                    }

                    return i >= na && j >= na ? ddb[i - na + j - na] : default;
                }

                for (int i = 0; i < n; i++)
                {
                    grad[i] = 2 * r.Dot(D(i));
                    for (int j = 0; j < n; j++)
                    {
                        hess[i * 4 + j] = 2 * (D(i).Dot(D(j)) + r.Dot(DD(i, j)));
                    }
                }

                if (ba.IsCrease || bb.IsCrease)
                {
                    // Along a crease the parameter across it stays
                    for (int i = 0; i < n; i++)
                    {
                        if (i == 0 ? ba.Along.U : i < na ? ba.Along.V : i == na ? bb.Along.U : bb.Along.V)
                        {
                            for (int j = 0; j < n; j++)
                            {
                                hess[i * 4 + j] = hess[j * 4 + i] = 0;
                            }

                            (grad[i], hess[i * 5]) = (0, 1);
                        }
                    }
                }

                bool moved = false;
                for (int attempt = 0; attempt < 12 && !moved; attempt++)
                {
                    if (!Solve(hess, grad, damping, n, step, work))
                    {
                        damping = Math.Max(1e-12, damping * 10);
                        continue;
                    }

                    double nua = Math.Clamp(ua - step[0], freeA.U0, freeA.U1), nva = a.IsFace ? Math.Clamp(va - step[1], freeA.V0, freeA.V1) : va;
                    double nub = Math.Clamp(ub - step[na], freeB.U0, freeB.U1), nvb = b.IsFace ? Math.Clamp(vb - step[na + 1], freeB.V0, freeB.V1) : vb;
                    double nf = a.Own(nua, nva).DistanceSquaredTo(b.Own(nub, nvb));
                    if (nf < f)
                    {
                        bool settled = f - nf <= 1e-15 * (1 + f) * f;
                        (ua, va, ub, vb, f) = (nua, nva, nub, nvb, nf);
                        damping *= 0.1;
                        moved = !settled;
                        if (settled)
                        {
                            return;
                        }
                    }
                    else
                    {
                        // Damped towards a gradient step until it is nearer
                        double scale = 0;
                        for (int i = 0; i < n; i++)
                        {
                            scale = Math.Max(scale, hess[i * 5]);
                        }

                        damping = Math.Max(damping * 10, 1e-9 * (1 + scale));
                    }
                }

                if (!moved)
                {
                    return;
                }
            }
        }

        // (H + damping I) x = g by Gaussian elimination with partial pivoting; false where singular or not positive
        private static bool Solve(ReadOnlySpan<double> h, ReadOnlySpan<double> g, double damping, int n, Span<double> x, Span<double> work)
        {
            // work: n rows of n + 1
            for (int i = 0; i < n; i++)
            {
                for (int j = 0; j < n; j++)
                {
                    work[i * 5 + j] = h[i * 4 + j] + (i == j ? damping : 0);
                }

                work[i * 5 + 4] = g[i];
            }

            for (int c = 0; c < n; c++)
            {
                int pivot = c;
                for (int i = c + 1; i < n; i++)
                {
                    if (Math.Abs(work[i * 5 + c]) > Math.Abs(work[pivot * 5 + c]))
                    {
                        pivot = i;
                    }
                }

                if (!(Math.Abs(work[pivot * 5 + c]) > 1e-300))
                {
                    return false;
                }

                if (pivot != c)
                {
                    for (int j = 0; j < 5; j++)
                    {
                        (work[c * 5 + j], work[pivot * 5 + j]) = (work[pivot * 5 + j], work[c * 5 + j]);
                    }
                }

                for (int i = c + 1; i < n; i++)
                {
                    double k = work[i * 5 + c] / work[c * 5 + c];
                    for (int j = c; j < 5; j++)
                    {
                        work[i * 5 + j] -= k * work[c * 5 + j];
                    }
                }
            }

            for (int i = n - 1; i >= 0; i--)
            {
                double sum = work[i * 5 + 4];
                for (int j = i + 1; j < n; j++)
                {
                    sum -= work[i * 5 + j] * x[j];
                }

                x[i] = sum / work[i * 5 + i];
            }

            // A step down g: its dot with the gradient must be positive
            double along = 0;
            for (int i = 0; i < n; i++)
            {
                along += x[i] * g[i];
            }

            return along > 0 && double.IsFinite(along);
        }

        // How far the poles reach from a point along a direction
        private static double Furthest(Point3D[] poles, in Point3D from, in Vector3D e)
        {
            double most = double.NegativeInfinity;
            foreach (Point3D q in poles)
            {
                most = Math.Max(most, new Vector3D(from, q).Dot(e));
            }

            return most;
        }

        private static bool Apart(Element a, Element b, in Vector3D au, in Vector3D av, in Vector3D bu, in Vector3D bv,
                                  PoleBounds.Sizes sa, PoleBounds.Sizes sb, double hau, double hav, double hbu, double hbv, bool planar)
        {
            if (!a.IsFace && !b.IsFace && !planar)
            {
                // Two curves in space always have a common perpendicular
                return false;
            }

            var (da, ta) = Turn(a.IsFace, au, av, sa, hau, hav);
            var (db, tb) = Turn(b.IsFace, bu, bv, sb, hbu, hbv);
            if (!(ta + tb < Math.PI / 2))
            {
                return false;
            }

            // Faces: the normals' lines must meet; a curve and a face: the tangent must lie in the tangent plane; two curves
            // in one plane: the tangents' lines must meet
            double angle = a.IsFace == b.IsFace ? Math.Asin(Math.Min(1, da.Cross(db).Magnitude)) : Math.Asin(Math.Min(1, Math.Abs(da.Dot(db))));
            return angle > ta + tb;
        }

        // A face's unit normal at the centre and how far it can turn over the box (n = S_u × S_v moves by at most
        // (|S_uu| |S_v| + |S_u| |S_uv|) h_u + … and is at least its centre's less that); a curve's unit tangent likewise
        private static (Vector3D Direction, double Angle) Turn(bool face, in Vector3D du, in Vector3D dv, PoleBounds.Sizes s, double hu, double hv)
        {
            if (face)
            {
                Vector3D n = du.Cross(dv);
                double length = n.Magnitude;
                double moves = (s.UU * s.V + s.U * s.UV) * hu + (s.UV * s.V + s.U * s.VV) * hv;
                double least = length - moves;
                return least > 0 ? (n / length, Math.Asin(Math.Min(1, moves / least))) : (default, Math.PI);
            }

            double speed = du.Magnitude, turns = s.UU * hu, slowest = speed - turns;
            return slowest > 0 ? (du / speed, Math.Asin(Math.Min(1, turns / slowest))) : (default, Math.PI);
        }

        // A box's bounds, worked out again only once it is a sixteenth of the box they were worked out over (they hold
        // over it too), as cutting the poles down is most of a box's cost
        private static Box Bounded(Element e, Box box)
        {
            if (box.Measure > box.Area / 16)
            {
                return box;
            }

            PoleBounds.Sizes sizes = e.Over(box.U0, box.U1, box.V0, box.V1, out Point3D[]? poles);
            return box with { Sizes = sizes, Area = box.Measure, Poles = poles };
        }

        // A pair nearer than the nearest found: refined by turns, each shape's point the nearest to the other's, and kept if
        // inside both
        private void Candidate(Box ba, Box bb, double distance, bool wholly)
        {
            if (a.KnownOut(ba.U0, ba.U1, ba.V0, ba.V1) || b.KnownOut(bb.U0, bb.U1, bb.V0, bb.V1))
            {
                return;
            }

            double ua = ba.CU, va = ba.CV, ub = bb.CU, vb = bb.CV;
            double d = distance;
            for (int turn = 0; turn < 8; turn++)
            {
                (ub, vb) = b.Project(a.Own(ua, va), ub, vb, bb.Free(b));
                (ua, va) = a.Project(b.Own(ub, vb), ua, va, ba.Free(a));
                double next = a.Own(ua, va).DistanceTo(b.Own(ub, vb));
                bool settled = next >= d - 1e-15 * (1 + d);
                d = Math.Min(d, next);
                if (settled)
                {
                    break;
                }
            }

            // Then Newton's method on both at once, as turns close on a nearest pair only slowly where the shapes bend alike
            Joint(ref ua, ref va, ref ub, ref vb, ba, bb);

            Point3D onA = a.Own(ua, va), onB = b.Own(ub, vb);
            double refined = onA.DistanceTo(onB);
            if (refined < Best - tolerance && refined <= distance)
            {
                Containment sideA = a.Classify(ua, va), sideB = b.Classify(ub, vb);
                NoteBoundary(sideA, sideB, refined);
                if (sideA == Containment.In && sideB == Containment.In)
                {
                    if (Keep(refined, new Foot(ua, va, onA), new Foot(ub, vb, onB)))
                    {
                        return;
                    }
                }

                if (sideA == Containment.Out || sideB == Containment.Out)
                {
                    // Taken to be outside at the centres too: only what is found depends on it, not what is proved
                    return;
                }
            }

            Containment centreA = wholly ? a.Side(ba.U0, ba.U1, ba.V0, ba.V1, ba.CU, ba.CV) : a.Classify(ba.CU, ba.CV);
            Containment centreB = centreA == Containment.Out ? Containment.Unknown
                : wholly ? b.Side(bb.U0, bb.U1, bb.V0, bb.V1, bb.CU, bb.CV) : b.Classify(bb.CU, bb.CV);
            NoteBoundary(centreA, centreB, distance);
            if (centreA == Containment.In && centreB == Containment.In)
            {
                Keep(distance, new Foot(ba.CU, ba.CV, a.Own(ba.CU, ba.CV)), new Foot(bb.CU, bb.CV, b.Own(bb.CU, bb.CV)));
            }
        }
    }

    // Faces swept along one direction: an extrusion of a curve, or a cylinder, seen along it as its curve
    private static class Sweeps
    {
        public static (Element A, Element B, Func<Foot, Foot, (Foot A, Foot B)?> Realise, Func<Box, Box, double> Apart)? Along(Element a, Element b)
        {
            // An edge against a sweep: the edge seen along the sweep's direction too, its point's height the face's there
            if (!a.IsFace && b.OwnSurface is { } sweep && b.Shift == 0 && Direction(sweep) is { } along
                && a.OwnCurve is { } ca && Projected(b, sweep, along) is { } pf)
            {
                var d1 = new Vector3D(along);
                var pe = Element.OfProjected(new ProjectedEdge(ca, d1), (u0, u1, v0, v1) => a.Over(u0, u1, v0, v1), a.Creases);
                return (pe, pf, (fe, ff) => RealiseEdge(ca, b, sweep, d1, fe.U, ff.U) is var (re, rf) ? (re, rf) : null,
                        (x, y) => Gap(EdgeHeights(a, ca, d1, x), FaceHeights(b, sweep, d1, y)));
            }

            if (!b.IsFace && a.OwnSurface is { } sweepA && a.Shift == 0 && Direction(sweepA) is { } alongA
                && b.OwnCurve is { } cb && Projected(a, sweepA, alongA) is { } pfa)
            {
                var d2 = new Vector3D(alongA);
                var pe = Element.OfProjected(new ProjectedEdge(cb, d2), (u0, u1, v0, v1) => b.Over(u0, u1, v0, v1), b.Creases);
                return (pfa, pe, (ff, fe) => RealiseEdge(cb, a, sweepA, d2, fe.U, ff.U) is var (re, rf) ? (rf, re) : null,
                        (x, y) => Gap(FaceHeights(a, sweepA, d2, x), EdgeHeights(b, cb, d2, y)));
            }

            if (a.OwnSurface is not { } sa || b.OwnSurface is not { } sb || a.Shift != 0 || b.Shift != 0
                || Direction(sa) is not { } da || Direction(sb) is not { } db
                || Math.Abs(Math.Abs(new Vector3D(da).Dot(new Vector3D(db))) - 1) > 1e-12)
            {
                return null;
            }

            if (Projected(a, sa, da) is not { } pa || Projected(b, sb, da) is not { } pb)
            {
                return null;
            }

            var d = new Vector3D(da);
            return (pa, pb, (fa, fb) => Realise(a, sa, b, sb, d, fa.U, fb.U), (x, y) => Gap(FaceHeights(a, sa, d, x), FaceHeights(b, sb, d, y)));
        }

        private static double Gap((double Low, double High) x, (double Low, double High) y) => Math.Max(0, Math.Max(x.Low - y.High, y.Low - x.High));

        // The heights along d an edge's box reaches: its centre's less its first derivative along d times the half-width
        // and its bend (the box's bounds are the edge's own, its sizes carried by the projected box)
        private static (double Low, double High) EdgeHeights(Element e, CurveAdaptorBase curve, Vector3D d, Box box)
        {
            curve.D1(box.CU, out Point3D p, out Vector3D d1);
            double h = new Vector3D(p.XYZ()).Dot(d), spread = Spread(e, d1.Dot(d), box);
            return (h - spread, h + spread);
        }

        // Across a crease (decision 3454), no more than its speed allows
        private static double Spread(Element e, double along, Box box) => e.Creases?.InsideU(box.U0, box.U1) is not null
            ? box.Sizes.U * box.HU : Math.Abs(along) * box.HU + 0.5 * box.Sizes.UU * box.HU * box.HU;

        // The heights a sweep's face reaches over a box of its u, all of its v: at each end of v, as an edge's
        private static (double Low, double High) FaceHeights(Element e, SurfaceAdaptorBase s, Vector3D d, Box box)
        {
            double low = double.PositiveInfinity, high = double.NegativeInfinity;
            for (int end = 0; end < 2; end++)
            {
                s.D1(box.CU, end == 0 ? e.V0 : e.V1, out Point3D p, out Vector3D du, out _);
                double h = new Vector3D(p.XYZ()).Dot(d), spread = Spread(e, du.Dot(d), box);
                (low, high) = (Math.Min(low, h - spread), Math.Max(high, h + spread));
            }

            return (low, high);
        }

        private static Direction3D? Direction(SurfaceAdaptorBase s) => s.GetType() switch
        {
            SurfaceKind.SurfaceOfExtrusion => s.Direction(),
            SurfaceKind.Cylinder => s.Cylinder().Axis.Direction,
            _ => null,
        };

        private static Element? Projected(Element e, SurfaceAdaptorBase s, Direction3D along)
        {
            var curve = new ProjectedCurve(s, e.U0, e.U1, e.V0, new Vector3D(along));
            if (s.GetType() == SurfaceKind.Cylinder)
            {
                double r = s.Cylinder().Radius;
                return Element.OfProjected(curve, new PoleBounds.Sizes(r, 0, r, 0, 0));
            }

            // An extrusion's u is its curve's: the bounds of its poles, which a projection doesn't enlarge
            return e.Poles is { } poles ? Element.OfProjected(curve, poles) : null;
        }

        // The edge's point and the face's at its height, where the face reaches it there and the point is inside it
        private static (Foot Edge, Foot Face)? RealiseEdge(CurveAdaptorBase curve, Element face, SurfaceAdaptorBase s, Vector3D d, double t, double u)
        {
            Point3D pe = curve.Value(t);
            double h = new Vector3D(pe.XYZ()).Dot(d);
            double h0 = new Vector3D(s.Value(u, face.V0).XYZ()).Dot(d), h1 = new Vector3D(s.Value(u, face.V1).XYZ()).Dot(d);
            if (h < Math.Min(h0, h1) || h > Math.Max(h0, h1) || h1 == h0)
            {
                return null;
            }

            double v = face.V0 + (h - h0) / (h1 - h0) * (face.V1 - face.V0);
            return face.Classify(u, v) == Containment.In ? (new Foot(t, 0, pe), new Foot(u, v, s.Value(u, v))) : null;
        }

        // The faces' points at the curves' parameters and one height both reach, inside both faces; null where their
        // heights don't meet there
        private static (Foot A, Foot B)? Realise(Element a, SurfaceAdaptorBase sa, Element b, SurfaceAdaptorBase sb, Vector3D d, double ua, double ub)
        {
            static (double Low, double High, double At0, double Per) Heights(SurfaceAdaptorBase s, Element e, double u, Vector3D d)
            {
                double h0 = new Vector3D(s.Value(u, e.V0).XYZ()).Dot(d), h1 = new Vector3D(s.Value(u, e.V1).XYZ()).Dot(d);
                return (Math.Min(h0, h1), Math.Max(h0, h1), h0, (h1 - h0) / (e.V1 - e.V0));
            }

            var (la, ha, a0, pa) = Heights(sa, a, ua, d);
            var (lb, hb, b0, pb) = Heights(sb, b, ub, d);
            double low = Math.Max(la, lb), high = Math.Min(ha, hb);
            if (!(high >= low) || pa == 0 || pb == 0)
            {
                return null;
            }

            double h = 0.5 * (low + high);
            double va = Math.Clamp(a.V0 + (h - a0) / pa, a.V0, a.V1), vb = Math.Clamp(b.V0 + (h - b0) / pb, b.V0, b.V1);
            if (a.Classify(ua, va) != Containment.In || b.Classify(ub, vb) != Containment.In)
            {
                return null;
            }

            return (new Foot(ua, va, sa.Value(ua, va)), new Foot(ub, vb, sb.Value(ub, vb)));
        }
    }

    // An edge's curve seen along a direction: each point less its part along it
    private sealed class ProjectedEdge(CurveAdaptorBase curve, Vector3D along) : CurveAdaptorBase
    {
        public override double FirstParameter() => curve.FirstParameter();

        public override double LastParameter() => curve.LastParameter();

        public override CurveKind GetType() => CurveKind.OtherCurve;

        private Point3D Flat(in Point3D p) => p.Translated(along * -new Vector3D(p.XYZ()).Dot(along));

        private Vector3D Flat(in Vector3D x) => x - along * x.Dot(along);

        public override Point3D EvalD0(double u) => Flat(curve.Value(u));

        internal override Curve3D.ResD1 EvalD1(double u)
        {
            curve.D1(u, out Point3D p, out Vector3D d1);
            return new Curve3D.ResD1 { Point = Flat(p), D1 = Flat(d1) };
        }

        internal override Curve3D.ResD2 EvalD2(double u)
        {
            curve.D2(u, out Point3D p, out Vector3D d1, out Vector3D d2);
            return new Curve3D.ResD2 { Point = Flat(p), D1 = Flat(d1), D2 = Flat(d2) };
        }
    }

    // A swept surface's curve at v, seen along the sweep's direction: each point less its part along the direction
    private sealed class ProjectedCurve(SurfaceAdaptorBase surface, double first, double last, double v, Vector3D along) : CurveAdaptorBase
    {
        public override double FirstParameter() => first;

        public override double LastParameter() => last;

        public override CurveKind GetType() => CurveKind.OtherCurve;

        private Point3D Flat(in Point3D p) => p.Translated(along * -new Vector3D(p.XYZ()).Dot(along));

        private Vector3D Flat(in Vector3D x) => x - along * x.Dot(along);

        public override Point3D EvalD0(double u) => Flat(surface.Value(u, v));

        internal override Curve3D.ResD1 EvalD1(double u)
        {
            surface.D1(u, v, out Point3D p, out Vector3D du, out _);
            return new Curve3D.ResD1 { Point = Flat(p), D1 = Flat(du) };
        }

        internal override Curve3D.ResD2 EvalD2(double u)
        {
            surface.D2(u, v, out Point3D p, out Vector3D du, out _, out Vector3D duu, out _, out _);
            return new Curve3D.ResD2 { Point = Flat(p), D1 = Flat(du), D2 = Flat(duu) };
        }
    }

    // A sphere's face against a face whose points the point search (FaceNearest) can bound: every point of the sphere is
    // within r of its centre c, so a pair is at least the distance from c to the other face less r, and where the nearest
    // point to c is outside the ball, the sphere's point towards it is r nearer, a real pair at that distance
    private static class Ball
    {
        public static (Element Sphere, Element Other, bool SphereFirst)? Of(Element a, Element b, in Shape sa, in Shape sb)
        {
            if (Whole(a) && b.IsFace && b.Analytic is null && b.Shift == 0)
            {
                return (a, b, true);
            }

            if (Whole(b) && a.IsFace && a.Analytic is null && a.Shift == 0)
            {
                return (b, a, false);
            }

            return null;
        }

        // A whole sphere: its face's distance from a point is the sphere's
        private static bool Whole(Element e) => e.Analytic?.GetType() == SurfaceKind.Sphere && e.IsNatural
                                               && e.U1 - e.U0 >= 2 * Math.PI - 1e-9 && e.V1 - e.V0 >= Math.PI - 1e-9;

        // Null where the centre's search can't stand for the pair (an edge of the other inside the ball: the shapes cross,
        // found apart), the pair then searched over both
        public static Outcome? Search(Element sphere, Element otherElement, bool sphereFirst, double limit, double tolerance)
        {
            Face other = otherElement.Face;
            Sphere3D ball = sphere.Analytic!.Sphere();
            Point3D c = ball.Origin;
            double r = ball.Radius;
            // The point search takes a trimmed face's boundary to be no nearer than its limit, here limit + r: true of a
            // boundary point outside the ball (its distance from the sphere, at least limit, plus r), so each edge must be
            // outside it: proved by its box, or else by the centre's distance from the edge (decision 2732); a face that is
            // its whole parameters' box isn't classified
            var box = new Kerf.Engine.Geometry.Bounds.Box();
            Bounds.Add(other, ref box, useTriangulation: false);
            if (box.IsVoid)
            {
                return new Outcome(null, null, limit, false, 0.0);
            }

            if (!otherElement.IsNatural)
            {
                foreach (Edge edge in other.SubShapes<Edge>())
                {
                    var edgeBox = new Kerf.Engine.Geometry.Bounds.Box();
                    Bounds.Add(edge, ref edgeBox, useTriangulation: false);
                    if (!edgeBox.IsVoid && Outside(edgeBox, c) < r && !Beyond(edge, c, r - tolerance))
                    {
                        return null;
                    }
                }
            }

            FaceNearest.Outcome near = FaceNearest.Search(other, c, limit + r, tolerance, Outside(box, c));
            Foot? onSphere = null, onOther = null;
            double best = limit;
            // The foot may be inside the ball by a rounding (a touch), or more (the faces cross: the crossing is looked for
            // after, decision 1926); the pair is |d − r| apart either way
            if (near.Nearest is { } foot && Math.Abs(foot.Distance - r) < limit - tolerance && foot.Distance > 1e-300)
            {
                // The sphere's point towards the foot, inside the sphere's face
                Vector3D towards = new Vector3D(c, foot.Point) / foot.Distance;
                Point3D at = c.Translated(towards * r);
                global::Kerf.Engine.Geometry.ElSLib.Parameters(ball, at, out double u, out double v);
                u = sphere.U0 + (u - sphere.U0) % (2 * Math.PI);
                u = u < sphere.U0 ? u + 2 * Math.PI : u;
                // On a whole sphere every point is the face's, its seam's and poles' too
                if (sphere.Own(u, v).DistanceTo(at) <= 1e-9 * (1 + r))
                {
                    (best, onSphere, onOther) = (Math.Abs(foot.Distance - r), new Foot(u, v, at), new Foot(foot.U, foot.V, foot.Point));
                }
            }

            // What the point search proved of the centre, less r; a foot not made a pair leaves its own distance unproved
            double lower = near.Proven ? Math.Min(best, (near.Nearest?.Distance ?? double.PositiveInfinity) - r) : Math.Max(0, near.Lower - r);
            bool proven = lower >= best - tolerance;
            lower = Math.Max(0, Math.Min(lower, best));
            // The point search proves no point inside the face nearer the centre than its nearest (or its limit) by more than
            // the tolerance, and every point of the sphere is r from the centre: the pair is proved to the tolerance, not the
            // share (decision 2853)
            double floor = near.Proven ? Math.Max(0, (near.Nearest?.Distance ?? limit + r) - tolerance - r) : lower;
            // A whole sphere's every point is r from its centre: its seam and poles are covered as its inside is
            return sphereFirst ? new Outcome(onSphere, onOther, best, proven, lower, CoversA: proven, Floor: proven ? Bound.Of(floor) : Bound.None)
                               : new Outcome(onOther, onSphere, best, proven, lower, CoversB: proven, Floor: proven ? Bound.Of(floor) : Bound.None);
        }

        // Whether every point of the edge is at least reach from p, by branch and bound along it: a box of its run is no
        // nearer than its middle's distance less its speed times its half-width, or than its cut poles' box; false where a
        // point nearer is found, or where it doesn't settle
        private static bool Beyond(in Edge edge, in Point3D p, double reach)
        {
            if (Element.Of(edge) is not { } e || e.OwnCurve is not { } curve)
            {
                return false;
            }

            var boxes = new PriorityQueue<(double T0, double T1), double>();
            boxes.Enqueue((e.U0, e.U1), 0.0);
            for (int count = 0; boxes.TryDequeue(out var box, out double below); count++)
            {
                if (below >= reach)
                {
                    return true;
                }

                if (count > 20000)
                {
                    return false;
                }

                double c = 0.5 * (box.T0 + box.T1), hw = 0.5 * (box.T1 - box.T0);
                double d = curve.Value(c).DistanceTo(p);
                if (d < reach)
                {
                    return false;
                }

                double lower = d - e.Over(box.T0, box.T1, 0, 0, out Point3D[]? poles).U * hw;
                if (poles is { Length: > 0 })
                {
                    var hull = new Kerf.Engine.Geometry.Bounds.Box();
                    foreach (Point3D q in poles)
                    {
                        hull.Add(q);
                    }

                    lower = Math.Max(lower, Outside(hull, p));
                }

                if (Math.Max(below, lower) >= reach)
                {
                    continue;
                }

                if (hw <= 1e-15 * (1 + Math.Abs(c)))
                {
                    return false;
                }

                boxes.Enqueue((box.T0, c), Math.Max(below, lower));
                boxes.Enqueue((c, box.T1), Math.Max(below, lower));
            }

            return true;
        }

        private static double Outside(in Kerf.Engine.Geometry.Bounds.Box box, in Point3D p)
        {
            box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
            double dx = Math.Max(0, Math.Max(x0 - p.X, p.X - x1)), dy = Math.Max(0, Math.Max(y0 - p.Y, p.Y - y1)), dz = Math.Max(0, Math.Max(z0 - p.Z, p.Z - z1));
            return Math.Sqrt(dx * dx + dy * dy + dz * dz);
        }
    }

    // A plane face against a face or an edge the bounds hold for
    private static class Flat
    {
        public static (Element Plane, Element Other, bool PlaneFirst)? Of(Element a, Element b)
        {
            if (a.Analytic?.GetType() == SurfaceKind.Plane && b.Analytic is null && b.Shift == 0)
            {
                return (a, b, true);
            }

            return b.Analytic?.GetType() == SurfaceKind.Plane && a.Analytic is null && a.Shift == 0 ? (b, a, false) : null;
        }

        private const int Budget = 8000;

        // Null where the search doesn't settle, for the search over both to try
        public static Outcome? Search(Element plane, Element other, bool planeFirst, double limit, double tolerance)
        {
            Plane3D p = plane.Analytic!.Plane();
            var n = new Vector3D(p.Axis.Direction);
            Point3D o = p.Axis.Origin;
            var x = new Vector3D(p.XAxis.Direction);
            var y = new Vector3D(p.YAxis.Direction);
            // The plane face's parameters are the plane's own (Plane3D: S(u, v) = O + u X + v Y)
            double pu0 = plane.U0, pu1 = plane.U1, pv0 = plane.V0, pv1 = plane.V1;
            double best = limit, unsettled = double.PositiveInfinity, setAside = double.PositiveInfinity;
            Foot? onPlane = null, onOther = null;
            var boxes = new PriorityQueue<Box, double>();
            boxes.Enqueue(new Box(other.U0, other.U1, other.V0, other.V1, default, double.NaN), 0.0);
            int count = 0;
            while (boxes.TryDequeue(out Box box, out double below))
            {
                double proof = Math.Max(tolerance, Share * best);
                if (below >= best - proof)
                {
                    setAside = Math.Min(setAside, below);
                    break;
                }

                if (++count > Budget)
                {
                    return null;
                }

                if (!(box.Measure > box.Area / 16))
                {
                    box = box with { Sizes = other.Over(box.U0, box.U1, box.V0, box.V1), Area = box.Measure };
                }

                PoleBounds.Sizes s = box.Sizes;
                double cu = box.CU, cv = box.CV, hu = box.HU, hv = box.HV;
                other.D1(cu, cv, out Point3D at, out Vector3D su, out Vector3D sv);
                var r = new Vector3D(o, at);
                double height = r.Dot(n);
                // The height moves over the box by at most its first derivatives along n times the half-widths and the bend
                double moves = Math.Abs(su.Dot(n)) * hu + Math.Abs(sv.Dot(n)) * hv + 0.5 * (s.UU * hu * hu + 2 * s.UV * hu * hv + s.VV * hv * hv);
                // In the plane, the point is at least its centre's distance from the face's box less how far it can move
                double reach = s.U * hu + s.V * hv;
                var (creaseU, creaseV) = box.Inside(other);
                bool sharp = (creaseU ?? creaseV) is not null;
                double low = Math.Max(0, Math.Abs(height) - (sharp ? reach : moves));
                double pu = r.Dot(x), pv = r.Dot(y);
                double du = Math.Max(0, Math.Max(pu0 - pu, pu - pu1)), dv = Math.Max(0, Math.Max(pv0 - pv, pv - pv1));
                double across = Math.Max(0, Math.Sqrt(du * du + dv * dv) - reach);
                double lower = Math.Max(below, Math.Sqrt(low * low + across * across));
                if (!double.IsFinite(lower))
                {
                    return null;
                }

                // A candidate: the point's foot on the plane, inside the face, the pair's distance its height
                if (Math.Abs(height) < best - tolerance && du == 0 && dv == 0)
                {
                    var (ru, rv) = Lowest(other, n, o, cu, cv, box.Free(other));
                    Point3D q = other.Own(ru, rv);
                    double h = new Vector3D(o, q).Dot(n);
                    Point3D foot = q.Translated(n * -h);
                    double fu = new Vector3D(o, foot).Dot(x), fv = new Vector3D(o, foot).Dot(y);
                    if (Math.Abs(h) < best - tolerance && other.Classify(ru, rv) == Containment.In && plane.Classify(fu, fv) == Containment.In)
                    {
                        (best, onPlane, onOther) = (Math.Abs(h), new Foot(fu, fv, foot), new Foot(ru, rv, q));
                    }
                }

                if (lower >= best - proof)
                {
                    setAside = Math.Min(setAside, lower);
                    continue;
                }

                // A nearest pair inside both, apart, has the other's normal along n (a face's) or its tangent across it (an
                // edge's): its height is then stationary. A box over which the height slopes all across holds none; where it
                // crosses the plane the faces cross, looked for after (an edge's crossing isn't, so it must be apart)
                double gu = Math.Abs(su.Dot(n)), gv = Math.Abs(sv.Dot(n));
                bool slopingU = gu > s.UU * hu + s.UV * hv, slopingV = other.IsFace && gv > s.UV * hu + s.VV * hv;
                if (other.Creases is not null)
                {
                    (slopingU, slopingV) = (slopingU && !sharp && hu > 0, slopingV && !sharp && hv > 0);
                }

                bool sloping = slopingU || slopingV;
                if (sloping && (other.IsFace || low > 0))
                {
                    // Its height is least on a crease it slopes to
                    int towards = height > 0 ? -1 : 1;
                    if (other.Creases is not null && box.Down(other, slopingU ? towards * Math.Sign(su.Dot(n)) : 0, slopingV ? towards * Math.Sign(sv.Dot(n)) : 0) is { } down)
                    {
                        boxes.Enqueue(down, lower);
                    }

                    continue;
                }

                if (hu <= 1e-15 * (1 + Math.Abs(cu)) && hv <= 1e-15 * (1 + Math.Abs(cv)))
                {
                    // (A point of creases' is no more than its candidate)
                    unsettled = hu == 0 && hv == 0 ? unsettled : Math.Min(unsettled, lower);
                    continue;
                }

                if (!other.IsFace || s.U * hu >= s.V * hv)
                {
                    cu = creaseU ?? cu;
                    boxes.Enqueue(box with { U1 = cu }, lower);
                    boxes.Enqueue(box with { U0 = cu }, lower);
                }
                else
                {
                    cv = creaseV ?? cv;
                    boxes.Enqueue(box with { V1 = cv }, lower);
                    boxes.Enqueue(box with { V0 = cv }, lower);
                }
            }

            double proved = Math.Max(tolerance, Share * best);
            if (unsettled < best - proved)
            {
                return null;
            }

            // What the boxes were proved no nearer than (decision 2852)
            double floor = Math.Max(0, Math.Min(setAside, unsettled));
            return planeFirst ? new Outcome(onPlane, onOther, best, true, best, Floor: Bound.Of(floor))
                              : new Outcome(onOther, onPlane, best, true, best, Floor: Bound.Of(floor));
        }

        // The point of the other shape where its height over the plane is least in size, by Newton's method from (u, v)
        private static (double U, double V) Lowest(Element other, Vector3D n, Point3D o, double u, double v,
            (double U0, double U1, double V0, double V1) within)
        {
            // The nearest point to the plane is the nearest to the point's own foot, taken again until it settles
            for (int turn = 0; turn < 20; turn++)
            {
                Point3D q = other.Own(u, v);
                Point3D foot = q.Translated(n * -new Vector3D(o, q).Dot(n));
                var (nu, nv) = other.Project(foot, u, v, within);
                bool settled = Math.Abs(nu - u) <= 1e-14 * (1 + Math.Abs(u)) && Math.Abs(nv - v) <= 1e-14 * (1 + Math.Abs(v));
                (u, v) = (nu, nv);
                if (settled)
                {
                    break;
                }
            }

            return (u, v);
        }
    }
}
