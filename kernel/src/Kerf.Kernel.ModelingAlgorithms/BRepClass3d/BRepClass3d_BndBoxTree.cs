// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass3d/BRepClass3d_BndBoxTree.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass3d/BRepClass3d_BndBoxTree.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Extrema;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Classification;

/// <summary>
/// Selects, in the tree of the boxes of a solid's edges and vertices, a shape whose tolerance contains a point (and
/// stops at the first one).
/// </summary>
/// <remarks>A working object (decision 21) over the explorer's map of edges and vertices.</remarks>
internal sealed class BndBoxTreeSelectorPoint : SpatialTree<int, Box>.Selector
{
    private readonly IndexedSet<Shape> _mapOfShape; // shapes (vertices + edges)
    private Point3D _p = new();

    /// <summary>Edges and vertices of no more than this tolerance are passed over (decision 78003).</summary>
    public double LooserThan { get; init; }

    /// <summary>A selector over the shapes of <paramref name="mapOfShape"/> (the tree's objects are their indices).</summary>
    public BndBoxTreeSelectorPoint(IndexedSet<Shape> mapOfShape)
    {
        _mapOfShape = mapOfShape;
    }

    /// <summary>True if the box doesn't contain the point.</summary>
    public override bool Reject(in Box box) => (box.IsOut(_p));

    /// <summary>True (and stops) if the point is within the tolerance of the edge or vertex.</summary>
    public override bool Accept(in int obj)
    {
        // Box-point collision.
        if (obj > _mapOfShape.Count)
        {
            return false;
        }

        Shape shp = _mapOfShape[obj - 1];
        ShapeKind sht = shp.Type;
        if (sht == ShapeKind.Edge)
        {
            Edge e = ShapeCasts.Edge(shp);
            double edgeTSq = Tool.Tolerance(e);
            if (edgeTSq <= LooserThan || SplineHull.KeepsAway(e, edgeTSq, _p, null))
            {
                return false;
            }
            Kerf.Cancellation.ThrowIfRequested(); // Kerf: a spline's search is global, tens of milliseconds an edge (decision 89215)
            edgeTSq *= edgeTSq;
            var c = new EdgeCurveAdaptor(e);
            Tool.Range(e, out double f, out double l);

            // Edge-Point interference.
            var extPC = new CurvePointExtrema(_p, c, f, l);
            if (extPC.IsDone && extPC.ExtCount > 0)
            {
                for (int i = 1; i <= extPC.ExtCount; i++)
                {
                    if (extPC.SquareDistance(i) < edgeTSq)
                    {
                        _stop = true; // exit from selector
                        return true;
                    }
                }
            }
        }
        else if (sht == ShapeKind.Vertex)
        {
            Vertex v = ShapeCasts.Vertex(shp);
            Point3D vPnt = Tool.Pnt(v);
            double vertTSq = Tool.Tolerance(v);
            if (vertTSq <= LooserThan)
            {
                return false;
            }

            vertTSq *= vertTSq;
            // Vertex-Point interference.
            if (vPnt.DistanceSquaredTo(_p) < vertTSq)
            {
                _stop = true;
                return true;
            }
        }

        return false;
    }

    /// <summary>Sets the point.</summary>
    public void SetCurrentPoint(in Point3D p) => _p = p;
}

/// <summary>
/// Selects, in the tree of the boxes of a solid's edges and vertices, those a segment of a line passes within the
/// tolerance of, with the parameters of the nearest points.
/// </summary>
/// <remarks>A working object (decision 21) over the explorer's map of edges and vertices.</remarks>
internal sealed class BndBoxTreeSelectorLine : SpatialTree<int, Box>.Selector
{
    /// <summary>An edge met by the line: the parameters on the edge and on the line.</summary>
    public readonly record struct EdgeParam(Edge E, double myParam, double LParam);

    /// <summary>A vertex met by the line: the parameter on the line.</summary>
    public readonly record struct VertParam(Vertex myV, double LParam);

    private readonly IndexedSet<Shape> _mapOfShape; // shapes (vertices + edges)
    private Line3D _l = new();
    private readonly NCollection_Sequence<EdgeParam> _ep = new(); // output result (edge vs line)
    private readonly NCollection_Sequence<VertParam> _vp = new(); // output result (vertex vs line)
    private readonly CurveAdaptor _lc = new();
    private bool _isValid;
    private (Point3D Middle, double Reach)? _only;
    private (double From, double To)? _stretch;

    /// <summary>A selector over the shapes of <paramref name="mapOfShape"/> (the tree's objects are their indices).</summary>
    public BndBoxTreeSelectorLine(IndexedSet<Shape> mapOfShape)
    {
        _mapOfShape = mapOfShape;
        _isValid = true;
    }

    /// <summary>True if the box doesn't meet the line.</summary>
    public override bool Reject(in Box box) => (box.IsOut(_l));

    /// <summary>True if the segment passes within the tolerance of the edge or vertex (recording the parameters).</summary>
    public override bool Accept(in int obj)
    {
        // box-line collision
        if (obj > _mapOfShape.Count)
        {
            return false;
        }

        Shape shp = _mapOfShape[obj - 1];
        ShapeKind sht = shp.Type;
        if (sht == ShapeKind.Edge)
        {
            Edge e = ShapeCasts.Edge(shp);
            double edgeTSq = Tool.Tolerance(e);
            if (SplineHull.KeepsAway(e, edgeTSq, _l.Origin, _l.Direction, _stretch)
                || (_only is { } only && SplineHull.KeepsAway(e, edgeTSq + only.Reach, only.Middle, null)))
            {
                return false;
            }
            Kerf.Cancellation.ThrowIfRequested(); // Kerf: a spline's search is global, tens of milliseconds an edge (decision 89215)
            edgeTSq *= edgeTSq;
            var c = new EdgeCurveAdaptor(e);
            Tool.Range(e, out double f, out double l);

            // Edge-Line interference.
            var extCC = new ExtCC(c, _lc, f, l, _lc.FirstParameter(), _lc.LastParameter());
            if (extCC.IsDone)
            {
                if (extCC.IsParallel)
                {
                    // Tangent case is invalid for classification
                    _isValid = false;
                }
                else if (extCC.ExtCount > 0)
                {
                    bool isInside = false;
                    for (int i = 1; i <= extCC.ExtCount; i++)
                    {
                        if (extCC.SquareDistance(i) < edgeTSq)
                        {
                            extCC.Points(i, out POnCurv p1, out POnCurv p2);

                            // Original curve is the first parameter, the line the second.
                            var ep = new EdgeParam(e, p1.Parameter(), p2.Parameter());
                            _ep.Append(ep);

                            isInside = true;
                        }
                    }

                    if (isInside)
                    {
                        return true;
                    }
                }
            }
        }
        else if (sht == ShapeKind.Vertex)
        {
            Vertex v = ShapeCasts.Vertex(shp);
            double vertTSq = Tool.Tolerance(v);
            vertTSq *= vertTSq;
            // Vertex-Line interference.
            var extPL = new ExtPElC(Tool.Pnt(v),
                                            _l,
                                            global::Kerf.Engine.Foundation.Precision.Confusion(),
                                            -global::Kerf.Engine.Foundation.Precision.Infinite(),
                                            global::Kerf.Engine.Foundation.Precision.Infinite());
            if (extPL.IsDone && extPL.ExtCount > 0)
            {
                if (extPL.SquareDistance(1) < vertTSq)
                {
                    POnCurv pp;
                    double paramL;
                    pp = extPL.Point(1);
                    paramL = pp.Parameter();
                    var vp = new VertParam(v, paramL);
                    _vp.Append(vp);
                    return true;
                }
            }
        }

        return false;
    }

    /// <summary>Sets the line, and the segment of it from -PConfusion to <paramref name="maxParam"/> tested against the edges.</summary>
    public void SetCurrentLine(in Line3D l, double maxParam) =>
        SetCurrentLine(l, -global::Kerf.Engine.Foundation.Precision.PConfusion(), maxParam);

    /// <summary>Sets the line, and the segment of it from <paramref name="minParam"/> to <paramref name="maxParam"/> tested against the edges.</summary>
    public void SetCurrentLine(in Line3D l, double minParam, double maxParam)
    {
        _l = l;
        _lc.Load(new LineCurve3D(l), minParam, maxParam);
        _only = null;
        _stretch = null;
    }

    /// <summary>
    /// Kerf (decision 89212): passes over, by their poles alone, the edges further than their tolerance from the segment of
    /// the line the extrema are asked of, not only those further from the whole line: a point of an edge beside the line past
    /// either end of the segment is no nearer the segment than that end, so the extrema find none there that counts. For the
    /// line set last, by a caller that doesn't ask <see cref="IsCorrect"/>: an edge passed over isn't found parallel.
    /// </summary>
    public void OnlyBesideTheSegment() => _stretch = (_lc.FirstParameter(), _lc.LastParameter());

    /// <summary>
    /// Kerf (decision 78004): passes over, by their poles alone, the edges further than their tolerance from all of the line
    /// between <paramref name="from"/> and <paramref name="to"/>: the extrema search on a spline costs far more. For the
    /// line set last.
    /// </summary>
    public void OnlyBetween(double from, double to) =>
        _only = (global::Kerf.Engine.Geometry.ElCLib.Value(0.5 * (from + to), _l), 0.5 * Math.Abs(to - from));

    /// <summary>The <paramref name="i"/>-th edge met, with the parameters on it and on the line.</summary>
    public void GetEdgeParam(int i, out Edge outE, out double outParam, out double outLParam)
    {
        EdgeParam ep = _ep.Value(i);
        outE = ep.E;
        outParam = ep.myParam;
        outLParam = ep.LParam;
    }

    /// <summary>The <paramref name="i"/>-th vertex met, with the parameter on the line.</summary>
    public void GetVertParam(int i, out Vertex outV, out double outLParam)
    {
        VertParam vp = _vp.Value(i);
        outV = vp.myV;
        outLParam = vp.LParam;
    }

    /// <summary>The number of edges met.</summary>
    public int GetNbEdgeParam() => _ep.Length();

    /// <summary>The number of vertices met.</summary>
    public int GetNbVertParam() => _vp.Length();

    /// <summary>Forgets the edges and vertices met.</summary>
    public void ClearResults()
    {
        _ep.Clear();
        _vp.Clear();
        _isValid = true;
    }

    /// <summary>True if a correct classification is possible (no edge was parallel to the line).</summary>
    public bool IsCorrect => _isValid;
}

/// <summary>
/// Kerf (unit 13K): whether an edge's spline keeps further than a distance from a point, or from a line, by its poles alone.
/// </summary>
/// <remarks>
/// A spline lies in the hull of its poles, as its weights are positive, and each span in the hull of the Degree + 1 poles that
/// make it; a hull is inside the box of its poles, and seen along a line, inside the box of the poles seen so. If the point
/// or line is outside every span's box by more than the distance, no point of the edge is within it, and the extrema the
/// selectors would ask, a global search on a spline, find none that counts: they're asked otherwise, as before, so what a
/// selector keeps is the same. Those extrema were nearly all of a classifier's time on a result whose section curves are
/// splines with a loose tolerance, as a Boolean of cylinders nearly crossing gives (decision 1924's points).
/// </remarks>
internal static class SplineHull
{
    // The spline edges this thread's selectors kept away by their poles, and those whose extrema they still asked: for the tests
    // that hold a classifier's cost down
    [ThreadStatic]
    internal static int s_keptAway;

    [ThreadStatic]
    internal static int s_extremaAsked;

    // The spans whose poles came within the distance and whose piece of the edge, halved, kept away (unit 15AH3), for the tests
    [ThreadStatic]
    internal static int s_halvedAway;

    /// <summary>True if every point of <paramref name="e"/>'s spline is further than <paramref name="distance"/> from
    /// <paramref name="origin"/>, or from the line through it along <paramref name="along"/> (only the stretch of that line
    /// between two parameters, for a spline, where <paramref name="stretch"/> is given: decision 89212); false if that isn't
    /// shown, or the edge's curve isn't a spline.</summary>
    public static bool KeepsAway(in Edge e, double distance, in Point3D origin, Direction3D? along, (double From, double To)? stretch = null)
    {
        Curve3D? curve = Tool.Curve(e, out Placement placement, out double from, out double to);
        if (curve is TrimmedCurve3D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        NCollection_Array1<Point3D> poles;
        int span;
        Spans? spans = null;
        switch (curve)
        {
            case BSplineCurve3D spline:
                poles = spline.InternalPoles();
                span = spline.IsPeriodic ? poles.Length() : spline.Degree + 1;
                if (!spline.IsPeriodic)
                {
                    spans = new Spans(spline.InternalKnotSequence(), spline.IsRational ? spline.InternalWeightsArray() : null, spline.Degree, from, to);
                }
                break;
            case BezierCurve3D bezier:
                poles = bezier.InternalPoles();
                span = poles.Length();
                spans = new Spans(bezier.InternalKnotSequence(), bezier.IsRational ? bezier.InternalWeightsArray() : null, bezier.Degree, from, to);
                break;
            case LineCurve3D line:
                return Counted(LineKeepsAway(line.Axis, from, to, placement, distance + global::Kerf.Engine.Foundation.Precision.Confusion(), origin, along));
            case CircleCurve3D circle:
                return Counted(CircleKeepsAway(circle.Circle, placement, distance + global::Kerf.Engine.Foundation.Precision.Confusion(), origin, along));
            default:
                return false;
        }

        // Axes to measure along: across the line, or the three of space
        Vector3D first, second, third;
        // Measured from the stretch's middle, where there is one, and along it as far again as half of it
        Point3D from0 = origin;
        double halfStretch = 0;
        if (along is { } direction)
        {
            var d = new Vector3D(direction);
            first = d.Cross(Math.Abs(direction.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Normalized();
            second = d.Cross(first);
            third = Vector3D.Zero;
            if (stretch is { } between && double.IsFinite(between.From) && double.IsFinite(between.To))
            {
                third = d;
                from0 = origin.Translated(d * (0.5 * (between.From + between.To)));
                halfStretch = 0.5 * Math.Abs(between.To - between.From);
            }
        }
        else
        {
            (first, second, third) = (new Vector3D(1, 0, 0), new Vector3D(0, 1, 0), new Vector3D(0, 0, 1));
        }
        bool moved = !placement.IsIdentity;
        Transform3D move = placement.Transform;
        double reach = distance + global::Kerf.Engine.Foundation.Precision.Confusion(), reachAlong = reach + halfStretch;
        int lower = poles.Lower(), count = poles.Length();
        if (count == 0 || span > count)
        {
            return false;
        }
        for (int start = 0; start + span <= count; start++)
        {
            double minX = double.MaxValue, maxX = double.MinValue, minY = double.MaxValue, maxY = double.MinValue;
            double minZ = double.MaxValue, maxZ = double.MinValue;
            for (int i = start; i < start + span; i++)
            {
                Point3D pole = poles[lower + i];
                if (moved)
                {
                    pole = pole.Transformed(move);
                }
                var offset = new Vector3D(pole.X - from0.X, pole.Y - from0.Y, pole.Z - from0.Z);
                double x = offset.Dot(first), y = offset.Dot(second), z = offset.Dot(third);
                minX = Math.Min(minX, x);
                maxX = Math.Max(maxX, x);
                minY = Math.Min(minY, y);
                maxY = Math.Max(maxY, y);
                minZ = Math.Min(minZ, z);
                maxZ = Math.Max(maxZ, z);
            }
            if (minX <= reach && maxX >= -reach && minY <= reach && maxY >= -reach && minZ <= reachAlong && maxZ >= -reachAlong)
            {
                // The span's own poles don't show it, so its piece of the edge, halved, is asked (unit 15AH3)
                if (spans is null || !spans.KeepsAway(poles, start, placement, from0, first, second, third, reach, halfStretch))
                {
                    s_extremaAsked++;
                    return false;
                }
                s_halvedAway++;
            }
        }
        s_keptAway++;
        return true;
    }

    // Kerf (unit 15AH3): a span of a spline that isn't periodic, between two of its knots, is a Bezier piece, and so is any part of
    // it: the poles of its part from a to b are the blossoms f(a, ..., a, b, ..., b) of the span's Degree + 1 poles, each a
    // weighted mean of them (de Boor's steps with a or b in each), so with positive weights, and the part lies in their hull.
    // Halving the part shrinks the hulls towards the curve, so a span whose poles' box reaches the line or point though the curve
    // doesn't is shown clear in a few halvings; only the part of the span on the edge's range is asked, as only that is the
    // edge's, and the extrema search no further. The box is widened by the rounding of the means
    private sealed class Spans(NCollection_Array1<double> knots, NCollection_Array1<double>? weights, int degree, double from, double to)
    {
        // Halvings of a span's part before the extrema are asked after all: 2^6 pieces at most
        private const int Halvings = 6;

        public bool KeepsAway(NCollection_Array1<Point3D> poles, int start, in Placement placement, in Point3D origin, Vector3D first, Vector3D second, Vector3D third, double reach, double halfStretch)
        {
            int lowKnot = knots.Lower(), lowPole = poles.Lower();
            // The edge's range must lie on the spline, which the spans then cover, but for a rounding past an end where it is
            // polynomial (decision 78004): a file's edge may end a few units in the last place past its last knot
            if (!(from < to) || degree < 1 || start + degree >= poles.Length() || lowKnot + start + degree + 1 > knots.Upper())
            {
                return false;
            }
            int firstKnot = lowKnot + degree, lastKnot = knots.Upper() - degree;
            double past = Math.Max(Past(knots[firstKnot] - from, knots[firstKnot + 1] - knots[firstKnot]), Past(to - knots[lastKnot], knots[lastKnot] - knots[lastKnot - 1]));
            if (past > (weights is null ? 1e-12 : 0))
            {
                return false;
            }
            double a = Math.Max(knots[lowKnot + start + degree], from), b = Math.Min(knots[lowKnot + start + degree + 1], to);
            if (!(a < b))
            {
                // No part of the edge in this span but its ends, which the spans either side of them hold
                return a >= b;
            }

            // The span's poles in homogeneous form, placed, and the rounding allowed for, from their size
            int n = degree + 1;
            Span<double> local = stackalloc double[4 * n];
            bool moved = !placement.IsIdentity;
            Transform3D move = placement.Transform;
            double size = Math.Max(Math.Abs(origin.X), Math.Max(Math.Abs(origin.Y), Math.Abs(origin.Z)));
            for (int j = 0; j < n; j++)
            {
                Point3D pole = poles[lowPole + start + j];
                if (moved)
                {
                    pole = pole.Transformed(move);
                }
                double w = weights is null ? 1 : weights[weights.Lower() + start + j];
                if (!(w > 0) || !double.IsFinite(pole.X + pole.Y + pole.Z))
                {
                    return false;
                }
                size = Math.Max(size, Math.Max(Math.Abs(pole.X), Math.Max(Math.Abs(pole.Y), Math.Abs(pole.Z))));
                local[4 * j] = pole.X * w;
                local[(4 * j) + 1] = pole.Y * w;
                local[(4 * j) + 2] = pole.Z * w;
                local[(4 * j) + 3] = w;
            }
            // A rounding past an end, as a part `past` of the end's span, moves a polynomial's point no further than this
            double widened = reach + (1e-13 * (size + reach + halfStretch)) + (4 * degree * past * size);
            return PieceKeepsAway(local, start, a, b, 0, origin, first, second, third, widened, widened + halfStretch);
        }

        // How far past an end of the spline, as a part of the span there
        private static double Past(double by, double span) => by > 0 ? by / span : 0;

        private bool PieceKeepsAway(ReadOnlySpan<double> local, int start, double a, double b, int halvings, in Point3D origin, Vector3D first, Vector3D second, Vector3D third, double reach, double reachAlong)
        {
            int n = degree + 1;
            Span<double> work = stackalloc double[4 * n];
            double minX = double.MaxValue, maxX = double.MinValue, minY = double.MaxValue, maxY = double.MinValue;
            double minZ = double.MaxValue, maxZ = double.MinValue;
            for (int m = 0; m <= degree; m++)
            {
                // The blossom with m arguments b and the rest a: de Boor's steps, the r-th with its own argument
                local.CopyTo(work);
                for (int r = 1; r <= degree; r++)
                {
                    double x = r <= m ? b : a;
                    for (int j = degree; j >= r; j--)
                    {
                        double low = knots[knots.Lower() + start + j], high = knots[knots.Lower() + start + j + degree + 1 - r];
                        double alpha = (x - low) / (high - low);
                        for (int c = 0; c < 4; c++)
                        {
                            work[(4 * j) + c] = ((1 - alpha) * work[(4 * (j - 1)) + c]) + (alpha * work[(4 * j) + c]);
                        }
                    }
                }
                double w = work[(4 * degree) + 3];
                if (!(w > 0))
                {
                    return false;
                }
                var offset = new Vector3D((work[4 * degree] / w) - origin.X, (work[(4 * degree) + 1] / w) - origin.Y, (work[(4 * degree) + 2] / w) - origin.Z);
                double px = offset.Dot(first), py = offset.Dot(second), pz = offset.Dot(third);
                minX = Math.Min(minX, px);
                maxX = Math.Max(maxX, px);
                minY = Math.Min(minY, py);
                maxY = Math.Max(maxY, py);
                minZ = Math.Min(minZ, pz);
                maxZ = Math.Max(maxZ, pz);
            }
            if (!(minX <= reach && maxX >= -reach && minY <= reach && maxY >= -reach && minZ <= reachAlong && maxZ >= -reachAlong))
            {
                return double.IsFinite(minX + maxX + minY + maxY + minZ + maxZ);
            }
            if (halvings == Halvings)
            {
                return false;
            }
            double middle = (a + b) / 2;
            return PieceKeepsAway(local, start, a, middle, halvings + 1, origin, first, second, third, reach, reachAlong)
                && PieceKeepsAway(local, start, middle, b, halvings + 1, origin, first, second, third, reach, reachAlong);
        }
    }

    // The line and circle edges this thread's selectors kept away by their geometry (unit 15C), for the tests
    [ThreadStatic]
    internal static int s_analyticKeptAway;

    private static bool Counted(bool keptAway)
    {
        if (keptAway)
        {
            s_analyticKeptAway++;
        }
        return keptAway;
    }

    // Kerf (unit 15C): a line edge is the segment between its ends, so its nearest point to a point is on that segment, and its
    // nearest to a line too, which is the segment's nearest to the line's point seen along the line: both measured exactly
    private static bool LineKeepsAway(in Axis3D axis, double from, double to, in Placement placement, double reach, in Point3D origin, Direction3D? along)
    {
        if (!double.IsFinite(from) || !double.IsFinite(to))
        {
            return false;
        }
        Point3D start = axis.Origin.Translated(new Vector3D(axis.Direction) * from);
        Point3D end = axis.Origin.Translated(new Vector3D(axis.Direction) * to);
        if (!placement.IsIdentity)
        {
            Transform3D move = placement.Transform;
            start = start.Transformed(move);
            end = end.Transformed(move);
        }
        Vector3D a = new(origin, start), b = new(origin, end);
        if (along is { } direction)
        {
            // Seen along the line, which is then the origin
            var d = new Vector3D(direction);
            a -= d * a.Dot(d);
            b -= d * b.Dot(d);
        }
        Vector3D ab = b - a;
        double length = ab.MagnitudeSquared;
        double t = length > 0 ? Math.Clamp(-a.Dot(ab) / length, 0, 1) : 0;
        Vector3D nearest = a + (ab * t);
        return nearest.Magnitude > reach;
    }

    // Kerf (unit 15C): an arc lies on its circle. From a point, the circle's nearest is at the height over its plane and the
    // difference of the radius and the distance from its axis. Seen along a line, the circle is inside its centre's box of
    // half-widths r √(1 - (n · a)²) on each axis a across the line, and the line is nowhere nearer than its distance to the centre
    // less the radius
    private static bool CircleKeepsAway(in Circle3D circle, in Placement placement, double reach, in Point3D origin, Direction3D? along)
    {
        Circle3D placed = placement.IsIdentity ? circle : circle.Transformed(placement.Transform);
        double radius = placed.Radius;
        Vector3D normal = new(placed.Axis.Direction);
        Vector3D toCentre = new(origin, placed.Origin);
        if (!double.IsFinite(radius) || !double.IsFinite(toCentre.X + toCentre.Y + toCentre.Z))
        {
            return false;
        }
        if (along is not { } direction)
        {
            double height = toCentre.Dot(normal);
            double fromAxis = (toCentre - (normal * height)).Magnitude;
            return Math.Sqrt((height * height) + ((fromAxis - radius) * (fromAxis - radius))) > reach;
        }

        var d = new Vector3D(direction);
        Vector3D across = toCentre - (d * toCentre.Dot(d));
        if (across.Magnitude - radius > reach)
        {
            return true;
        }
        Vector3D first = d.Cross(Math.Abs(direction.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Normalized();
        Vector3D second = d.Cross(first);
        foreach (Vector3D axis in (ReadOnlySpan<Vector3D>)[first, second])
        {
            double tilt = normal.Dot(axis);
            if (Math.Abs(toCentre.Dot(axis)) > (radius * Math.Sqrt(Math.Max(0, 1 - (tilt * tilt)))) + reach)
            {
                return true;
            }
        }
        return false;
    }
}
