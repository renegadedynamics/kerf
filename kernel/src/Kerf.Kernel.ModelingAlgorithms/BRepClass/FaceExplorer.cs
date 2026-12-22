// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass/BRepClass_FaceExplorer.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass/BRepClass_FaceExplorer.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1992-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification.Topological;
using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Classification;

/// <summary>
/// The exploration of a face for its classification: the half-lines from the point to classify, the wires and their
/// edges (with their pcurves).
/// </summary>
/// <remarks>A working object (decision 21). It only reads the face.</remarks>
internal class FaceExplorer : IFaceExplorer<ClassifierEdge>
{
    private const double Probing_Start = 0.123;
    private const double Probing_End = 0.7;
    private const double Probing_Step = 0.2111;

    // Kerf (decision 89552): a ray that meets its edge at no more than this only touches it to the intersector, whose limit is
    // 1e-8 (IntImpParGen's TOLERANCE_ANGULAIRE), and tells nothing of the point's side; where parameters are an angle and a
    // length of 1e8, every ray to an edge up the surface does
    private const double TouchingAngle = 1e-7;

    // Kerf (decision 89555): where OCCT's three points of each edge leave no half-line, three more of each are aimed at, up to four
    // times, each time the golden section on; and no more than so many refused, so a face of thousands of edges isn't slow
    private const double Golden = 0.6180339887498949;
    private const int MorePasses = 4, MostMore = 300;

    private Face _face;
    private Explorer _wExplorer = new();
    private Explorer _eExplorer = new();
    private int _curEdgeInd;
    private double _curEdgePar;
    private double _maxTolerance;
    private bool _useBndBox;
    private bool _raysLeft; // Kerf: see AvoidCorners
    private bool _raysUsedUp;
    private int _pass, _refused;
    private double _tolerance; // the classification's, in the explorer's units
    private Boundary? _boundary;

    private readonly IndexedMap<Shape, NCollection_List<Shape>> _mapVE =
        new(ShapeHasher.Instance);

    private double _uMin;
    private double _uMax;
    private double _vMin;
    private double _vMax;

    /// <summary>An explorer of the face <paramref name="f"/> (taken FORWARD).</summary>
    public FaceExplorer(in Face f)
    {
        _face = f;
        _curEdgeInd = 1;
        _curEdgePar = Probing_Start;
        _maxTolerance = 0.1;
        _useBndBox = false;
        _uMin = global::Kerf.Engine.Foundation.Precision.Infinite();
        _uMax = -global::Kerf.Engine.Foundation.Precision.Infinite();
        _vMin = global::Kerf.Engine.Foundation.Precision.Infinite();
        _vMax = -global::Kerf.Engine.Foundation.Precision.Infinite();
        _face.Orient(Forward);
    }

    /// <summary>Computes the UV bounds of the face.</summary>
    protected void ComputeFaceBounds()
    {
        Surface surface = Tool.Surface(_face, out Placement _)!;
        surface.ParameterBounds(out _uMin, out _uMax, out _vMin, out _vMax);
        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(_uMin) || global::Kerf.Engine.Foundation.Precision.IsInfinite(_uMax)
            || global::Kerf.Engine.Foundation.Precision.IsInfinite(_vMin) || global::Kerf.Engine.Foundation.Precision.IsInfinite(_vMax))
        {
            BrepTools.UVBounds(_face, out _uMin, out _uMax, out _vMin, out _vMax);
        }
    }

    /// <summary>
    /// Checks the point, and moves it if it is too far from the face's UV box: to the line from the box's centre to
    /// the point. Returns true if the point was not changed.
    /// </summary>
    /// <remarks>Kerf: a point in the explorer's own units (see <see cref="Rescale"/>) was checked before.</remarks>
    public bool CheckPoint(ref Point2D point) => _boundary?.Curves is not null || MovedNearer(ref point);

    private bool MovedNearer(ref Point2D point)
    {
        if (_uMin > _uMax)
        {
            ComputeFaceBounds();
        }

        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(_uMin) || global::Kerf.Engine.Foundation.Precision.IsInfinite(_uMax)
            || global::Kerf.Engine.Foundation.Precision.IsInfinite(_vMin) || global::Kerf.Engine.Foundation.Precision.IsInfinite(_vMax))
        {
            return true;
        }

        Point2D centerPnt = new((_uMin + _uMax) / 2, (_vMin + _vMax) / 2);
        double distance = centerPnt.DistanceTo(point);
        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(distance))
        {
            point = point.WithCoord(_uMin - (_uMax - _uMin), _vMin - (_vMax - _vMin));
            return false;
        }
        else
        {
            double epsilon = Epsilon(distance);
            if (epsilon > Max(_uMax - _uMin, _vMax - _vMin))
            {
                Vector2D linVec = new(centerPnt, point);
                Direction2D linDir = new(linVec);
                point = new Point2D(centerPnt.XY() + linDir.XY() * (2.0 * epsilon));
                return false;
            }
        }

        return true;
    }

    /// <summary>True if the point is outside a bounding volume of the face: always false.</summary>
    public virtual bool Reject(in Point2D p) => false;

    /// <summary>
    /// A half-line from <paramref name="p"/> in <paramref name="l"/>, with in <paramref name="par"/> the parameter up
    /// to which it meets the face's boundary at least once. Starts again from the first edge.
    /// </summary>
    public bool Segment(in Point2D p, out Line2D l, out double par)
    {
        _curEdgeInd = 1;
        _curEdgePar = Probing_Start;
        _raysLeft = false;
        _raysUsedUp = false;
        (_pass, _refused) = (0, 0);

        return OtherSegment(p, out l, out par);
    }

    /// <summary>
    /// Kerf (decisions 89552 and 89555): takes no half-line that passes a corner of the boundary, or that only touches the edge
    /// it aims at. Two pcurves need meet only within their vertex's tolerance, so a ray between their ends can miss both, or
    /// cross both where they overlap, and the point is then on the wrong side however far from the boundary it is; and by a
    /// clean corner the intersector gives an edge's end up to <see cref="ClassifierEdge.EndTolerance"/> past it. OCCT aims
    /// there whenever the point lies just off an edge's line, past the edge's end, and its own check for such a gap
    /// (Intersector.CheckSkip) runs only for a ray that misses the edge altogether. Where no half-line is left the side isn't
    /// told (<see cref="IsUndecided"/>). Off by default: the ray decides which edge a classification names, and the other
    /// users are compared with OCCT.
    /// </summary>
    internal bool AvoidCorners { get; init; }

    /// <summary>
    /// Kerf (decision 89555): the half-lines were used up and none told the point's side. Only with <see cref="AvoidCorners"/>;
    /// false for a face without edges to aim at, which is all inside.
    /// </summary>
    internal bool IsUndecided(bool noWires) => AvoidCorners && _raysUsedUp && (_raysLeft || !noWires);

    /// <summary>
    /// Kerf (decision 89555): the point is at a corner, within the tolerance and four times the corner's margin (never over
    /// a hundredth of the face, whose side is then said not to be told). The few half-lines from so near can all pass the
    /// corner, and the point's side of the boundary, no further off than that, isn't told. It counts as on the boundary, and
    /// what its own distance is under the boundary's goes into the uncertainty, as for any point there.
    /// </summary>
    internal bool IsAtCorner(in Point2D point, double tolerance)
    {
        foreach (ref readonly Corner corner in System.Runtime.InteropServices.CollectionsMarshal.AsSpan((_boundary ??= Bound()).Corners))
        {
            double u = Math.Min(4 * corner.MarginU, _boundary.NearU) + tolerance, v = Math.Min(4 * corner.MarginV, _boundary.NearV) + tolerance;
            if (Math.Abs(corner.At.X - point.X) <= u && Math.Abs(corner.At.Y - point.Y) <= v)
            {
                return true;
            }

            foreach (Point2D other in corner.More ?? [])
            {
                if (Math.Abs(other.X - point.X) <= u && Math.Abs(other.Y - point.Y) <= v)
                {
                    return true;
                }
            }
        }

        return false;
    }

    /// <summary>Kerf: takes the corners another explorer of the same face found, so they are found once for all of its points.</summary>
    internal void ShareCorners(FaceExplorer other) => _boundary ??= other._boundary;

    // Kerf (decision 89555): the end tolerance of the intersector where corners are avoided, a thousandth of
    // OCCT's 1e-5: no crossing near an edge's end is asked for, so it is only to be above the intersector's own 1e-9, and the
    // less it is the narrower the faces that can be told
    private const double EndTolerance = 1e-8;

    // Kerf: a place on the boundary no ray may pass by: the pcurves' ends at a vertex, near one another, with the points where
    // they cross before their ends, or a kink inside a pcurve; and how near a ray may pass in each parameter
    private readonly record struct Corner(Point2D[]? More, Point2D At, double MarginU, double MarginV);

    // Kerf: what the rays are kept off and, in a face classified in other units, its pcurves in them (each edge's FORWARD and
    // REVERSED, a seam's being two), the units and the tolerance on the boundary
    private sealed class Boundary
    {
        public List<Corner> Corners = [];
        public Dictionary<Shape, (Rescaled? Forward, Rescaled? Reversed)>? Curves;
        public double ScaleU = 1, ScaleV = 1, Tolerance;
        public double NearU, NearV; // a hundredth of the corners' extent

        public Rescaled? Of(in Edge edge) =>
            Curves!.TryGetValue(edge, out var both) ? edge.Orientation == Forward ? both.Forward : both.Reversed : null;
    }

    // An edge the rays are aimed at and meet, with its pcurve and range
    private readonly record struct Used(Edge Edge, Curve2D Curve, double First, double Last);

    private sealed record Rescaled(Curve2D Curve, double First, double Last);

    /// <summary>
    /// Kerf (decision 89556): takes a point and tolerance of the face's parameters into the units the explorer classifies in.
    /// The intersector's tolerances are absolute, and a crossing at an angle under 1e-8 is a touch to it: on a face 1e-6 of a
    /// parameter wide or whose parameters run to a million times one another, nearly every ray meets an edge so. Where a
    /// face's parameters differ by over a hundred times, or run under 1 or over 10000, both are taken to one extent between.
    /// Only with <see cref="AvoidCorners"/>, and for pcurves that are lines and splines, which any units leave lines and splines.
    /// </summary>
    internal void Rescale(ref Point2D point, ref double tolerance)
    {
        _tolerance = tolerance;
        if (!AvoidCorners || (_boundary ??= Bound()).Curves is null)
        {
            return;
        }

        // OCCT's check of a point far off the face, in the face's own parameters
        while (!MovedNearer(ref point))
        {
        }

        point = new Point2D(point.X * _boundary.ScaleU, point.Y * _boundary.ScaleV);
        tolerance = _tolerance = _boundary.Tolerance;
    }

    private Curve2D? Pcurve(in Edge edge, out double first, out double last)
    {
        if (_boundary?.Curves is null)
        {
            return Tool.CurveOnSurface(edge, _face, out first, out last);
        }

        Rescaled? curve = _boundary.Of(edge);
        (first, last) = curve is null ? (0, 0) : (curve.First, curve.Last);
        return curve?.Curve;
    }

    private Boundary Bound()
    {
        var bound = new Boundary();
        var used = new List<Used>();
        double u0 = double.PositiveInfinity, u1 = double.NegativeInfinity, v0 = u0, v1 = u1;
        bool splines = true;
        for (var edges = new Explorer(_face, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (edge.Orientation is not (Forward or Reversed) || Tool.CurveOnSurface(edge, _face, out double first, out double last) is not { } curve)
            {
                continue;
            }

            curve = Basis(curve);
            used.Add(new Used(edge, curve, first, last));
            splines &= curve is LineCurve2D or BSplineCurve2D or BezierCurve2D
                       && !global::Kerf.Engine.Foundation.Precision.IsInfinite(first) && !global::Kerf.Engine.Foundation.Precision.IsInfinite(last);
            for (int i = 0, n = curve is LineCurve2D ? 1 : 4; i <= n && splines; i++)
            {
                Point2D at = curve.Evaluate(i == n ? last : first + 0.25 * i * (last - first));
                (u0, u1) = (Math.Min(u0, at.X), Math.Max(u1, at.X));
                (v0, v1) = (Math.Min(v0, at.Y), Math.Max(v1, at.Y));
            }
        }

        double wide = u1 - u0, high = v1 - v0, most = Math.Max(wide, high), least = Math.Min(wide, high);
        if (splines && least > 0 && (most > 100 * least || most < 1 || most > 1e4))
        {
            double to = Math.Clamp(most, 1, 1e4);
            (bound.ScaleU, bound.ScaleV) = (to / wide, to / high);
            bound.Curves = new(ShapeHasher.Instance);
            foreach (ref Used one in System.Runtime.InteropServices.CollectionsMarshal.AsSpan(used))
            {
                bound.Curves.TryGetValue(one.Edge, out var both);
                Rescaled made = InUnits(one.Curve, one.First, one.Last, bound.ScaleU, bound.ScaleV);
                bound.Curves[one.Edge] = one.Edge.Orientation == Forward ? (made, both.Reversed) : (both.Forward, made);
                one = new Used(one.Edge, made.Curve, made.First, made.Last);
            }

            var surface = new FaceSurfaceAdaptor(_face, false);
            var (onU, onV) = FootSide.Resolution(_face, surface, Math.Min(Tool.Tolerance(_face), global::Kerf.Engine.Foundation.Precision.Confusion()));
            bound.Tolerance = Math.Max(Math.Min(onU * bound.ScaleU, onV * bound.ScaleV), 1e-12 * to);
        }

        Corners(_face, used, bound);
        return bound;
    }

    private static Curve2D Basis(Curve2D curve)
    {
        while (curve is TrimmedCurve2D trimmed)
        {
            curve = trimmed.BasisCurve;
        }

        return curve;
    }

    private static Rescaled InUnits(Curve2D curve, double first, double last, double scaleU, double scaleV)
    {
        if (curve is BSplineCurve2D spline)
        {
            var copy = new BSplineCurve2D(spline);
            for (int i = 1; i <= copy.ControlPointCount; i++)
            {
                Point2D pole = copy.Pole(i);
                copy.SetPole(i, new Point2D(pole.X * scaleU, pole.Y * scaleV));
            }

            return new Rescaled(copy, first, last);
        }

        if (curve is BezierCurve2D bezier)
        {
            var copy = new BezierCurve2D(bezier);
            for (int i = 1; i <= copy.ControlPointCount; i++)
            {
                Point2D pole = copy.Pole(i);
                copy.SetPole(i, new Point2D(pole.X * scaleU, pole.Y * scaleV));
            }

            return new Rescaled(copy, first, last);
        }

        Point2D from = curve.Evaluate(first), to = curve.Evaluate(last);
        var along = new Vector2D((to.X - from.X) * scaleU, (to.Y - from.Y) * scaleV);
        if (along.Magnitude == 0)
        {
            along = new Vector2D(1, 0); // an edge of no length: a line run over nothing
            last = first;
        }

        double length = last == first ? 0 : along.Magnitude;
        return new Rescaled(new LineCurve2D(new Point2D(from.X * scaleU, from.Y * scaleV), new Direction2D(along)), 0, length);
    }

    // Whether the half-line up to par passes a corner between its points, or by one within the margin
    private bool PassesCorner(in Line2D l, double par)
    {
        double ox = l.Origin.X, oy = l.Origin.Y, dx = l.Direction.X, dy = l.Direction.Y, ax = Math.Abs(dx), ay = Math.Abs(dy);
        foreach (ref readonly Corner corner in System.Runtime.InteropServices.CollectionsMarshal.AsSpan((_boundary ??= Bound()).Corners))
        {
            double margin = ay * corner.MarginU + ax * corner.MarginV;
            double x = corner.At.X - ox, y = corner.At.Y - oy;
            double low = dx * y - dy * x, high = low;
            if (corner.More is { } more)
            {
                foreach (Point2D point in more)
                {
                    double side = dx * (point.Y - oy) - dy * (point.X - ox);
                    low = Math.Min(low, side);
                    high = Math.Max(high, side);
                }
            }

            if (low > margin || high < -margin)
            {
                continue;
            }

            double reach = ax * corner.MarginU + ay * corner.MarginV;
            double near = dx * x + dy * y, far = near;
            if (corner.More is { } others)
            {
                foreach (Point2D point in others)
                {
                    double along = dx * (point.X - ox) + dy * (point.Y - oy);
                    near = Math.Min(near, along);
                    far = Math.Max(far, along);
                }
            }

            if (far >= -reach && near <= par + reach)
            {
                return true;
            }
        }

        return false;
    }

    private readonly record struct End(Vertex At, Point2D Point, Vector2D Inward, double MarginU, double MarginV);

    // The face's corners. The margin is what the intersector may miss a crossing by, or give an end by past it, in each
    // parameter: twice its end tolerance, a distance in the parameters for lines and splines but a conic's own parameter,
    // so times its speed; 50 roundings of the largest coordinate (the size rule's, decision 97801); and 300 roundings of the
    // curve's parameter at its speed there. The last is what math_FunctionRoots leaves unsearched: its samples are the first
    // parameter and up to 600 steps added one by one, whose rounding can leave the last short of the curve's end. On a
    // cylinder of radius 17 km cut aslant the 8 roundings it was short by were 2e-6 of length, and a ray that crossed the
    // cut's edge there went on to the next edge as if the point were inside
    private static void Corners(Face face, List<Used> used, Boundary bound)
    {
        var ends = new List<End>(2 * used.Count);
        List<Corner> corners = bound.Corners;
        double u0 = double.PositiveInfinity, u1 = double.NegativeInfinity, v0 = u0, v1 = u1;
        foreach (var (edge, basis, first, last) in used)
        {
            bool lengths = basis is LineCurve2D or BSplineCurve2D or BezierCurve2D;
            // An edge with no end is met by its line, not by samples up to its end
            double roundings = 300 * RealEpsilon() * Math.Max(global::Kerf.Engine.Foundation.Precision.IsInfinite(first) ? 0 : Math.Abs(first),
                                                              global::Kerf.Engine.Foundation.Precision.IsInfinite(last) ? 0 : Math.Abs(last));
            Exploration.Vertices(edge, out Vertex head, out Vertex tail);
            Add(head, first, 1);
            Add(tail, last, -1);

            if (basis is BSplineCurve2D spline)
            {
                Kinks(spline, first, last);
            }

            // A spline's knots where it turns sharply: the intersector samples it across them, and a ray by a kink can meet both
            // sides or neither. One of full multiplicity may; at any other the tangent is one, and turns only where the speed
            // is nothing, as where a control point is repeated: under a thousandth of the mean speed of the span on one side
            void Kinks(BSplineCurve2D curve, double from, double to)
            {
                double period = curve.IsPeriodic ? curve.LastParameter - curve.FirstParameter : 0;
                double shift = period > 0 ? period * Math.Floor((from - curve.FirstParameter) / period) : 0;
                for (; ; shift += period)
                {
                    for (int i = 1; i <= curve.KnotCount; i++)
                    {
                        double knot = curve.Knot(i) + shift;
                        if (knot > from && knot < to && (curve.Multiplicity(i) >= curve.Degree || Stops(curve, i, shift)))
                        {
                            End kink = At(default, knot, 1);
                            corners.Add(new Corner(null, kink.Point, kink.MarginU, kink.MarginV));
                        }
                    }

                    if (!(period > 0) || curve.LastParameter + shift >= to)
                    {
                        return;
                    }
                }
            }

            End At(in Vertex vertex, double at, int inward)
            {
                basis.D1(at, out Point2D point, out Vector2D speed);
                double end = 2 * EndTolerance * (lengths ? 1 : Math.Max(1, speed.Magnitude));
                return new End(vertex, point, speed * inward, end + 50 * RealEpsilon() * Math.Abs(point.X) + roundings * Math.Abs(speed.X),
                               end + 50 * RealEpsilon() * Math.Abs(point.Y) + roundings * Math.Abs(speed.Y));
            }

            void Add(in Vertex vertex, double at, int inward)
            {
                if (vertex.IsDefault || global::Kerf.Engine.Foundation.Precision.IsInfinite(at))
                {
                    return;
                }

                End end = At(vertex, at, inward);
                ends.Add(end);
                (u0, u1) = (Math.Min(u0, end.Point.X), Math.Max(u1, end.Point.X));
                (v0, v1) = (Math.Min(v0, end.Point.Y), Math.Max(v1, end.Point.Y));
            }
        }

        (bound.NearU, bound.NearV) = (Math.Max(0, 0.01 * (u1 - u0)), Math.Max(0, 0.01 * (v1 - v0)));

        // The ends at each vertex, each naming the next and the last the first: compared one with another on the few edges most
        // faces have, by their hashes on more
        var next = new int[ends.Count];
        var latest = ends.Count > 32 ? new Dictionary<Shape, int>(ends.Count, ShapeHasher.Instance) : null;
        for (int i = 0; i < ends.Count; i++)
        {
            int before = -1;
            if (latest is not null)
            {
                before = latest.TryGetValue(ends[i].At, out int found) ? found : -1;
                latest[ends[i].At] = i;
            }
            else
            {
                for (int j = i - 1; j >= 0 && before < 0; j--)
                {
                    before = ends[j].At.IsSame(ends[i].At) ? j : -1;
                }
            }

            next[i] = before < 0 ? i : next[before];
            if (before >= 0)
            {
                next[before] = i;
            }
        }

        // One corner for the ends at a vertex near one another: within a hundredth of the ends' extent, or a hundred times
        // the nearest two's distance, but not half a turn of the surface. The others are a seam's or a pole's, whole periods apart
        (double U, double V)? round = null;
        bool IsRoundApart(Point2D a, Point2D b)
        {
            double u = Math.Abs(a.X - b.X), v = Math.Abs(a.Y - b.Y);
            if (u <= bound.NearU && v <= bound.NearV)
            {
                return false;
            }

            if (round is null)
            {
                var surface = new FaceSurfaceAdaptor(face, false);
                round = (bound.ScaleU * (surface.IsUPeriodic ? surface.UPeriod() : surface.IsUClosed ? surface.LastUParameter() - surface.FirstUParameter() : double.PositiveInfinity),
                         bound.ScaleV * (surface.IsVPeriodic ? surface.VPeriod() : surface.IsVClosed ? surface.LastVParameter() - surface.FirstVParameter() : double.PositiveInfinity));
            }

            return u >= 0.5 * round.Value.U || v >= 0.5 * round.Value.V;
        }

        var taken = new bool[ends.Count];
        var cluster = new List<int>();
        for (int i = 0; i < ends.Count; i++)
        {
            if (taken[i])
            {
                continue;
            }

            taken[i] = true;
            cluster.Clear();
            cluster.Add(i);
            for (int c = 0; c < cluster.Count; c++)
            {
                Point2D from = ends[cluster[c]].Point;
                double nearest = double.PositiveInfinity;
                for (int j = next[cluster[c]]; j != cluster[c]; j = next[j])
                {
                    nearest = Math.Min(nearest, ends[j].Point.DistanceTo(from));
                }

                for (int j = next[cluster[c]]; j != cluster[c]; j = next[j])
                {
                    if (!taken[j]
                        && ((ends[j].Point.DistanceTo(from) <= 100 * nearest && !IsRoundApart(ends[j].Point, from))
                            || (Math.Abs(ends[j].Point.X - from.X) <= 0.01 * (u1 - u0) && Math.Abs(ends[j].Point.Y - from.Y) <= 0.01 * (v1 - v0))))
                    {
                        taken[j] = true;
                        cluster.Add(j);
                    }
                }
            }

            corners.Add(Joined(ends, cluster));
        }
    }

    // Whether a curve's speed at a knot is under a thousandth of its mean speed over the span before or after it
    private static bool Stops(BSplineCurve2D curve, int i, double shift)
    {
        double knot = curve.Knot(i) + shift;
        curve.D1(knot, out Point2D at, out Vector2D speed);
        double period = curve.IsPeriodic ? curve.LastParameter - curve.FirstParameter : 0, most = 0;
        double before = i > 1 ? curve.Knot(i - 1) + shift : period > 0 ? curve.Knot(curve.KnotCount - 1) + shift - period : knot;
        double after = i < curve.KnotCount ? curve.Knot(i + 1) + shift : period > 0 ? curve.Knot(2) + shift + period : knot;
        foreach (double other in (ReadOnlySpan<double>)[before, after])
        {
            if (other != knot)
            {
                most = Math.Max(most, curve.Evaluate(other).DistanceTo(at) / Math.Abs(other - knot));
            }
        }

        return speed.Magnitude <= 1e-3 * most;
    }

    // The ends of a cluster as one corner, with the points where two of them cross before their ends
    private static Corner Joined(List<End> ends, List<int> cluster)
    {
        End first = ends[cluster[0]];
        double marginU = first.MarginU, marginV = first.MarginV;
        List<Point2D>? more = null;
        for (int k = 1; k < cluster.Count; k++)
        {
            End b = ends[cluster[k]];
            marginU = Math.Max(marginU, b.MarginU);
            marginV = Math.Max(marginV, b.MarginV);
            for (int m = 0; m < k; m++)
            {
                // a + s·ta = b + t·tb, each tangent pointing into its edge
                End a = ends[cluster[m]];
                Vector2D between = new(a.Point, b.Point);
                double across = a.Inward.Cross(b.Inward);
                double s = between.Cross(b.Inward) / across, t = between.Cross(a.Inward) / across;
                double apart = between.Magnitude;
                if (apart > 0 && (s > 0 || t > 0) && Math.Abs(s) * a.Inward.Magnitude <= 1000 * apart && Math.Abs(t) * b.Inward.Magnitude <= 1000 * apart)
                {
                    (more ??= []).Add(a.Point.Translated(a.Inward * s));
                }
            }

            if (b.Point.X != first.Point.X || b.Point.Y != first.Point.Y)
            {
                (more ??= []).Add(b.Point);
            }
        }

        return new Corner(more?.ToArray(), first.Point, marginU, marginV);
    }

    /// <summary>Another half-line from <paramref name="p"/> (see <see cref="Segment"/>): each call gives another one.</summary>
    public bool OtherSegment(in Point2D p, out Line2D l, out double par)
    {
        while (!NextSegment(p, out l, out par))
        {
            // A point at a corner is on the boundary (IsAtCorner): a ray that happened to miss the corner would tell a side
            if (!AvoidCorners || !_raysLeft || _pass == MorePasses || _refused >= MostMore || (_pass == 0 && IsAtCorner(p, _tolerance)))
            {
                _raysUsedUp = true;
                return false;
            }

            _pass++;
            _curEdgeInd = 1;
            _curEdgePar = Probing_Start;
        }

        return true;
    }

    // On to the edge's next point, the last having given no half-line
    private void Skip()
    {
        _refused += _pass == 0 ? 0 : 1;
        _curEdgePar = StepLimit.Moved(_curEdgePar, _curEdgePar + Probing_Step);
    }

    private bool NextSegment(in Point2D p, out Line2D l, out double par)
    {
        var expF = new Explorer(_face, ShapeKind.Edge);
        int i;
        double fPar;
        double lPar;
        Curve2D? c2d;
        double tolParConf2 = global::Kerf.Engine.Foundation.Precision.PConfusion() * global::Kerf.Engine.Foundation.Precision.PConfusion();
        Point2D pOnC;
        double paramIn;
        // C++ leaves L and Par unwritten for the edges it skips; they are written before every return
        l = new Line2D();
        par = 0.0;

        for (i = 1; expF.More(); expF.Next(), i++)
        {
            if (i != _curEdgeInd)
            {
                continue;
            }

            Shape localShape = expF.Current();
            Orientation orientation = localShape.Orientation;

            if (orientation == Forward || orientation == Reversed)
            {
                Edge edge = ShapeCasts.Edge(localShape);

                c2d = Pcurve(edge, out fPar, out lPar);

                if (c2d is not null)
                {
                    // Treatment of infinite cases.
                    if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(fPar))
                    {
                        if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(lPar))
                        {
                            fPar = -1.0;
                            lPar = 1.0;
                        }
                        else
                        {
                            fPar = lPar - 1.0;
                        }
                    }
                    else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(lPar))
                    {
                        lPar = fPar + 1.0;
                    }

                    for (; _curEdgePar < Probing_End && _refused < MostMore; Skip())
                    {
                        double part = _pass == 0 ? _curEdgePar : (_curEdgePar + _pass * Golden) % 1;
                        paramIn = part * fPar + (1.0 - part) * lPar;

                        c2d.D1(paramIn, out pOnC, out Vector2D tanVec);
                        par = pOnC.DistanceSquaredTo(p);

                        if (par > tolParConf2)
                        {
                            Vector2D linVec = new(p, pOnC);
                            Direction2D linDir = new(linVec);

                            double tanMod = tanVec.MagnitudeSquared;
                            if (tanMod < tolParConf2)
                            {
                                _raysLeft = true; // Kerf: a pcurve run over a great range isn't a missing edge
                                continue;
                            }

                            tanVec /= Math.Sqrt(tanMod);
                            double sinA = tanVec.Cross(new Vector2D(linDir.XY()));
                            const double smallAngle = 0.001;
                            bool isSmallAngle = false;
                            if (Math.Abs(sinA) < smallAngle)
                            {
                                isSmallAngle = true;
                                // The line from the input point P to the current point on edge
                                // is tangent to the edge curve. This condition is bad for classification.
                                // Therefore try to go to another point in the hope that there will be
                                // no tangent. If there tangent is preserved then leave the last point in
                                // order to get this edge chance to participate in classification.
                                if (_curEdgePar + Probing_Step < Probing_End)
                                {
                                    continue;
                                }
                            }

                            l = new Line2D(p, linDir);

                            // Check if ends of a curve lie on a line.
                            c2d.D0(fPar, out pOnC);
                            Point2D fpOnC = pOnC;
                            if (l.DistanceSquaredTo(pOnC) > tolParConf2)
                            {
                                c2d.D0(lPar, out pOnC);
                                if (l.DistanceSquaredTo(pOnC) > tolParConf2)
                                {
                                    if (isSmallAngle)
                                    {
                                        // Try to find minimal distance between curve and line

                                        var proj = new ProjectPointOnCurve2D();
                                        proj.Init(p, c2d, fPar, lPar);
                                        if (proj.NbPoints() > 0)
                                        {
                                            Point2D lpOnC = pOnC;
                                            double fDist = p.DistanceSquaredTo(fpOnC);
                                            double lDist = p.DistanceSquaredTo(lpOnC);
                                            double minDist = proj.LowerDistance();
                                            minDist *= minDist;
                                            pOnC = proj.NearestPoint();
                                            if (minDist > fDist)
                                            {
                                                minDist = fDist;
                                                pOnC = fpOnC;
                                            }

                                            if (minDist > lDist)
                                            {
                                                minDist = lDist;
                                                pOnC = lpOnC;
                                            }

                                            if (minDist < par)
                                            {
                                                par = minDist;
                                                if (par < tolParConf2)
                                                {
                                                    continue;
                                                }

                                                linVec = linVec.WithXY((pOnC.XY() - p.XY()));
                                                linDir = linDir.WithXY(linVec.XY());
                                                l = new Line2D(p, linDir);
                                            }
                                        }
                                    }

                                    if (AvoidCorners && (Math.Abs(sinA) <= TouchingAngle || PassesCorner(l, Math.Sqrt(par))))
                                    {
                                        _raysLeft = true;
                                        continue;
                                    }

                                    _curEdgePar += Probing_Step;
                                    if (_curEdgePar >= Probing_End)
                                    {
                                        _curEdgeInd++;
                                        _curEdgePar = Probing_Start;
                                    }

                                    par = Math.Sqrt(par);
                                    return true;
                                }
                            }
                        }
                    }
                } // if (!aC2d.IsNull()) {
            } // if (anOrientation == TopAbs_FORWARD ...

            // This curve is not valid for line construction. Go to another edge.
            _curEdgeInd++;
            _curEdgePar = Probing_Start;
        }

        // nothing found, return an horizontal line
        par = RealLast();
        l = new Line2D(p, new Direction2D(Direction2D.D.X));

        return false;
    }

    /// <summary>Starts an exploration of the wires.</summary>
    public void InitWires() => _wExplorer.Init(_face, ShapeKind.Wire);

    /// <summary>True if there is a current wire.</summary>
    public bool MoreWires() => _wExplorer.More();

    /// <summary>Moves to the next wire.</summary>
    public void NextWire() => _wExplorer.Next();

    /// <summary>True if the wire's bounding volume doesn't meet the segment: always false.</summary>
    public virtual bool RejectWire(in Line2D l, double par) => false;

    /// <summary>Starts an exploration of the edges of the current wire.</summary>
    public void InitEdges()
    {
        _eExplorer.Init(_wExplorer.Current(), ShapeKind.Edge);
        _mapVE.Clear();
        Exploration.MapShapesAndAncestors(_wExplorer.Current(), ShapeKind.Vertex, ShapeKind.Edge, _mapVE);
    }

    /// <summary>True if there is a current edge.</summary>
    public bool MoreEdges() => _eExplorer.More();

    /// <summary>Moves to the next edge.</summary>
    public void NextEdge() => _eExplorer.Next();

    /// <summary>True if the edge's bounding volume doesn't meet the segment: always false.</summary>
    public virtual bool RejectEdge(in Line2D l, double par) => false;

    /// <summary>
    /// Writes the current edge of the current wire into <paramref name="e"/>, with its orientation. As in OCCT, the
    /// next edge of <paramref name="e"/> is left as it was when the current edge has none (see
    /// <see cref="ClassifierEdge.SetNextEdge"/>).
    /// </summary>
    public void CurrentEdge(ref ClassifierEdge e, out Orientation or)
    {
        // OCCT: the next edge left from the previous edge reaches the intersector's CheckSkip for an edge without one
        // (a closed edge, or a vertex with more than two edges) (occt-issues.md)
        e.ChangeEdge() = ShapeCasts.Edge(_eExplorer.Current());
        e.ChangeFace() = _face;
        or = e.Edge().Orientation;
        e.SetNextEdge(_mapVE);
        e.SetMaxTolerance(_maxTolerance);
        e.SetUseBndBox(_useBndBox);
        if (AvoidCorners)
        {
            // The intersector's check for a gap at a loose vertex (Intersector.CheckSkip) puts a crossing between this edge's end
            // and the next edge's, or, where there is no one next edge, a whole other edge's: no ray passes a gap here
            e.SetMaxTolerance(double.PositiveInfinity);
            e.EndTolerance = EndTolerance;
            if (_boundary?.Curves is not null)
            {
                Rescaled? curve = _boundary.Of(e.Edge());
                e.Rescaled = curve?.Curve;
                e.RescaledRange = curve is null ? default : (curve.First, curve.Last);
            }
        }
    }

    /// <summary>The maximum tolerance given to the edges.</summary>
    public double MaxTolerance() => _maxTolerance;

    /// <summary>Sets the maximum tolerance from which the intersector checks for a vertex with a high tolerance.</summary>
    public void SetMaxTolerance(double value) => _maxTolerance = value;

    /// <summary>True if the intersector uses bounding boxes.</summary>
    public bool UseBndBox() => _useBndBox;

    /// <summary>Sets whether the intersector uses bounding boxes.</summary>
    public void SetUseBndBox(bool value) => _useBndBox = value;
}
