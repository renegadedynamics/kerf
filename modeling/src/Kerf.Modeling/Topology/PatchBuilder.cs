using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// <see cref="Patch"/>'s work (decisions 87003 to 87006): the loop ordered and checked, the surface chosen and built, and
/// measured against the loop through the kernel's public geometry alone.
/// </summary>
internal static class PatchBuilder
{
    // Ends closer than this meet (as a wire's joins); gaps over SnapAbove are closed by moving the ends to meet
    internal const double JoinTolerance = 1e-6;
    private const double SnapAbove = 1e-9;
    // Samples along each edge for the checks and the measures
    private const int Samples = 64;
    // A Coons patch's surface is checked for folds on this grid
    private const int FoldGrid = 33;
    // A corner turning back by this much or more is a cusp: the loop runs back along itself
    private const double CuspDegrees = 179.9;

    /// <summary>What was asked, checked on its own.</summary>
    internal sealed record Request(ImmutableArray<Edge> Edges, PatchOptions Options);

    /// <summary>The edges given and the options, checked as a caller could check them, without geometry.</summary>
    internal static Request Given(IEnumerable<IShape> boundary, PatchOptions options)
    {
        ArgumentNullException.ThrowIfNull(boundary);
        ArgumentNullException.ThrowIfNull(options);
        var edges = ImmutableArray.CreateBuilder<Edge>();
        foreach (var item in boundary)
        {
            if (item is null)
                throw new ArgumentException("A shape given to a patch's boundary is null.", nameof(boundary));
            var shape = item.AsShape();
            if (shape.IsDefault)
                continue;
            if (shape.Type is not (ShapeKind.Edge or ShapeKind.Wire or ShapeKind.Compound))
                throw new ArgumentException($"A patch's boundary is edges, wires or curves, not a {TopoUtil.KindName(shape)}.", nameof(boundary));
            if (shape.Type == ShapeKind.Compound && shape.SubShapes<Face>().Any())
                throw new ArgumentException("A patch's boundary is edges, wires or curves, not faces: give a face's edges or outer wire.", nameof(boundary));
            foreach (var edge in shape.SubShapes<Edge>())
                if (!edge.IsDegenerate)
                    edges.Add(edge);
        }
        if (edges.Count == 0)
            throw new ArgumentException("A patch needs the edges of a closed loop, and none were given.", nameof(boundary));
        if (!(options.Tolerance > 0) || !double.IsFinite(options.Tolerance))
            throw new ArgumentException($"A patch's tolerance must be positive and finite, not {options.Tolerance}.", nameof(options));
        if (!(options.AngularTolerance.Radians > 0) || !double.IsFinite(options.AngularTolerance.Radians))
            throw new ArgumentException("A patch's angular tolerance must be positive and finite.", nameof(options));
        if (options.MaxDegree < 3)
            throw new ArgumentException($"A patch's highest degree must be at least 3, not {options.MaxDegree}.", nameof(options));
        if (options.MaxSegments < 1)
            throw new ArgumentException($"A patch's most segments must be at least 1, not {options.MaxSegments}.", nameof(options));
        if (options.TangentTo.IsDefault || options.Points.IsDefault)
            throw new ArgumentException("A patch's TangentTo and Points must be arrays, empty for none.", nameof(options));
        if (options.TangentTo.Any(f => f.IsDefault))
            throw new ArgumentException("A face given to a patch's TangentTo is null.", nameof(options));
        if (options.Points.Any(p => !double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z)))
            throw new ArgumentException("A point given to a patch's Points isn't finite.", nameof(options));
        return new Request(edges.ToImmutable(), options);
    }

    // ---- The loop ----

    /// <summary>One edge of the loop, run in the loop's direction.</summary>
    private sealed class Run
    {
        public required int Index { get; init; }         // in the order given, from 0
        public required Edge Given { get; init; }
        public required Edge Edge { get; set; }          // the given edge, or rebuilt to close a gap
        public double Moved { get; set; }                // how far its ends were moved to close a gap
        public required bool Forward { get; set; }       // the loop runs from its curve's first parameter to its last
        public Face? Support { get; set; }               // the face it is asked tangent to
        public Edge SupportEdge { get; set; }            // that face's edge along it
        public PatchTangentMatch? Match { get; set; }
        private Curve3D? _curve;
        private Interval _range;
        private Point3D[]? _points;

        public Curve3D Curve => Read()._curve!;
        public Interval Range => Read()._range;

        private Run Read()
        {
            if (_curve is null)
            {
                if (!Edge.TryGetCurve(out var curve, out var range) || curve is null)
                    throw Failures.Expected(ModelingDiagnostics.PatchFailed, $"Edge {Index + 1} of the patch's boundary has no curve.", shapes: [Given]);
                (_curve, _range) = (curve, range);
            }
            return this;
        }

        public void Rebuilt(Edge edge)
        {
            Edge = edge;
            (_curve, _points) = (null, null);
        }

        // The parameter s of the way along it, from 0 where the loop enters it to 1 where it leaves
        public double ParameterAt(double s) => Forward ? Range.Minimum + s * (Range.Maximum - Range.Minimum) : Range.Maximum - s * (Range.Maximum - Range.Minimum);

        public Point3D At(double s) => Curve.Evaluate(ParameterAt(s));

        public Point3D Start => At(0);

        public Point3D End => At(1);

        // The direction the loop runs at s, or the chord's where the curve's derivative vanishes
        public Vector3D DirectionAt(double s)
        {
            var d = Curve.Derivative(ParameterAt(s), 1);
            if (!Forward)
                d = d.Reversed();
            if (d.Magnitude > 1e-12)
                return d.Normalized();
            var near = At(s < 0.5 ? s + 1e-3 : s - 1e-3) - At(s);
            return (s < 0.5 ? near : near.Reversed()).Normalized();
        }

        public Point3D[] Points
        {
            get
            {
                if (_points is null)
                {
                    var points = new Point3D[Samples + 1];
                    for (int k = 0; k <= Samples; k++)
                        points[k] = At((double)k / Samples);
                    _points = points;
                }
                return _points;
            }
        }

        public double Length
        {
            get
            {
                double length = 0;
                for (int k = 0; k < Samples; k++)
                    length += Points[k].DistanceTo(Points[k + 1]);
                return length;
            }
        }
    }

    // The edges chained into one closed loop, in order, each run the loop's way
    private static List<Run> Ordered(ImmutableArray<Edge> edges)
    {
        var all = edges.Select((e, i) => new Run { Index = i, Given = e, Edge = e, Forward = true }).ToList();
        Shape[] given = [.. edges.Select(e => (Shape)e)];
        var loop = new List<Run> { all[0] };
        var used = new bool[all.Count];
        used[0] = true;
        var start = all[0].Start;
        while (true)
        {
            var end = loop[^1].End;
            var meeting = new List<(Run Run, bool Forward)>();
            for (int i = 0; i < all.Count; i++)
            {
                if (used[i])
                    continue;
                var run = all[i];
                Point3D first = run.Curve.Evaluate(run.Range.Minimum), last = run.Curve.Evaluate(run.Range.Maximum);
                if (first.DistanceTo(end) <= JoinTolerance)
                    meeting.Add((run, true));
                else if (last.DistanceTo(end) <= JoinTolerance)
                    meeting.Add((run, false));
            }
            bool closes = end.DistanceTo(start) <= JoinTolerance;
            if (meeting.Count > 1 || (meeting.Count == 1 && closes && loop.Count > 1))
            {
                Shape[] at = [loop[^1].Given, .. meeting.Select(m => (Shape)m.Run.Given)];
                throw Refusal(ModelingDiagnostics.PatchNotOneLoop, string.Create(CultureInfo.InvariantCulture,
                    $"The patch's boundary isn't one loop: {at.Length + (closes ? 1 : 0)} edge ends meet at {Formatting.Point(end)}, where a loop has two."),
                    [], at);
            }
            if (meeting.Count == 0)
            {
                if (!closes)
                {
                    // The nearest end to this one that isn't its own edge's
                    var others = all.Where(r => r != loop[^1]).SelectMany(r => new[] { r.Curve.Evaluate(r.Range.Minimum), r.Curve.Evaluate(r.Range.Maximum) }).ToList();
                    var gap = others.Count == 0 ? end.DistanceTo(start) : others.Min(p => p.DistanceTo(end));
                    throw Refusal(ModelingDiagnostics.PatchNotClosed, string.Create(CultureInfo.InvariantCulture,
                        $"The patch's boundary doesn't close: an edge ends at {Formatting.Point(end)}, {gap:G3} mm from the nearest other end, more than {JoinTolerance:G1}. A patch spans one closed loop."),
                        [("gap", gap)], given);
                }
                break;
            }
            var (next, forward) = meeting[0];
            next.Forward = forward;
            used[next.Index] = true;
            loop.Add(next);
        }
        var left = all.Where(r => !used[r.Index]).ToList();
        if (left.Count > 0)
            throw Refusal(ModelingDiagnostics.PatchNotOneLoop, string.Create(CultureInfo.InvariantCulture,
                $"The patch's boundary isn't one loop: {left.Count} of the {all.Count} edges are left over once a loop has closed. A patch spans one closed loop."),
                [], [.. left.Select(r => (Shape)r.Given)]);
        return loop;
    }

    // Each corner's gap closed, where it is over SnapAbove: a line rebuilt to the corner, another curve's end pole moved.
    // An edge asked tangent to a face isn't moved: the other edge meets it
    private static void Snapped(List<Run> loop)
    {
        int n = loop.Count;
        var starts = loop.Select(r => r.Start).ToArray();
        var ends = loop.Select(r => r.End).ToArray();
        bool any = false;
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            var gap = ends[i].DistanceTo(starts[j]);
            if (gap <= SnapAbove)
                continue;
            bool fixedI = loop[i].Support is not null, fixedJ = loop[j].Support is not null;
            if (fixedI && fixedJ)
                continue;
            var corner = fixedI ? ends[i] : fixedJ ? starts[j] : new Point3D((ends[i].X + starts[j].X) / 2, (ends[i].Y + starts[j].Y) / 2, (ends[i].Z + starts[j].Z) / 2);
            (ends[i], starts[j]) = (corner, corner);
            any = true;
        }
        if (!any)
            return;
        foreach (var run in loop)
        {
            var (from, to) = (starts[loop.IndexOf(run)], ends[loop.IndexOf(run)]);
            double moved = Math.Max(from.DistanceTo(run.Start), to.DistanceTo(run.End));
            if (moved <= SnapAbove)
                continue;
            Edge rebuilt;
            if (run.Edge.ToCurve().TryGetLine(out _))
            {
                rebuilt = Failures.Get(ShapeFactory.Line(from, to), () => "patch");
                run.Forward = true;
            }
            else
            {
                // The curve in its own direction, its end poles moved: the loop runs along it as before
                var spline = Failures.Get(new TrimmedCurve3D(run.Curve, run.Range.Minimum, run.Range.Maximum).ToBSpline(), () => "patch");
                var (first, last) = run.Forward ? (from, to) : (to, from);
                spline = spline.WithControlPoint(0, first).WithControlPoint(spline.ControlPointCount - 1, last);
                rebuilt = Failures.Get(ShapeFactory.FromCurve(spline), () => "patch");
            }
            run.Moved = moved;
            run.Rebuilt(rebuilt);
        }
    }

    // ---- The checks ----

    // Newell's vector area of the loop's polygon, and the polygon's points
    private static (Vector3D Area, List<Point3D> Points) Polygon(List<Run> loop)
    {
        var points = loop.SelectMany(r => r.Points.Take(Samples)).ToList();
        double x = 0, y = 0, z = 0;
        for (int i = 0; i < points.Count; i++)
        {
            Point3D a = points[i], b = points[(i + 1) % points.Count];
            x += (a.Y - b.Y) * (a.Z + b.Z);
            y += (a.Z - b.Z) * (a.X + b.X);
            z += (a.X - b.X) * (a.Y + b.Y);
        }
        return (new Vector3D(x / 2, y / 2, z / 2), points);
    }

    // The loop refused if it encloses no area: on a line, two edges on one another, or a sliver
    private static void CheckArea(List<Run> loop, List<Point3D> points, Vector3D area, double tolerance)
    {
        Shape[] all = [.. loop.Select(r => (Shape)r.Given)];
        // On a line: every point within the tolerance of the line through the two farthest apart
        var a = points.MaxBy(p => p.DistanceTo(points[0]));
        var b = points.MaxBy(p => p.DistanceTo(a));
        var along = b - a;
        if (along.Magnitude <= tolerance || points.Max(p => (p - a).Cross(along).Magnitude / along.Magnitude) <= tolerance)
            throw Refusal(ModelingDiagnostics.PatchDegenerate, "The patch's boundary encloses no area: its edges lie on one line.", [], all);
        // Two edges on one another
        for (int i = 0; i < loop.Count; i++)
            for (int j = i + 1; j < loop.Count; j++)
                if (OneWay(loop[i], loop[j]) <= tolerance && OneWay(loop[j], loop[i]) <= tolerance)
                    throw Refusal(ModelingDiagnostics.PatchDegenerate, string.Create(CultureInfo.InvariantCulture,
                        $"The patch's boundary encloses no area: its edges {loop[i].Index + 1} and {loop[j].Index + 1} lie on one another, within {tolerance:G3} mm."),
                        [], loop[i].Given, loop[j].Given);
        // A sliver: on average narrower than the tolerance, twice its area over its length; unless it crosses itself, as a
        // bowtie's two lobes cancel in its area
        double perimeter = loop.Sum(r => r.Length);
        double width = 2 * area.Magnitude / perimeter;
        if (width > tolerance)
            return;
        CheckCrossing(loop, JoinTolerance);
        throw Refusal(ModelingDiagnostics.PatchDegenerate, string.Create(CultureInfo.InvariantCulture,
                $"The patch's boundary encloses no area to speak of: it is {width:G3} mm wide on average (twice its area, {area.Magnitude:G3} mm², over its length), under the tolerance of {tolerance:G3}."),
                [("area", area.Magnitude), ("width", width)], all);
    }

    // The largest distance from run a's points to run b's curve
    private static double OneWay(Run a, Run b)
    {
        double largest = 0;
        foreach (var p in a.Points)
        {
            largest = Math.Max(largest, Distance(b.Curve, b.Range, p));
            if (largest > 1e-3 * (1 + a.Length))
                return largest;   // far apart: no need to look further
        }
        return largest;
    }

    // The loop refused if it crosses or touches itself, or turns back at a corner
    private static void CheckCrossing(List<Run> loop, double tolerance)
    {
        int n = loop.Count;
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            if (n == 1 && loop[0].Start.DistanceTo(loop[0].End) > JoinTolerance)
                break;
            var turn = loop[i].DirectionAt(1).AngleTo(loop[j].DirectionAt(0)).Degrees;
            if (turn >= CuspDegrees)
                throw Refusal(ModelingDiagnostics.PatchLoopCrosses, string.Create(CultureInfo.InvariantCulture,
                    $"The patch's boundary turns back on itself at {Formatting.Point(loop[i].End)}, where edge {loop[i].Index + 1} meets edge {loop[j].Index + 1} ({turn:F2}°): it runs back along itself there."),
                    [("distance", 0)], loop[i].Given, loop[j].Given);
        }
        // Each edge in four pieces; pieces not next to one another must keep apart
        const int per = 4, segments = Samples / per;
        int count = n * per;
        for (int p = 0; p < count; p++)
            for (int q = p + 2; q < count; q++)
            {
                if (p == 0 && q == count - 1)
                    continue;
                Run rp = loop[p / per], rq = loop[q / per];
                int op = p % per * segments, oq = q % per * segments;
                double best = double.MaxValue, scale = 0;
                (int K, int L) at = (0, 0);
                for (int k = 0; k < segments; k++)
                {
                    scale = Math.Max(scale, rp.Points[op + k].DistanceTo(rp.Points[op + k + 1]));
                    for (int l = 0; l < segments; l++)
                    {
                        var d = SegmentDistance(rp.Points[op + k], rp.Points[op + k + 1], rq.Points[oq + l], rq.Points[oq + l + 1]);
                        if (d < best)
                            (best, at) = (d, (op + k, oq + l));
                    }
                }
                if (best > tolerance + 0.05 * scale)
                    continue;
                // Refined on the curves: alternate projections from the nearest samples
                var x = rp.Points[at.K];
                double distance = best;
                for (int iteration = 0; iteration < 50; iteration++)
                {
                    var onQ = Nearest(rq.Curve, rq.Range, x);
                    var onP = Nearest(rp.Curve, rp.Range, onQ);
                    distance = onP.DistanceTo(onQ);
                    if (onP.DistanceTo(x) < 1e-12)
                        break;
                    x = onP;
                }
                if (Math.Min(distance, best) <= tolerance)
                {
                    var where = Nearest(rp.Curve, rp.Range, x);
                    var message = rp == rq
                        ? string.Create(CultureInfo.InvariantCulture, $"The patch's boundary crosses itself: edge {rp.Index + 1} comes within {Math.Min(distance, best):G3} mm of itself near {Formatting.Point(where)}.")
                        : string.Create(CultureInfo.InvariantCulture, $"The patch's boundary crosses itself: edges {rp.Index + 1} and {rq.Index + 1} come within {Math.Min(distance, best):G3} mm of each other near {Formatting.Point(where)}.");
                    throw Refusal(ModelingDiagnostics.PatchLoopCrosses, message,
                        [("distance", Math.Min(distance, best))], rp == rq ? [rp.Given] : [rp.Given, rq.Given]);
                }
            }
    }

    private static double SegmentDistance(Point3D p1, Point3D p2, Point3D q1, Point3D q2)
    {
        Vector3D d1 = p2 - p1, d2 = q2 - q1, r = p1 - q1;
        double a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r);
        double s, t;
        if (a <= 1e-30 && e <= 1e-30)
            return p1.DistanceTo(q1);
        if (a <= 1e-30)
            (s, t) = (0, Math.Clamp(f / e, 0, 1));
        else
        {
            double c = d1.Dot(r);
            if (e <= 1e-30)
                (s, t) = (Math.Clamp(-c / a, 0, 1), 0);
            else
            {
                double b = d1.Dot(d2), denominator = a * e - b * b;
                s = denominator > 1e-30 ? Math.Clamp((b * f - c * e) / denominator, 0, 1) : 0;
                t = (b * s + f) / e;
                if (t < 0)
                    (t, s) = (0, Math.Clamp(-c / a, 0, 1));
                else if (t > 1)
                    (t, s) = (1, Math.Clamp((b - c) / a, 0, 1));
            }
        }
        return (p1 + d1 * s).DistanceTo(q1 + d2 * t);
    }

    // ---- Distances to curves ----

    // The point of the curve within its range nearest to p
    private static Point3D Nearest(Curve3D curve, Interval range, Point3D p)
    {
        Point3D first = curve.Evaluate(range.Minimum), last = curve.Evaluate(range.Maximum);
        var best = first.DistanceTo(p) <= last.DistanceTo(p) ? first : last;
        double bestDistance = best.DistanceTo(p);
        foreach (var foot in curve.Project(p))
        {
            var t = foot.Parameter;
            if (curve.IsPeriodic && curve.Period > 0)
            {
                while (t < range.Minimum - 1e-12)
                    t += curve.Period;
                while (t > range.Maximum + 1e-12)
                    t -= curve.Period;
            }
            if (t < range.Minimum - 1e-12 || t > range.Maximum + 1e-12)
                continue;
            if (foot.Distance < bestDistance)
                (best, bestDistance) = (foot.Point, foot.Distance);
        }
        return best;
    }

    private static double Distance(Curve3D curve, Interval range, Point3D p) => Nearest(curve, range, p).DistanceTo(p);

    // ---- Tangency asked ----

    // Each face asked tangent to, matched to the loop's edges lying on it
    private static void MatchTangents(List<Run> loop, PatchOptions options)
    {
        foreach (var face in options.TangentTo)
        {
            var faceEdges = face.SubShapes<Edge>().Where(e => !e.IsDegenerate).ToList();
            bool touched = false;
            foreach (var run in loop)
            {
                PatchTangentMatch? match = null;
                Edge on = default;
                var same = faceEdges.FirstOrDefault(e => e.IsSame(run.Given));
                if (!same.IsDefault)
                    (match, on) = (PatchTangentMatch.Same, same);
                else
                    foreach (var e in faceEdges)
                        if (Coincident(run, e))
                        {
                            (match, on) = (PatchTangentMatch.Coincident, e);
                            break;
                        }
                if (match is null)
                    continue;
                if (run.Support is { } already && !already.IsSame(face))
                    throw Refusal(ModelingDiagnostics.PatchTangentFace, string.Create(CultureInfo.InvariantCulture,
                        $"Edge {run.Index + 1} of the patch's boundary lies on two of the faces it is asked tangent to, so it can't be tangent to both."),
                        [("edge", run.Index + 1)], run.Given, already, face);
                (run.Support, run.SupportEdge, run.Match) = (face, on, match);
                touched = true;
            }
            if (!touched)
                throw Refusal(ModelingDiagnostics.PatchTangentFace,
                    "A face the patch is asked tangent to holds none of its boundary's edges, nor an edge along one within 1e-6 mm.", [], face);
        }
    }

    // Whether the face's edge e lies along the run within 1e-6, both ways
    private static bool Coincident(Run run, Edge e)
    {
        if (!e.TryGetCurve(out var curve, out var range) || curve is null)
            return false;
        Point3D a = curve.Evaluate(range.Minimum), b = curve.Evaluate(range.Maximum);
        if (!((a.DistanceTo(run.Start) <= JoinTolerance && b.DistanceTo(run.End) <= JoinTolerance)
              || (a.DistanceTo(run.End) <= JoinTolerance && b.DistanceTo(run.Start) <= JoinTolerance)))
            return false;
        for (int k = 0; k <= 16; k++)
        {
            if (Distance(curve, range, run.At(k / 16.0)) > JoinTolerance)
                return false;
            if (Distance(run.Curve, run.Range, curve.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * k / 16)) > JoinTolerance)
                return false;
        }
        return true;
    }

    // A corner where two edges asked tangent meet, their faces' tangent planes differing: no surface is tangent to both there
    private static void CheckCorners(List<Run> loop, Angle tolerance)
    {
        int n = loop.Count;
        if (n < 2)
            return;
        var over = new List<(int Corner, Run A, Run B, double Angle)>();
        for (int i = 0; i < n; i++)
        {
            Run a = loop[i], b = loop[(i + 1) % n];
            if (a.Support is not { } fa || b.Support is not { } fb)
                continue;
            var corner = a.End;
            if (NormalNear(fa, a.SupportEdge, corner) is not { } na || NormalNear(fb, b.SupportEdge, corner) is not { } nb)
                continue;
            var angle = LineAngle(na, nb);
            if (angle > tolerance.Degrees)
                over.Add((i + 1, a, b, angle));
        }
        if (over.Count == 0)
            return;
        var first = over[0];
        string corners = string.Join(", ", over.Select(o => string.Create(CultureInfo.InvariantCulture, $"{Formatting.Point(o.A.End)} (edges {o.A.Index + 1} and {o.B.Index + 1}, {o.Angle:F2}°)")));
        throw Refusal(ModelingDiagnostics.PatchCornerOverconstrained, string.Create(CultureInfo.InvariantCulture,
            $"The patch can't be tangent to both faces at {(over.Count == 1 ? "the corner" : $"{over.Count} corners")} {corners}: the faces' tangent planes differ there, and a surface has one. Ask tangency along fewer edges, or round the corners."),
            [("angle", first.Angle), ("corner", first.Corner)], [.. over.SelectMany(o => new Shape[] { o.A.Given, o.B.Given }).Distinct(ShapeComparer.Same)]);
    }

    // The face's normal where its edge passes nearest to p (through the edge's curve on the face)
    private static Vector3D? NormalNear(Face face, Edge edge, Point3D p)
    {
        if (!edge.TryGetCurve(out var curve, out var range) || curve is null)
            return null;
        if (!edge.CurveOnFace(face).TryGetValue(out var onFace) || onFace is not { } pcurve)
            return null;
        if (!face.ToSurface().TryGetValue(out var surface))
            return null;
        var t = ParameterNear(curve, range, p);
        var t2 = pcurve.Range.Minimum + (t - range.Minimum) / (range.Maximum - range.Minimum) * (pcurve.Range.Maximum - pcurve.Range.Minimum);
        var uv = pcurve.Curve.Evaluate(t2);
        var d = surface.Derivatives(uv.X, uv.Y, 1);
        var normal = d.DerivativeU.Cross(d.DerivativeV);
        return normal.Magnitude > 1e-14 * Math.Max(1, d.DerivativeU.Magnitude * d.DerivativeV.Magnitude) ? normal.Normalized() : null;
    }

    private static double ParameterNear(Curve3D curve, Interval range, Point3D p)
    {
        double best = range.Minimum, bestDistance = curve.Evaluate(range.Minimum).DistanceTo(p);
        if (curve.Evaluate(range.Maximum).DistanceTo(p) < bestDistance)
            (best, bestDistance) = (range.Maximum, curve.Evaluate(range.Maximum).DistanceTo(p));
        foreach (var foot in curve.Project(p))
        {
            var t = foot.Parameter;
            if (curve.IsPeriodic && curve.Period > 0)
            {
                while (t < range.Minimum - 1e-12)
                    t += curve.Period;
                while (t > range.Maximum + 1e-12)
                    t -= curve.Period;
            }
            if (t >= range.Minimum - 1e-12 && t <= range.Maximum + 1e-12 && foot.Distance < bestDistance)
                (best, bestDistance) = (Math.Clamp(t, range.Minimum, range.Maximum), foot.Distance);
        }
        return best;
    }

    // The angle between two lines, 0 to 90°
    private static double LineAngle(Vector3D a, Vector3D b)
    {
        var degrees = a.AngleTo(b).Degrees;
        return Math.Min(degrees, 180 - degrees);
    }

    // ---- Building ----

    /// <summary>The patch: its face and its report. Failures are thrown as the layer's.</summary>
    internal static (Face Face, PatchReport Report) Build(Request request)
    {
        var options = request.Options;
        var loop = Ordered(request.Edges);
        MatchTangents(loop, options);
        Snapped(loop);
        var (area, points) = Polygon(loop);
        var box = (Min: new Point3D(points.Min(p => p.X), points.Min(p => p.Y), points.Min(p => p.Z)),
                   Max: new Point3D(points.Max(p => p.X), points.Max(p => p.Y), points.Max(p => p.Z)));
        double diagonal = box.Min.DistanceTo(box.Max);
        double tolerance = Math.Min(options.Tolerance, 1e-5 * diagonal);
        CheckArea(loop, points, area, tolerance);
        CheckCrossing(loop, tolerance);
        CheckCorners(loop, options.AngularTolerance);

        bool tangent = loop.Any(r => r.Support is not null);
        var sides = Sides(loop, options.AngularTolerance);

        // A plane, if the loop lies in one
        if (options.Points.IsEmpty && area.Magnitude > 0)
        {
            var normal = area.Normalized();
            var centre = new Point3D(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
            if (points.Max(p => Math.Abs((p - centre).Dot(normal))) <= Math.Min(tolerance, 1e-6)
                && ShapeFactory.FromEdgesInAnyOrder(loop.Select(r => r.Edge)).TryKeep(out var wire)
                && ShapeFactory.FromWire(wire, planarOnly: true).TryKeep(out var plane)
                && Measured(PatchConstruction.Plane, plane, loop, sides.Count, tolerance, options) is { } planar
                && (!tangent || planar.TangentAngle is { } a && a.Degrees <= options.AngularTolerance.Degrees))
                return Finished(planar, plane, loop, tolerance, options);
        }

        // A Coons patch, if there are two to four sides and nothing else is asked
        if (!tangent && options.Points.IsEmpty && sides.Count == 4)
        {
            var coons = Coons(sides);
            if (coons is { } face && !Folds(face) && Measured(PatchConstruction.Coons, face, loop, sides.Count, tolerance, options) is { } report
                && report.Deviation <= tolerance)
                return Finished(report, face, loop, tolerance, options);
        }

        return Plate(loop, sides.Count, tolerance, options, area, points);
    }

    // The loop's sides: runs of edges meeting within the angular tolerance, as the loop's indices of their first edges
    private static List<List<Run>> Sides(List<Run> loop, Angle tolerance)
    {
        int n = loop.Count;
        var corners = new List<int>();
        for (int i = 0; i < n; i++)
        {
            var turn = loop[i].DirectionAt(1).AngleTo(loop[(i + 1) % n].DirectionAt(0));
            if (turn.Degrees > tolerance.Degrees)
                corners.Add((i + 1) % n);
        }
        if (corners.Count == 0)
            return [loop];
        var sides = new List<List<Run>>();
        for (int c = 0; c < corners.Count; c++)
        {
            int from = corners[c], to = corners[(c + 1) % corners.Count];
            var side = new List<Run>();
            for (int i = from; ; i = (i + 1) % n)
            {
                if (side.Count > 0 && i == to)
                    break;
                side.Add(loop[i]);
                if (side.Count == n)
                    break;
            }
            sides.Add(side);
        }
        return sides;
    }

    // The kernel's Coons patch of the four sides. Null if it fails
    private static Face? Coons(List<List<Run>> sides)
    {
        var edges = new List<Edge>();
        foreach (var side in sides)
        {
            if (side.Count == 1)
            {
                edges.Add(side[0].Edge);
                continue;
            }
            var pieces = side.Select(r => (BoundedCurve3D)(r.Forward
                ? new TrimmedCurve3D(r.Curve, r.Range.Minimum, r.Range.Maximum)
                : (TrimmedCurve3D)new TrimmedCurve3D(r.Curve, r.Range.Minimum, r.Range.Maximum).Reversed()));
            if (!GeometryOperations.Join(pieces).TryGetValue(out var joined) || !ShapeFactory.FromCurve(joined).TryGetValue(out var edge))
                return null;
            edges.Add(edge);
        }
        return Surfaces.Coons(edges).TryKeep(out var made) ? made.Shape : null;
    }

    // Whether a Coons patch's surface folds: its normal turning more than 90° between neighbors, or vanishing, inside
    private static bool Folds(Face face)
    {
        if (!face.ToSurface().TryGetValue(out var surface))
            return true;
        var (u, v) = surface.Bounds;
        var normals = new Vector3D?[FoldGrid, FoldGrid];
        for (int i = 0; i < FoldGrid; i++)
            for (int j = 0; j < FoldGrid; j++)
            {
                double s = u.Minimum + (u.Maximum - u.Minimum) * i / (FoldGrid - 1), t = v.Minimum + (v.Maximum - v.Minimum) * j / (FoldGrid - 1);
                var d = surface.Derivatives(s, t, 1);
                var n = d.DerivativeU.Cross(d.DerivativeV);
                bool inside = i > 0 && j > 0 && i < FoldGrid - 1 && j < FoldGrid - 1;
                if (n.Magnitude <= 1e-12 * Math.Max(1e-300, d.DerivativeU.Magnitude * d.DerivativeV.Magnitude))
                {
                    if (inside)
                        return true;
                    continue;
                }
                normals[i, j] = n.Normalized();
            }
        for (int i = 0; i < FoldGrid; i++)
            for (int j = 0; j < FoldGrid; j++)
            {
                if (normals[i, j] is not { } n)
                    continue;
                if (i + 1 < FoldGrid && normals[i + 1, j] is { } nu && n.Dot(nu) < 0)
                    return true;
                if (j + 1 < FoldGrid && normals[i, j + 1] is { } nv && n.Dot(nv) < 0)
                    return true;
            }
        return false;
    }

    // The plate, through the ladder: coarse first, each rung finer, stopping at the first within the tolerance
    private static (Face, PatchReport) Plate(List<Run> loop, int sides, double tolerance, PatchOptions options, Vector3D area, List<Point3D> points)
    {
        var constraints = loop.Select(r => r.Support is { } face
            ? new FillConstraint(r.Match == PatchTangentMatch.Coincident ? r.SupportEdge : r.Edge, Continuity.G1) { AdjacentFace = face }
            : new FillConstraint(r.Edge)).ToList();
        (int Samples, int Degree, int Segments, int Iterations)[] rungs =
            [(15, 8, 9, 2), (30, 10, 20, 2), (60, options.MaxDegree, options.MaxSegments, 3)];
        // The plate starts from the loop's average plane: left to find its own start, the kernel fits a surface to the
        // boundary's points alone, whose inside nothing holds (decision 87005)
        Face? initial = null;
        if (area.Magnitude > 0)
        {
            var normal = area.Normalized();
            var centre = new Point3D(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
            var x = Math.Abs(normal.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
            x = (x - normal * x.Dot(normal)).Normalized();
            var y = normal.Cross(x);
            double half = points.Max(p => p.DistanceTo(centre)) * 1.5;
            Point3D Corner(double a, double b) => centre + x * (a * half) + y * (b * half);
            if (ShapeFactory.Polygon([Corner(-1, -1), Corner(1, -1), Corner(1, 1), Corner(-1, 1)], closed: true).TryGetValue(out var square)
                && ShapeFactory.FromWire(square, planarOnly: true).TryGetValue(out var plane))
                initial = plane;
        }
        var tried = new HashSet<(int, int, int, int)>();
        (PatchReport Report, Face Face, ImmutableArray<Diagnostic> Warnings)? best = null;
        ImmutableArray<Diagnostic> lastFailure = [];
        Diagnostic? notTangent = null;
        foreach (var (samples, degree, segments, iterations) in rungs)
        {
            var rung = (samples, Math.Min(degree, options.MaxDegree), Math.Min(segments, options.MaxSegments), iterations);
            if (!tried.Add(rung))
                continue;
            var fill = Surfaces.Fill(constraints, FillOptions.Default with
            {
                SamplesPerCurve = rung.samples,
                MaxDegree = rung.Item2,
                MaxSegments = rung.Item3,
                Iterations = rung.iterations,
                Tolerance3D = tolerance / 10,
                AngularTolerance = Angle.FromRadians(options.AngularTolerance.Radians / 10),
                Points = options.Points,
                InitialSurface = initial,
            });
            Face face;
            if (fill.TryGetValue(out var made))
                face = made.Shape;
            else
            {
                lastFailure = fill.Diagnostics;
                // The kernel's tangency check is at the plate's own angular tolerance, a tenth of the patch's: its face is
                // measured here against the patch's
                if (fill.Diagnostics.FirstOrDefault(d => d.IsError && d.Code == ConstructionDiagnostics.FillNotTangent) is not { } error
                    || !fill.TryGetInvalid(out var invalid))
                    continue;
                notTangent = error;
                face = invalid.Shape;
            }
            if (Measured(PatchConstruction.Plate, face, loop, sides, tolerance, options) is not { } report)
                continue;
            if (best is null || report.Deviation < best.Value.Report.Deviation)
                best = (report, face, [.. fill.Diagnostics.Where(d => !d.IsError)]);
            if (report.Deviation <= tolerance && (report.TangentAngle is null || report.TangentAngle.Value.Degrees <= options.AngularTolerance.Degrees)
                && report.PointDeviations.All(d => d <= tolerance))
                break;
        }
        if (best is not { } found)
        {
            if (notTangent is { } error)
            {
                // The kernel's figure: its edge is the constraint's, so the loop's
                var edge = error.TryGetValue("edge", out var e) ? (int)e : 1;
                var run = loop[Math.Clamp(edge - 1, 0, loop.Count - 1)];
                var angle = error.TryGetValue("angle", out var a) ? a : double.NaN;
                throw NotTangent(run, angle, options, error);
            }
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.PatchFailed,
                "The patch's plate surface couldn't be made through its boundary at any of its settings.").WithShapes([.. loop.Select(r => (Shape)r.Given)]), .. lastFailure]);
        }
        // The kernel's word that its plate is off its own tolerance is said here, as the patch's, with the patch's figure
        foreach (var warning in found.Warnings)
            if (!warning.IsError && warning.Code != ConstructionDiagnostics.FillInexact)
                WarningLog.Raise(warning);
        if (options.Points.IsEmpty && loop.All(r => r.Support is null) && area.Magnitude > 0)
            CheckStray(found.Face, loop, area.Normalized(), points, tolerance);
        return Finished(found.Report, found.Face, loop, tolerance, options);
    }

    // A plate held only by its boundary must stay within the loop's extent across its average plane (a quarter of it more
    // each side, and the tolerance): the kernel's plate has been seen to bulge out of a wavy loop by several times its waves
    // (lane PA, decision 87005), its boundary exact all the while
    private static void CheckStray(Face face, List<Run> loop, Vector3D normal, List<Point3D> points, double tolerance)
    {
        if (!face.ToSurface().TryGetValue(out var surface))
            return;
        var origin = points[0];
        double low = points.Min(p => (p - origin).Dot(normal)), high = points.Max(p => (p - origin).Dot(normal));
        double margin = 0.25 * (high - low) + tolerance;
        // The face's boundary in its parameters, as segments, for the points inside it
        var segments = new List<(Point2D A, Point2D B)>();
        foreach (var edge in face.SubShapes<Edge>())
        {
            if (!edge.CurveOnFace(face).TryGetValue(out var onFace) || onFace is not { } pcurve)
                return;
            var r = pcurve.Range;
            var previous = pcurve.Curve.Evaluate(r.Minimum);
            for (int k = 1; k <= Samples; k++)
            {
                var next = pcurve.Curve.Evaluate(r.Minimum + (r.Maximum - r.Minimum) * k / Samples);
                segments.Add((previous, next));
                previous = next;
            }
        }
        double uMin = segments.Min(x => Math.Min(x.A.X, x.B.X)), uMax = segments.Max(x => Math.Max(x.A.X, x.B.X));
        double vMin = segments.Min(x => Math.Min(x.A.Y, x.B.Y)), vMax = segments.Max(x => Math.Max(x.A.Y, x.B.Y));
        double worst = 0;
        Point3D at = origin;
        const int grid = 24;
        for (int i = 1; i < grid; i++)
            for (int j = 1; j < grid; j++)
            {
                double u = uMin + (uMax - uMin) * i / grid, v = vMin + (vMax - vMin) * j / grid;
                bool inside = false;
                foreach (var (a, b) in segments)
                    if ((a.Y > v) != (b.Y > v) && u < a.X + (v - a.Y) / (b.Y - a.Y) * (b.X - a.X))
                        inside = !inside;
                if (!inside)
                    continue;
                var p = surface.Evaluate(u, v);
                var h = (p - origin).Dot(normal);
                var outside = Math.Max(low - h, h - high);
                if (outside > worst)
                    (worst, at) = (outside, p);
            }
        if (worst > margin)
            throw Refusal(ModelingDiagnostics.PatchStrays, string.Create(CultureInfo.InvariantCulture,
                $"The patch's plate surface strays from its loop: at {Formatting.Point(at)} it is {worst:G3} mm beyond the loop's extent across its plane ({high - low:G3} mm), more than {margin:G3}. Its boundary is on the loop, but its inside isn't a surface the loop bounds. Patch it in parts, or give it points or faces to follow."),
                [("distance", worst), ("extent", high - low)], [.. loop.Select(r => (Shape)r.Given)]);
    }

    private static ModelingException NotTangent(Run run, double angle, PatchOptions options, Diagnostic? kernel = null)
    {
        var error = Diagnostic.Error(ModelingDiagnostics.PatchNotTangent, string.Create(CultureInfo.InvariantCulture,
                $"The patch meets the face it is asked tangent to along edge {run.Index + 1} at up to {angle:G3}°, more than its angular tolerance of {options.AngularTolerance.Degrees:G3}°. A plate surface lies over its average plane, so it can't turn square to it (a cylinder's side, a box's walls)."))
            .WithShapes(run.Support is { } face ? (Shape[])[run.Given, face] : (Shape[])[run.Given]);
        if (double.IsFinite(angle))
            error = error.WithValue("angle", angle);
        error = error.WithValue("tolerance", options.AngularTolerance.Degrees).WithValue("edge", run.Index + 1);
        return Failures.Failed(kernel is null ? [error] : [error, kernel]);
    }

    // The patch accepted: within the tolerance and tangent as asked, or refused with the figure; a raise said
    private static (Face, PatchReport) Finished(PatchReport report, Face face, List<Run> loop, double tolerance, PatchOptions options)
    {
        if (report.TangentAngle is { } angle && angle.Degrees > options.AngularTolerance.Degrees)
        {
            var worst = report.Edges.Select((e, i) => (e, i)).Where(x => x.e.Angle is not null).MaxBy(x => x.e.Angle!.Value.Degrees);
            throw NotTangent(loop.First(r => r.Index == worst.i), angle.Degrees, options);
        }
        var largest = report.Edges.Select((e, i) => (e, i)).MaxBy(x => x.e.Deviation);
        if (largest.e.Deviation > tolerance)
            throw Refusal(ModelingDiagnostics.PatchInexact, string.Create(CultureInfo.InvariantCulture,
                $"The patch's {Name(report.Construction)} is {largest.e.Deviation:G3} mm off edge {largest.i + 1} of its boundary at its finest, more than its tolerance of {tolerance:G3} mm."),
                [("deviation", largest.e.Deviation), ("tolerance", tolerance), ("edge", largest.i + 1)], largest.e.Boundary);
        for (int k = 0; k < report.PointDeviations.Length; k++)
            if (report.PointDeviations[k] > tolerance)
                throw Refusal(ModelingDiagnostics.PatchInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The patch passes {report.PointDeviations[k]:G3} mm from point {k + 1} asked, more than its tolerance of {tolerance:G3} mm."),
                    [("deviation", report.PointDeviations[k]), ("tolerance", tolerance), ("point", k + 1)]);
        double own = Math.Max(1e-7, loop.Max(r => r.Given.Tolerance));
        if (largest.e.Deviation > own)
        {
            var warning = Diagnostic.Warning(ModelingDiagnostics.PatchToleranceRaised, string.Create(CultureInfo.InvariantCulture,
                    $"The patch's {Name(report.Construction)} is {largest.e.Deviation:G3} mm off edge {largest.i + 1} of its boundary, within its tolerance of {tolerance:G3} mm but more than the edge's own {own:G3}: its edges carry the larger tolerance, and so does everything made from them."))
                .WithValue("largest", largest.e.Deviation).WithValue("tolerance", tolerance).WithValue("edge", largest.i + 1)
                .WithShapes([largest.e.Boundary]);
            WarningLog.Raise(warning);
        }
        return (face, report);
    }

    private static string Name(PatchConstruction construction) => construction switch
    {
        PatchConstruction.Plane => "plane",
        PatchConstruction.Coons => "Coons patch",
        _ => "plate surface",
    };

    // ---- Measuring ----

    // The patch measured against the loop: each edge's deviation both ways, and the angle to each face asked tangent
    private static PatchReport? Measured(PatchConstruction construction, Face face, List<Run> loop, int sides, double tolerance, PatchOptions options)
    {
        if (!face.ToSurface().TryGetValue(out var surface))
            return null;
        // The patch's edges, each with its 3D curve and the surface's points along its curve on the face
        var patchEdges = new List<(Edge Edge, Curve3D Curve, Interval Range, Curve2D OnFace, Interval OnRange)>();
        foreach (var edge in face.SubShapes<Edge>())
        {
            if (edge.IsDegenerate || !edge.TryGetCurve(out var curve, out var range) || curve is null)
                continue;
            if (!edge.CurveOnFace(face).TryGetValue(out var onFace) || onFace is not { } pcurve)
                return null;
            patchEdges.Add((edge, curve, range, pcurve.Curve, pcurve.Range));
        }
        if (patchEdges.Count == 0)
            return null;
        // Each run's patch edge: the one nearest its middle
        var owner = new int[loop.Count];
        for (int i = 0; i < loop.Count; i++)
        {
            var middle = loop[i].At(0.5);
            owner[i] = Enumerable.Range(0, patchEdges.Count).MinBy(k => Distance(patchEdges[k].Curve, patchEdges[k].Range, middle));
        }
        // The surface's points along each patch edge, to the nearest of the runs it runs along
        var faceSide = new double[patchEdges.Count];
        for (int k = 0; k < patchEdges.Count; k++)
        {
            var runs = Enumerable.Range(0, loop.Count).Where(i => owner[i] == k).Select(i => loop[i]).ToList();
            if (runs.Count == 0)
            {
                faceSide[k] = double.PositiveInfinity;   // an edge of the patch along nothing given
                continue;
            }
            var (_, _, _, onFace, onRange) = patchEdges[k];
            double largest = 0;
            for (int s = 0; s <= Samples; s++)
            {
                var uv = onFace.Evaluate(onRange.Minimum + (onRange.Maximum - onRange.Minimum) * s / Samples);
                var p = surface.Evaluate(uv.X, uv.Y);
                largest = Math.Max(largest, runs.Min(r => Distance(r.Curve, r.Range, p)));
            }
            faceSide[k] = largest;
        }
        var reports = new PatchEdgeReport[loop.Count];
        double? largestAngle = null;
        foreach (var run in loop)
        {
            var (edge, curve, range, onFace, onRange) = patchEdges[owner[loop.IndexOf(run)]];
            double deviation = Math.Max(run.Moved, faceSide[owner[loop.IndexOf(run)]]);
            foreach (var p in run.Points)
                deviation = Math.Max(deviation, Distance(curve, range, p));
            Angle? angle = null;
            if (run.Support is { } support)
            {
                double worst = 0;
                for (int s = 0; s <= 16; s++)
                {
                    var p = run.At(s / 16.0);
                    var t = ParameterNear(curve, range, p);
                    var uv = onFace.Evaluate(onRange.Minimum + (t - range.Minimum) / (range.Maximum - range.Minimum) * (onRange.Maximum - onRange.Minimum));
                    var d = surface.Derivatives(uv.X, uv.Y, 1);
                    var normal = d.DerivativeU.Cross(d.DerivativeV);
                    if (normal.Magnitude <= 1e-14 * Math.Max(1, d.DerivativeU.Magnitude * d.DerivativeV.Magnitude))
                        continue;
                    if (NormalNear(support, run.SupportEdge, p) is { } other)
                        worst = Math.Max(worst, LineAngle(normal.Normalized(), other));
                }
                angle = Angle.FromDegrees(worst);
                largestAngle = Math.Max(largestAngle ?? 0, worst);
            }
            reports[run.Index] = new PatchEdgeReport(run.Given, edge, deviation, run.Support, run.Match, angle);
        }
        var pointDeviations = options.Points.Select(p => face.TryGetSurface(out var s) && s is not null
            ? s.Project(p).Select(f => f.Distance).DefaultIfEmpty(double.PositiveInfinity).Min()
            : double.PositiveInfinity).ToImmutableArray();
        return new PatchReport(construction, sides, tolerance, reports.Max(r => r.Deviation), largestAngle is { } a ? Angle.FromDegrees(a) : null,
                               [.. reports], pointDeviations);
    }

    private static ModelingException Refusal(DiagnosticCode code, string message, (string Name, double Value)[] values, params ReadOnlySpan<Shape> shapes)
    {
        var error = Diagnostic.Error(code, message);
        foreach (var (name, value) in values)
            if (double.IsFinite(value))
                error = error.WithValue(name, value);
        if (!shapes.IsEmpty)
            error = error.WithShapes(shapes);
        return Failures.Failed([error]);
    }
}
