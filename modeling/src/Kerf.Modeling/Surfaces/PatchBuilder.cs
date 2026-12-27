using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;
using Kerf.Healing;
using Kerf.Measurement;
using static Kerf.Modeling.DenseMeasure;

namespace Kerf.Modeling;

/// <summary>
/// <see cref="Patch"/>'s work (decisions 3313 to 3316 and 3318 to 3323): the loop ordered and checked, the surface
/// chosen and built, and measured against the loop through the kernel's public geometry alone.
/// </summary>
internal static partial class PatchBuilder
{
    // Ends closer than a tenth of the applied tolerance meet (decision 3319); gaps over SnapAbove are closed by moving the
    // ends to meet
    private const double JoinFraction = 0.1;
    private const double SnapAbove = 1e-9;
    // An edge asked tangent is matched to a face's edge lying along it within this, or the join tolerance if less
    private const double MatchTolerance = 1e-6;
    // Samples along each edge for the loop's checks
    private const int Samples = 64;
    // A Coons patch's surface is checked for folds on this grid
    private const int FoldGrid = 33;
    // The plate's inside is compared and checked for folds on this grid of its parameters, the points inside the face kept
    private const int InsideGrid = 24;
    // A corner turning back by this much or more is a cusp: the loop runs back along itself
    private const double CuspDegrees = 179.9;
    // The second plate's samples per curve, against the first's (decision 3320)
    private const double ResampleFactor = 1.5;
    // The response check bends the boundary by this fraction of the loop's diagonal (decision 3321)
    internal const double SettledFraction = 1e-3;
    // A tangent plate built again from another sampling may move inside by this fraction of the patch's tolerance
    // (decision 3322)
    internal const double SettledTolerance = 0.5;
    // A plate whose inside moves more than this many times as far as its boundary is bent is refused (decisions 3321,
    // 3322)
    internal const double ResponseLimit = 2.5;
    // The degree of the finer approximation a plate's face is checked against inside (decision 3322)
    private const int ReferenceDegree = 14;
    // The ladder stops once a rung past the first is this many times the tolerance off: no finer rung has been seen to
    // close such a gap, and each costs more than the last (review 2, S1)
    private const double HopelessFactor = 100;
    // The tolerance a refused plate is said to do for, times how far it was off its boundary. The ladder stops at a coarser
    // plate for a looser tolerance, so one just over that distance often isn't met (decision 84305)
    private const double LooserFactor = 3;
    // That tolerance is said only up to this share of the loop's size: past it, it would do for no part
    private const double LooserMost = 0.01;

    /// <summary>What was asked, checked on its own.</summary>
    internal sealed record Request(ImmutableArray<Edge> Edges, PatchOptions Options)
    {
        /// <summary>Curves inside the loop to pass through (a network's, decision 3522), or null: then the variational fill
        /// or nothing.</summary>
        public FillThrough? Through { get; init; }

        /// <summary>The shapes given for the boundary, as given: objects whose classes the patch takes in, kernel shapes
        /// that carry none (decision 3430).</summary>
        public ImmutableArray<IShape> Given { get; init; } = [];
    }

    /// <summary>The edges given and the options, checked as a caller could check them, without geometry.</summary>
    internal static Request Given(IEnumerable<IShape> boundary, PatchOptions options)
    {
        LayerArgumentNullException.ThrowIfNull(boundary);
        LayerArgumentNullException.ThrowIfNull(options);
        var edges = ImmutableArray.CreateBuilder<Edge>();
        var given = ImmutableArray.CreateBuilder<IShape>();
        foreach (var item in boundary)
        {
            if (item is null)
                throw new LayerArgumentException("A shape given to a patch's boundary is null.", nameof(boundary));
            given.Add(item);
            var shape = item.AsShape();
            if (shape.IsDefault)
                continue;
            if (shape.Type is not (ShapeKind.Edge or ShapeKind.Wire or ShapeKind.Compound))
                throw new LayerArgumentException($"A patch's boundary is edges, wires or curves, not a {TopoUtil.KindName(shape)}.", nameof(boundary));
            if (shape.Type == ShapeKind.Compound && shape.SubShapes<Face>().Any())
                throw new LayerArgumentException("A patch's boundary is edges, wires or curves, not faces: give a face's edges or outer wire.", nameof(boundary));
            foreach (var edge in shape.SubShapes<Edge>())
                if (!edge.IsDegenerate)
                    edges.Add(edge);
        }
        if (edges.Count == 0)
            throw new LayerArgumentException("A patch needs the edges of a closed loop, and none were given.", nameof(boundary));
        if (options.Tolerance is { } asked && (!(asked > 0) || !double.IsFinite(asked)))
            throw new LayerArgumentException($"A patch's tolerance must be positive and finite, not {options.Tolerance}.", nameof(options));
        if (!(options.AngularTolerance.Radians > 0) || !double.IsFinite(options.AngularTolerance.Radians))
            throw new LayerArgumentException("A patch's angular tolerance must be positive and finite.", nameof(options));
        if (!(options.CurvatureTolerance > 0) || !double.IsFinite(options.CurvatureTolerance))
            throw new LayerArgumentException($"A patch's curvature tolerance must be positive and finite, not {options.CurvatureTolerance}.", nameof(options));
        if (options.MaxDegree < 3)
            throw new LayerArgumentException($"A patch's highest degree must be at least 3, not {options.MaxDegree}.", nameof(options));
        if (options.MaxSegments < 1)
            throw new LayerArgumentException($"A patch's most segments must be at least 1, not {options.MaxSegments}.", nameof(options));
        if (options.TangentTo.IsDefault || options.CurvatureTo.IsDefault || options.Points.IsDefault)
            throw new LayerArgumentException("A patch's TangentTo, CurvatureTo and Points must be arrays, empty for none.", nameof(options));
        if (options.TangentTo.Any(f => f.IsDefault))
            throw new LayerArgumentException("A face given to a patch's TangentTo is null.", nameof(options));
        if (options.CurvatureTo.Any(f => f.IsDefault))
            throw new LayerArgumentException("A face given to a patch's CurvatureTo is null.", nameof(options));
        if (options.Points.Any(p => !double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z)))
            throw new LayerArgumentException("A point given to a patch's Points isn't finite.", nameof(options));
        return new Request(edges.ToImmutable(), options) { Given = given.ToImmutable() };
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
        public Face? Support { get; set; }               // the face it is asked tangent (or curvature continuous) to
        public bool Curved { get; set; }                 // asked curvature continuous to it (G2), not only tangent
        public Edge SupportEdge { get; set; }            // that face's edge along it
        public bool Part { get; set; }                   // it lies along a part of that edge only
        public bool Beside { get; set; }                 // and another edge is matched to that face whole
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

        // The curve's parameters from s0 to s1 of the way along it, as an interval
        public Interval RangeOf(double s0, double s1)
        {
            double a = ParameterAt(s0), b = ParameterAt(s1);
            return new Interval(Math.Min(a, b), Math.Max(a, b));
        }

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

    // The tolerance applied, T = the one given, or by default the patch rule's (decision 3703: max(1e-6, 1e-5 x the loop's diagonal, the numeric floor),
    // no ceiling), and the join tolerance, a tenth of it; the diagonal from the edges' points
    private static (AppliedTolerance Tolerance, double Join, double Diagonal) Tolerances(ImmutableArray<Edge> edges, PatchOptions options)
    {
        double minX = double.MaxValue, minY = double.MaxValue, minZ = double.MaxValue;
        double maxX = double.MinValue, maxY = double.MinValue, maxZ = double.MinValue;
        foreach (var edge in edges)
        {
            if (!edge.TryGetCurve(out var curve, out var range) || curve is null)
                continue;
            for (int k = 0; k <= 16; k++)
            {
                var p = curve.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * k / 16);
                (minX, minY, minZ) = (Math.Min(minX, p.X), Math.Min(minY, p.Y), Math.Min(minZ, p.Z));
                (maxX, maxY, maxZ) = (Math.Max(maxX, p.X), Math.Max(maxY, p.Y), Math.Max(maxZ, p.Z));
            }
        }
        double diagonal = minX > maxX ? 0 : new Point3D(minX, minY, minZ).DistanceTo(new Point3D(maxX, maxY, maxZ));
        double extent = minX > maxX ? 0 : new[] { minX, minY, minZ, maxX, maxY, maxZ }.Max(Math.Abs);
        // Said once the patch states its deviation (decision 3725)
        var tolerance = ToleranceSizes.Applied(options.Tolerance, ModelingTolerances.Current.Patch, "patch", diagonal, double.PositiveInfinity, extent, state: false, judged: true);
        return (tolerance, JoinFraction * tolerance.Value, diagonal);
    }

    // The edges chained into one closed loop, in order, each run the loop's way
    private static List<Run> Ordered(ImmutableArray<Edge> edges, double join)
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
                if (first.DistanceTo(end) <= join)
                    meeting.Add((run, true));
                else if (last.DistanceTo(end) <= join)
                    meeting.Add((run, false));
            }
            bool closes = end.DistanceTo(start) <= join;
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
                        $"The patch's boundary doesn't close: an edge ends at {Formatting.Point(end)}, {gap:G3} mm from the nearest other end, more than the {join:G3} mm at which ends meet (a tenth of the patch's tolerance). A patch spans one closed loop."),
                        [("gap", gap), ("tolerance", join)], given);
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
        for (int i = 0; i < n; i++)
        {
            var run = loop[i];
            var (from, to) = (starts[i], ends[i]);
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
    private static void CheckArea(List<Run> loop, List<Point3D> points, Vector3D area, double tolerance, double join)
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
        CheckCrossing(loop, join, join);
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

    // How far from the vertex at one end of the run (its start, or its end) the run stays inside the cone of half-angle
    // `half` about `direction`, the way it leaves the vertex: the fraction of the run, checked at four times the loop's samples
    private static double ConeSpan(Run run, Point3D vertex, Vector3D direction, double half, bool atEnd)
    {
        const int steps = 4 * Samples;
        double span = 0;
        for (int k = 1; k <= steps; k++)
        {
            double f = (double)k / steps;
            var chord = run.At(atEnd ? 1 - f : f) - vertex;
            if (chord.Magnitude > 1e-300 && chord.AngleTo(direction).Radians >= half)
                break;
            span = f;
        }
        return span;
    }

    // The loop refused if it crosses or touches itself, or turns back at a corner (decision 3319). The loop is compared
    // with itself segment by segment, its samples' chords, and each pair near enough refined on the curves within the two
    // segments' own parameters. Two kinds of pair are left out, as they can't cross:
    // - at each vertex, the two edges as far as each stays within a cone about the way it leaves the vertex, the cones'
    //   half-angle 0.45 of the angle between the two ways: two such cones share only their apex, so the edges meet there
    //   alone (a point in both would be within half the angle of both ways, so they would be less than the angle apart);
    // - two pieces of one edge less than four tolerances apart along it: a curve whose points that close along it come
    //   within the tolerance has turned through more than 280° inside four tolerances, a loop no larger than its tolerance.
    private static void CheckCrossing(List<Run> loop, double tolerance, double join)
    {
        int n = loop.Count;
        if (n == 1 && loop[0].Start.DistanceTo(loop[0].End) > join)
            return;
        var startSpan = new double[n];
        var endSpan = new double[n];
        for (int i = 0; i < n; i++)
        {
            int j = (i + 1) % n;
            var turn = loop[i].DirectionAt(1).AngleTo(loop[j].DirectionAt(0)).Degrees;
            if (turn >= CuspDegrees)
                throw Refusal(ModelingDiagnostics.PatchLoopCrosses, string.Create(CultureInfo.InvariantCulture,
                    $"The patch's boundary turns back on itself at {Formatting.Point(loop[i].End)}, where edge {loop[i].Index + 1} meets edge {loop[j].Index + 1} ({turn:F2}°): it runs back along itself there."),
                    [("distance", 0)], loop[i].Given, loop[j].Given);
            var vertex = loop[i].End;
            Vector3D back = loop[i].DirectionAt(1).Reversed(), on = loop[j].DirectionAt(0);
            double half = 0.45 * back.AngleTo(on).Radians;
            endSpan[i] = ConeSpan(loop[i], vertex, back, half, atEnd: true);
            startSpan[j] = ConeSpan(loop[j], vertex, on, half, atEnd: false);
        }
        // Each run's segments, their chords' sag (the curve's middle from the chord's), and the length along the loop
        int count = n * Samples;
        var sag = new double[count];
        var along = new double[count + 1];
        for (int g = 0; g < count; g++)
        {
            var run = loop[g / Samples];
            int k = g % Samples;
            Point3D a = run.Points[k], b = run.Points[k + 1];
            var middle = run.At((k + 0.5) / Samples);
            sag[g] = middle.DistanceTo(new Point3D((a.X + b.X) / 2, (a.Y + b.Y) / 2, (a.Z + b.Z) / 2));
            along[g + 1] = along[g] + a.DistanceTo(b);
        }
        for (int g1 = 0; g1 < count; g1++)
        {
            int r1 = g1 / Samples, k1 = g1 % Samples;
            Run run1 = loop[r1];
            Point3D a1 = run1.Points[k1], b1 = run1.Points[k1 + 1];
            for (int g2 = g1 + 1; g2 < count; g2++)
            {
                if (g2 == g1 + 1 || (g1 == 0 && g2 == count - 1))
                    continue;   // segments next to one another
                int r2 = g2 / Samples, k2 = g2 % Samples;
                Run run2 = loop[r2];
                if (InCones(r1, k1, r2, k2) || InCones(r2, k2, r1, k1))
                    continue;
                if (r1 == r2)
                {
                    double apart = along[g2] - along[g1 + 1];
                    if (n == 1)
                        apart = Math.Min(apart, along[count] - along[g2 + 1] + along[g1]);
                    if (apart < 4 * tolerance)
                        continue;
                }
                Point3D a2 = run2.Points[k2], b2 = run2.Points[k2 + 1];
                var d = SegmentDistance(a1, b1, a2, b2);
                if (d > tolerance + sag[g1] + sag[g2] + 1e-12)
                    continue;
                // Refined on the curves within the two segments: alternate projections, from the first's middle
                var range1 = run1.RangeOf((double)k1 / Samples, (double)(k1 + 1) / Samples);
                var range2 = run2.RangeOf((double)k2 / Samples, (double)(k2 + 1) / Samples);
                var x = run1.At((k1 + 0.5) / Samples);
                double distance = double.MaxValue;
                for (int iteration = 0; iteration < 50; iteration++)
                {
                    var onQ = Nearest(run2.Curve, range2, x);
                    var onP = Nearest(run1.Curve, range1, onQ);
                    distance = onP.DistanceTo(onQ);
                    if (onP.DistanceTo(x) < 1e-12)
                        break;
                    x = onP;
                }
                if (distance > tolerance)
                    continue;
                var message = r1 == r2
                    ? string.Create(CultureInfo.InvariantCulture, $"The patch's boundary crosses itself: edge {run1.Index + 1} comes within {distance:G3} mm of itself near {Formatting.Point(x)}.")
                    : string.Create(CultureInfo.InvariantCulture, $"The patch's boundary crosses itself: edges {run1.Index + 1} and {run2.Index + 1} come within {distance:G3} mm of each other near {Formatting.Point(x)}.");
                throw Refusal(ModelingDiagnostics.PatchLoopCrosses, message, [("distance", distance)], r1 == r2 ? [run1.Given] : [run1.Given, run2.Given]);
            }
        }

        // Whether segment k of run r lies within its start's cone and segment l of run p (the run before it) within its end's
        bool InCones(int r, int k, int p, int l) =>
            p == (r + n - 1) % n && k + 1 <= startSpan[r] * Samples + 1e-9 && l >= (1 - endSpan[p]) * Samples - 1e-9;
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
            var polished = Polished(curve, range, p, Math.Clamp(t, range.Minimum, range.Maximum));
            var distance = Math.Min(foot.Distance, polished.DistanceTo(p));
            if (distance < bestDistance)
                (best, bestDistance) = (polished.DistanceTo(p) <= foot.Distance ? polished : foot.Point, distance);
        }
        return best;
    }

    // The foot of p on the curve polished by Newton's steps from t, within the range: the kernel's projection stops within
    // its own tolerance, near 1e-7, which the measures look past (decision 3318)
    private static Point3D Polished(Curve3D curve, Interval range, Point3D p, double t)
    {
        var q = curve.Evaluate(t);
        for (int iteration = 0; iteration < 6; iteration++)
        {
            var d1 = curve.Derivative(t, 1);
            var d2 = curve.Derivative(t, 2);
            var r = q - p;
            double f = r.Dot(d1), df = d1.Dot(d1) + r.Dot(d2);
            if (!(Math.Abs(df) > 1e-300))
                break;
            double next = Math.Clamp(t - f / df, range.Minimum, range.Maximum);
            var moved = curve.Evaluate(next);
            if (moved.DistanceTo(p) > q.DistanceTo(p))
                break;
            (t, q) = (next, moved);
            if (Math.Abs(f / df) < 1e-15 * (1 + Math.Abs(t)))
                break;
        }
        return q;
    }

    private static double Distance(Curve3D curve, Interval range, Point3D p) => Nearest(curve, range, p).DistanceTo(p);

    // ---- Tangency asked ----

    // Each face asked tangent or curvature continuous to, matched to the loop's edges lying on it. A face in both lists is
    // one face, asked curvature continuous (which is tangent too). `beside`: an edge along part of a face's edge is held to
    // the face though another of the loop's edges is one of the face's whole; else, as for a network surface's fill, it is
    // passed over (decision 84303)
    private static void MatchTangents(List<Run> loop, PatchOptions options, double match, bool beside)
    {
        var faces = new List<(Face Face, bool Curved)>();
        foreach (var face in options.TangentTo.Concat(options.CurvatureTo))
        {
            bool curved = options.CurvatureTo.Any(f => f.IsSame(face));
            if (!faces.Any(x => x.Face.IsSame(face)))
                faces.Add((face, curved));
        }
        foreach (var (face, curved) in faces)
        {
            var faceEdges = face.SubShapes<Edge>().Where(e => !e.IsDegenerate).ToList();
            bool touched = false;
            // Each run with the face's edge it is, or lies on from end to end
            var matches = loop.Select(run =>
            {
                var same = faceEdges.FirstOrDefault(e => e.IsSame(run.Given));
                if (!same.IsDefault)
                    return ((PatchTangentMatch?)PatchTangentMatch.Same, same);
                var on = faceEdges.FirstOrDefault(e => Coincident(run, e, match));
                return on.IsDefault ? (null, on) : (PatchTangentMatch.Coincident, on);
            }).ToList();
            // Then those along part of one of its edges (a trimmed edge of it, decision 84303): where no run is matched whole,
            // else only where `beside` says so
            bool alone = matches.All(m => m.Item1 is null), parts = beside || alone;
            foreach (var (run, (matched, matchedEdge)) in loop.Zip(matches))
            {
                var (how, on) = (matched, matchedEdge);
                bool part = false;
                if (how is null && parts && faceEdges.FirstOrDefault(e => Along(run, e, match)) is { IsDefault: false } whole)
                    (how, on, part) = (PatchTangentMatch.Coincident, whole, true);
                if (how is null)
                    continue;
                if (run.Support is { } already && !already.IsSame(face))
                    throw Refusal(ModelingDiagnostics.PatchTangentFace, string.Create(CultureInfo.InvariantCulture,
                        $"Edge {run.Index + 1} of the patch's boundary lies on two of the faces it is asked tangent or curvature continuous to, so it can't be tangent to both."),
                        [("edge", run.Index + 1)], run.Given, already, face);
                (run.Support, run.SupportEdge, run.Match, run.Curved, run.Part) = (face, on, how, curved, part);
                run.Beside = part && !alone;
                touched = true;
            }
            if (!touched)
                throw Refusal(ModelingDiagnostics.PatchTangentFace, string.Create(CultureInfo.InvariantCulture,
                    $"A face the patch is asked {(curved ? "curvature continuous" : "tangent")} to holds none of its boundary's edges, nor an edge along one or part of one within {match:G3} mm."), [], face);
        }
    }

    // Whether the face's edge e lies along the run within `match`, both ways
    private static bool Coincident(Run run, Edge e, double match)
    {
        if (!e.TryGetCurve(out var curve, out var range) || curve is null)
            return false;
        Point3D a = curve.Evaluate(range.Minimum), b = curve.Evaluate(range.Maximum);
        if (!((a.DistanceTo(run.Start) <= match && b.DistanceTo(run.End) <= match)
              || (a.DistanceTo(run.End) <= match && b.DistanceTo(run.Start) <= match)))
            return false;
        for (int k = 0; k <= 16; k++)
        {
            if (Distance(curve, range, run.At(k / 16.0)) > match)
                return false;
            if (Distance(run.Curve, run.Range, curve.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * k / 16)) > match)
                return false;
        }
        return true;
    }

    // Whether the run lies along the face's edge e, or part of it, within `match`
    private static bool Along(Run run, Edge e, double match)
    {
        if (!e.TryGetCurve(out var curve, out var range) || curve is null)
            return false;
        // The ends and middle first: most edges are far off
        foreach (int k in (ReadOnlySpan<int>)[0, 16, 8])
            if (Distance(curve, range, run.At(k / 16.0)) > match)
                return false;
        for (int k = 1; k < 16; k++)
            if (Distance(curve, range, run.At(k / 16.0)) > match)
                return false;
        return true;
    }

    // The edge a plate is held to along a run asked tangent: the face's own edge along it, or the part of it the run covers,
    // with that edge's curve on the face; the run's own edge if the part can't be made
    private static Edge OnSupport(Run run)
    {
        if (run.Match != PatchTangentMatch.Coincident)
            return run.Edge;
        if (!run.Part)
            return run.SupportEdge;
        if (run.Support is not { } placed)
            return run.Edge;
        // Made where the face was before it was placed, as its edge's curve on the surface is held there, then placed with it
        var back = placed.Placement.Inverted();
        var face = (Face)placed.Moved(back);
        var whole = (Edge)run.SupportEdge.Moved(back);
        if (whole.TryGetCurve(out var curve, out var range) && curve is not null
            && whole.CurveOnFace(face).TryGetValue(out var onFace) && onFace is { } pcurve
            && face.TryGetSurface(out var surface) && surface is not null)
        {
            var toFace = back.Transform;
            double At(double s) => ParameterNear(curve, range, run.At(s).Transformed(toFace));
            double a = At(0), b = At(1), middle = At(0.5);
            var part = new Interval(Math.Min(a, b), Math.Max(a, b));
            // Across the ends of a closed edge: on past the last parameter
            if (!part.Contains(middle, 0) && curve.IsPeriodic)
                part = new Interval(part.Maximum, part.Minimum + curve.Period);
            if (ShapeFactory.FromCurves(curve, part, ShapeFactory.VertexAt(curve.Evaluate(part.Minimum)), ShapeFactory.VertexAt(curve.Evaluate(part.Maximum)),
                    [(pcurve.Curve, surface)], Math.Max(whole.Tolerance, 1e-7)).TryGetValue(out var edge))
                return (Edge)edge.Moved(placed.Placement);
        }
        throw Refusal(ModelingDiagnostics.PatchTangentFace, string.Create(CultureInfo.InvariantCulture,
            $"Edge {run.Index + 1} of the patch's boundary lies along part of an edge of the face it is asked tangent to, and that part couldn't be made on the face's surface for the plate to be held to. Divide the face's edge at the patch's corners, or give the face's own edge."),
            [("edge", run.Index + 1)], run.Given, placed);
    }

    // A corner no surface can be tangent at as asked (decision 3327, the reason value): reason 1, two edges asked tangent
    // meet there and their faces' tangent planes differ; reason 2, an edge asked tangent meets one that isn't, and that
    // edge leaves the face's tangent plane there, so a surface along both edges can't be tangent to the face
    private static void CheckCorners(List<Run> loop, PatchOptions options, double size)
    {
        var tolerance = options.AngularTolerance;
        int n = loop.Count;
        if (n < 2)
            return;
        var over = OverCorners(loop, tolerance);
        if (over.Count == 0)
        {
            CheckCurvatureCorners(loop, size, options.CurvatureTolerance);
            return;
        }
        var first = over[0];
        string Said((int Corner, Run A, Run B, double Angle, int Reason) o) => o.Reason == 1
            ? string.Create(CultureInfo.InvariantCulture, $"{Formatting.Point(o.A.End)} (edges {o.A.Index + 1} and {o.B.Index + 1}: the faces' tangent planes differ by {o.Angle:F2}°)")
            : string.Create(CultureInfo.InvariantCulture, $"{Formatting.Point(o.A.End)} (edge {(o.A.Support is null ? o.A.Index + 1 : o.B.Index + 1)}, not asked tangent, leaves the tangent plane of the face edge {(o.A.Support is null ? o.B.Index + 1 : o.A.Index + 1)} is asked tangent to by {o.Angle:F2}°)");
        string corners = string.Join(", ", over.Select(Said));
        string advice = over.All(o => o.Reason == 1)
            ? "a surface has one tangent plane at a point. Ask tangency along fewer edges, or round the corners."
            : "a surface has one tangent plane at a point, and it holds both edges' directions. Ask tangency along fewer edges, or give edges that meet in the faces' tangent planes.";
        throw Refusal(ModelingDiagnostics.PatchCornerOverconstrained, string.Create(CultureInfo.InvariantCulture,
            $"The patch can't be tangent as asked at {(over.Count == 1 ? "the corner" : $"{over.Count} corners")} {corners}: {advice}"),
            [("angle", first.Angle), ("corner", first.Corner), ("reason", first.Reason)], [.. over.SelectMany(o => new Shape[] { o.A.Given, o.B.Given }).Distinct(ShapeComparer.Same)]);
    }

    private static List<(int Corner, Run A, Run B, double Angle, int Reason)> OverCorners(List<Run> loop, Angle tolerance)
    {
        int n = loop.Count;
        var over = new List<(int Corner, Run A, Run B, double Angle, int Reason)>();
        for (int i = 0; i < n; i++)
        {
            Run a = loop[i], b = loop[(i + 1) % n];
            var corner = a.End;
            if (a.Support is { } fa && b.Support is { } fb)
            {
                if (NormalNear(fa, a.SupportEdge, corner) is not { } na || NormalNear(fb, b.SupportEdge, corner) is not { } nb)
                    continue;
                var angle = LineAngle(na, nb);
                if (angle > tolerance.Degrees)
                    over.Add((i + 1, a, b, angle, 1));
                continue;
            }
            // One asked tangent, the other not: the other's way at the corner against the face's plane
            var (asked, other, otherDirection) = a.Support is not null ? (a, b, b.DirectionAt(0)) : (b, a, a.DirectionAt(1));
            if (asked.Support is not { } face || NormalNear(face, asked.SupportEdge, corner) is not { } normal)
                continue;
            double leaves = Math.Asin(Math.Min(1, Math.Abs(otherDirection.Dot(normal)))) * 180 / Math.PI;
            if (leaves > tolerance.Degrees)
                over.Add((i + 1, a, b, leaves, 2));
        }
        return over;
    }

    // Corners no surface can be curvature continuous at as asked (reasons 3 and 4, decision 3488), refused
    private static void CheckCurvatureCorners(List<Run> loop, double size, double tolerance)
    {
        var over = CurvatureCorners(loop, size, tolerance);
        if (over.Count == 0)
            return;
        var first = over[0];
        string Said((int Corner, Run A, Run B, double Error, int Reason, bool Twist) o) => o.Reason == 3
            ? string.Create(CultureInfo.InvariantCulture, $"{Formatting.Point(o.A.End)} (edges {o.A.Index + 1} and {o.B.Index + 1}: the faces' curvatures differ there by {o.Error:G3} of the larger)")
            : o.Twist
            ? string.Create(CultureInfo.InvariantCulture, $"{Formatting.Point(o.A.End)} (edge {(o.A.Curved ? o.B.Index + 1 : o.A.Index + 1)} is asked tangent to a face that twists along it differently from the face edge {(o.A.Curved ? o.A.Index + 1 : o.B.Index + 1)} is asked curvature continuous to, by {o.Error:G3} of the larger curvature)")
            : string.Create(CultureInfo.InvariantCulture, $"{Formatting.Point(o.A.End)} (edge {(o.A.Curved ? o.B.Index + 1 : o.A.Index + 1)} bends out of the face edge {(o.A.Curved ? o.A.Index + 1 : o.B.Index + 1)} is asked curvature continuous to differently from that face along its way, by {o.Error:G3} of the larger curvature)");
        string corners = string.Join(", ", over.Select(Said));
        string advice = over.All(o => o.Reason == 3)
            ? "a surface bends one way at a point, and there it would have to bend as both faces do. Ask curvature continuity along fewer edges (tangency along the others), or blend the faces so they bend alike at the corner."
            : over.Any(o => o.Twist)
            ? "a surface holding an edge bends along it as the edge does, and one tangent to a face along it twists along it as that face does, and there it would have to bend as the face asked curvature continuous does. Ask curvature continuity along fewer edges, or give edges and faces that bend and twist at the corner as the face does."
            : "a surface holding the edge bends along it as the edge does, and there it would have to bend as the face does. Ask curvature continuity along fewer edges, or give edges that bend at the corner as the face does.";
        throw Refusal(ModelingDiagnostics.PatchCornerOverconstrained, string.Create(CultureInfo.InvariantCulture,
            $"The patch can't be curvature continuous as asked at {(over.Count == 1 ? "the corner" : $"{over.Count} corners")} {corners}: {advice}"),
            [("error", first.Error), ("corner", first.Corner), ("reason", first.Reason)], [.. over.SelectMany(o => new Shape[] { o.A.Given, o.B.Given }).Distinct(ShapeComparer.Same)]);
    }

    // The face's normal where its edge passes nearest to p (through the edge's curve on the face)
    private static Vector3D? NormalNear(Face face, Edge edge, Point3D p, Near? near = null)
    {
        if (!edge.TryGetCurve(out var curve, out var range) || curve is null)
            return null;
        if (!edge.CurveOnFace(face).TryGetValue(out var onFace) || onFace is not { } pcurve)
            return null;
        if (!face.ToSurface().TryGetValue(out var surface))
            return null;
        var t = near?.Parameter(p) ?? ParameterNear(curve, range, p);
        var t2 = pcurve.Range.Minimum + (t - range.Minimum) / (range.Maximum - range.Minimum) * (pcurve.Range.Maximum - pcurve.Range.Minimum);
        var uv = pcurve.Curve.Evaluate(t2);
        var d = surface.Derivatives(uv.X, uv.Y, 1);
        var normal = d.DerivativeU.Cross(d.DerivativeV);
        return normal.Magnitude > 1e-14 * Math.Max(1, d.DerivativeU.Magnitude * d.DerivativeV.Magnitude) ? normal.Normalized() : null;
    }

    // The angle between two lines, 0 to 90°
    private static double LineAngle(Vector3D a, Vector3D b)
    {
        var degrees = a.AngleTo(b).Degrees;
        return Math.Min(degrees, 180 - degrees);
    }

    // Which way across the edge at p, the edge running along t, the face lies: +1 the way of n x t, -1 the other, null if
    // neither step lands inside it. Stepped a thousandth of the loop's size, then smaller
    private static int? Inward(Face face, Point3D p, Vector3D n, Vector3D t, double size)
    {
        var across = n.Cross(t);
        if (across.Magnitude <= 1e-12)
            return null;
        across = across.Normalized();
        for (double h = 1e-3 * size; h >= 1e-7 * size; h /= 10)
        {
            foreach (var sign in (ReadOnlySpan<int>)[1, -1])
            {
                var q = p + across * (sign * h);
                var (uv, gap) = face.ParametersOf(q);
                if (gap <= 2 * h && face.Classify(uv).TryGetValue(out var where) && where == Containment.In)
                    return sign;
            }
        }
        return null;
    }

    // ---- Building ----

    /// <summary>The loop and what was worked out about it, for the constructions.</summary>
    private sealed record Loop(List<Run> Runs, PatchOptions Options, double Tolerance, double Join, double Diagonal, int Sides,
                               Vector3D Area, List<Point3D> Points)
    {
        public FillThrough? Through { get; init; }

        // Which term set the tolerance (decision 3702); ToleranceTerm.Inputs once a quadric raised it to its edges' own
        public ToleranceTerm Term { get; init; }

        // A surface made of it first folds or passes through itself, which no looser tolerance mends
        public bool Crossing { get; init; }
    }

    /// <summary>
    /// The variational fill of the loop through the curves inside it (decision 3522), tangent and curvature continuous as
    /// asked, measured as any fill is and against each curve both ways; refused where the fill doesn't take the loop or
    /// doesn't meet it: never another construction, which couldn't pass through the curves.
    /// </summary>
    internal static (Face Face, PatchReport Report) BuildThrough(Request request, FillThrough through) =>
        Built(request with { Through = through });

    /// <summary>
    /// The patch: its face and its report. Failures are thrown as the layer's. There is no time limit (decision 3695):
    /// the caller's cancellation, or <c>Cancellation.Within</c>, is the bound, and stops it as a cancellation.
    /// </summary>
    internal static (Face Face, PatchReport Report) Build(Request request) => Built(request);

    // The default tolerance said by the deviation the patch reached, or with its failure (decision 3725)
    private static (Face Face, PatchReport Report) Built(Request request)
    {
        var (applied, join, diagonal) = Tolerances(request.Edges, request.Options);
        return ToleranceSizes.Judging(applied, "patch", diagonal, double.PositiveInfinity, () => Built(request, applied, join, diagonal, beside: request.Through is null), made => made.Report.Deviation);
    }

    private static (Face Face, PatchReport Report) Built(Request request, AppliedTolerance applied, double join, double diagonal, bool beside)
    {
        var options = request.Options;
        var runs = Ordered(request.Edges, join);
        MatchTangents(runs, options, Math.Min(MatchTolerance, join), beside);
        if (runs.Any(r => r.Beside))
            PassOver(runs, options, diagonal);
        var held = runs.Where(r => r.Beside).ToList();
        if (held.Count == 0)
            return Built(request, applied, join, diagonal, runs);
        // Such edges are held where the patch can be made with all of them held; where it can't, it is made with none, and
        // that is said, with the crease each keeps. One of several might be held alone, but trying that took over
        // twice as long (decision 84303)
        try
        {
            return Built(request, applied, join, diagonal, runs);
        }
        catch (ModelingException failure)
        {
            (Face Face, PatchReport Report) without;
            try
            {
                without = Built(request, applied, join, diagonal, beside: false);
            }
            catch (ModelingException)
            {
                throw failure;
            }
            foreach (var run in held)
            {
                string others = string.Join(", ", held.Where(r => r != run).Select(r => (r.Index + 1).ToString(CultureInfo.InvariantCulture)));
                string with = held.Count == 1 ? "it held" : $"it and edge{(held.Count == 2 ? "" : "s")} {others} held together";
                double crease = Crease(without.Face, run);
                PassedOver(run, run.Support!.Value, run.Curved, string.Create(CultureInfo.InvariantCulture,
                    $"with {with} the patch couldn't be made ({failure.Error.Code}), and a crease of about {crease:G3}° is left there"), ("angle", crease));
            }
            return without;
        }
    }

    // The largest angle between the patch and the face the run lies on, as planes, 0 to 90°, at 17 points along it
    private static double Crease(Face face, Run run)
    {
        if (!face.ToSurface().TryGetValue(out var surface))
            return 0;
        double most = 0;
        for (int k = 0; k <= 16; k++)
        {
            var p = run.At(k / 16.0);
            var (uv, _) = face.ParametersOf(p);
            var d = surface.Derivatives(uv.X, uv.Y, 1);
            var normal = d.DerivativeU.Cross(d.DerivativeV);
            if (normal.Magnitude > 0 && NormalNear(run.Support!.Value, run.SupportEdge, p) is { } theirs)
                most = Math.Max(most, LineAngle(normal, theirs));
        }
        return most;
    }

    // The edges along part of a face's edge, beside one matched to that face whole, that no surface can be held along as the
    // loop meets at their corners: passed over, and said, with what is amiss there
    private static void PassOver(List<Run> runs, PatchOptions options, double size)
    {
        string At(Run a) => Formatting.Point(a.End);
        while (true)
        {
            var over = OverCorners(runs, options.AngularTolerance).Select(o => (o.A, o.B, Value: ("angle", o.Angle), Why: (Func<Run, string>)(next => string.Create(CultureInfo.InvariantCulture,
                    $"{(o.Reason == 1 ? $"the face edge {next.Index + 1} is asked tangent to leaves this one" : $"the loop's next edge, {next.Index + 1}, leaves the face")} by {o.Angle:G3}° at the corner {At(o.A)}, over the angular tolerance of {options.AngularTolerance.Degrees:G3}°, and no surface can follow both"))))
                .Concat(CurvatureCorners(runs, size, options.CurvatureTolerance).Select(o => (o.A, o.B, Value: ("error", o.Error), Why: (Func<Run, string>)(next => string.Create(CultureInfo.InvariantCulture,
                    $"{(o.Reason == 3 ? $"the face edge {next.Index + 1} is asked curvature continuous to bends" : o.Twist ? "the faces twist" : $"the loop's next edge, {next.Index + 1}, bends")} differently from the face at the corner {At(o.A)}, by {o.Error:G3} of the larger curvature, over the curvature tolerance of {options.CurvatureTolerance:G3}, and no surface can bend as both. Tangent to the face (TangentTo in place of CurvatureTo), it can be held at that corner"))))).ToList();
            var passed = over.SelectMany(o => new[] { (Run: o.A, Next: o.B, o.Value, o.Why), (Run: o.B, Next: o.A, o.Value, o.Why) }).Where(x => x.Run.Beside).DistinctBy(x => x.Run).ToList();
            if (passed.Count == 0)
                return;
            foreach (var (run, next, value, why) in passed)
            {
                var (face, curved) = (run.Support!.Value, run.Curved);
                (run.Support, run.SupportEdge, run.Match, run.Curved, run.Part, run.Beside) = (null, default, null, false, false, false);
                PassedOver(run, face, curved, why(next), value);
            }
        }
    }

    private static void PassedOver(Run run, Face face, bool curved, string why, (string Name, double Value) figure) =>
        WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.PatchTangentFace, string.Create(CultureInfo.InvariantCulture,
                $"The patch isn't held {(curved ? "curvature continuous" : "tangent")} along edge {run.Index + 1} of its boundary, which lies along part of an edge of a face it is asked {(curved ? "curvature continuous" : "tangent")} to: {why}. Another edge of the boundary is held to that face."))
            .WithValue("edge", run.Index + 1).WithValue(figure.Name, figure.Value).WithShapes(run.Given, face));

    private static (Face Face, PatchReport Report) Built(Request request, AppliedTolerance applied, double join, double diagonal, List<Run> runs)
    {
        var options = request.Options;
        double tolerance = applied.Value;
        Snapped(runs);
        var (area, points) = Polygon(runs);
        CheckArea(runs, points, area, tolerance, join);
        CheckCrossing(runs, tolerance, join);
        CheckCorners(runs, options, diagonal);

        bool tangent = runs.Any(r => r.Support is not null);
        bool curved = runs.Any(r => r.Curved);
        var sides = Sides(runs, options.AngularTolerance);
        var loop = new Loop(runs, options, tolerance, join, diagonal, sides.Count, area, points) { Through = request.Through, Term = applied.Term };

        // Through curves inside: the variational fill, or refused (decision 3522)
        if (loop.Through is not null)
        {
            Diagnostic? why = null;
            if (VariationalFor(sides.Count, options, tangent) && Variational(loop, sides, out why) is { } filled)
                return filled;
            var error = Diagnostic.Error(ModelingDiagnostics.PatchFailed, string.Create(CultureInfo.InvariantCulture,
                    $"The variational fill, the one construction that passes through curves inside its loop, {(why is null ? $"doesn't take a loop of {sides.Count} side{(sides.Count == 1 ? "" : "s")} with nothing asked tangent" : "didn't make it (the reason follows)")}."))
                .WithShapes([.. runs.Select(r => (Shape)r.Given)]);
            throw Failures.Failed(why is null ? [error] : [error, why]);
        }

        // A plane, if the loop lies in one
        if (options.Points.IsEmpty && area.Magnitude > 0)
        {
            var normal = area.Normalized();
            var center = new Point3D(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
            if (points.Max(p => Math.Abs((p - center).Dot(normal))) <= Math.Min(tolerance, 1e-6)
                && ShapeFactory.FromEdgesInAnyOrder(runs.Select(r => r.Edge)).TryKeep(out var wire)
                && ShapeFactory.FromWire(wire, planarOnly: true).TryKeep(out var plane)
                && Measured(PatchConstruction.Plane, plane, loop) is { } planar
                && (!tangent || planar.Report.TangentAngle is { } a && a.Degrees <= options.AngularTolerance.Degrees)
                && (!curved || planar.Report.CurvatureError?.Value <= options.CurvatureTolerance))
                return Finished(planar, plane, loop);
        }

        // The quadric the loop lies on: the faces' own, if every edge is asked tangent to faces on one and the loop bounds a
        // region of it away from them, or the sphere a loop asked nothing tangent lies on (decision 3323)
        if (OnQuadric(loop) is { } onQuadric)
            return onQuadric;

        // A Coons patch, if the loop has the sides for one and nothing else is asked
        if (!tangent && options.Points.IsEmpty && CoonsFor(sides.Count))
        {
            var edges = SidesAsEdges(sides);
            // Of arcs, the exact Coons patch first (decision 84301); where it folds or passes through itself, the kernel's
            // blend of the control points, if that is sound, so that no loop is refused for it
            var exact = edges is not null ? ExactlyCoons(edges) : null;
            Diagnostic? crosses = null, blendCrosses = null;
            if (exact is { } first && CoonsOf(first, loop, null, out crosses) is { } best)
                return best;
            if (edges is not null && Surfaces.Coons(edges).TryKeep(out var blend)
                && CoonsOf(blend.Shape, loop, exact is null ? null : Blended(crosses, loop), out blendCrosses) is { } made)
                return made;
            // Folding or passing through itself, it is refused, or made another way (decision 84302)
            if ((crosses ?? blendCrosses) is { } crossing)
            {
                try
                {
                    return Plate(loop with { Crossing = true });
                }
                catch (ModelingException plate)
                {
                    throw Failures.Failed([crossing, .. plate.Diagnostics], plate);
                }
            }
        }

        // The variational fill, where it is tried first; the plate where it doesn't apply or refuses, carrying its reason if
        // the plate refuses too (decision 3327). Asked curvature continuous, the fill or nothing: the plate's G2 is never
        // measured by the kernel and can't be held to the rule (decision 3487)
        if (curved)
        {
            Diagnostic? why = null;
            if (VariationalFor(sides.Count, options, tangent) && Variational(loop, sides, out why) is { } filled)
                return filled;
            var edge = runs.First(r => r.Curved);
            string said = why is null
                ? string.Create(CultureInfo.InvariantCulture, $"the variational fill, the one construction that can match curvature, doesn't take a loop of {sides.Count} side{(sides.Count == 1 ? "" : "s")}{(options.Points.IsEmpty ? "" : " or points asked")} (three to eight sides, no points)")
                : "the variational fill, the one construction that can match curvature, didn't make it (the reason follows)";
            var error = Diagnostic.Error(ModelingDiagnostics.PatchNotCurvatureContinuous, string.Create(CultureInfo.InvariantCulture,
                    $"The patch can't be made curvature continuous along edge {edge.Index + 1} as asked: {said}. Ask tangency (TangentTo) instead, or patch the loop in parts."))
                .WithValue("tolerance", options.CurvatureTolerance).WithValue("edge", edge.Index + 1)
                .WithShapes([.. runs.Select(r => (Shape)r.Given)]);
            throw Failures.Failed(why is null ? [error] : [error, why]);
        }
        if (VariationalFor(sides.Count, options, tangent))
        {
            // The fill, to the end of its own bounds (its grids' poles), and the plate only where it refuses, carrying its
            // reason if the plate refuses too: never chosen by the clock (decision 3698, in place of 3490's time split)
            var made = Variational(loop, sides, out var refused);
            if (made is { } filled)
                return filled;
            if (refused is not null)
            {
                // A fill that folds or passes through itself is the loop's own fault, so it is said first
                bool crossing = refused.Code == ModelingDiagnostics.PatchFolds;
                try
                {
                    return Plate(loop with { Crossing = crossing });
                }
                catch (ModelingException plate)
                {
                    var why = refused.WithShapes([.. runs.Select(r => (Shape)r.Given)]);
                    throw Failures.Failed(crossing ? [why, .. plate.Diagnostics] : [.. plate.Diagnostics, why], plate);
                }
            }
        }

        return Plate(loop);
    }

    // Whether a loop of this many sides is made a Coons patch. Ruling 3 (decision 3314): four sides only; two- and
    // three-sided loops go to the plate. Collapsed-corner Coons patches of two and three sides are `sides is >= 2 and <= 4`
    // here, Surfaces.Coons making them as they are; PatchTests' three-sided cases say what each loop gives today
    private static bool CoonsFor(int sides) => sides == 4;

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

    // The sides each as one edge, for a Coons patch. Null if one can't be joined
    private static List<Edge>? SidesAsEdges(List<List<Run>> sides)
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
        return edges;
    }

    // The exact Coons patch of sides that are arcs; null where the kernel's is the one to use, or it can't be made
    private static Face? ExactlyCoons(List<Edge> sides) =>
        RationalCoons.Make(sides) is { } surface && ShapeFactory.FromSurface(surface, checkResult: true).TryKeep(out var face) ? face : null;

    // The patch of a Coons face that meets its loop and isn't found to fold or pass through itself, warned of with `said`
    // first; null if it isn't one, `crosses` then the error where the proof shows why. The proof, not the grid of normals,
    // says if it folds: one the grid takes for folded, as where the normal turns sharply at an edge, is made where the proof
    // shows it isn't, and where the proof can't tell and a finer look finds nothing, with a warning (decision 84302)
    private static (Face, PatchReport)? CoonsOf(Face face, Loop loop, Diagnostic? said, out Diagnostic? crosses)
    {
        crosses = null;
        var proof = new Unfolding(face);
        if (Folds(face, FoldGrid) && !proof.OverGrid || Measured(PatchConstruction.Coons, face, loop) is not { } measure
            || !(measure.Report.Deviation.Value <= loop.Tolerance))
            return null;
        crosses = Crosses(proof, loop, out var unproved);
        if (crosses is not null)
            return null;
        var finished = Finished(measure, face, loop);
        if (said is not null)
            WarningLog.Raise(said);
        if ((unproved ?? TurnsBack(face, loop)) is { } warning)
            WarningLog.Raise(warning);
        return finished;
    }

    // Whether a Coons patch's surface folds: its normal turning more than 90° between neighbors, or vanishing, inside
    private static bool Folds(Face face, int grid)
    {
        if (!face.ToSurface().TryGetValue(out var surface))
            return true;
        var (u, v) = surface.Bounds;
        var normals = new Vector3D?[grid, grid];
        for (int i = 0; i < grid; i++)
            for (int j = 0; j < grid; j++)
            {
                double s = u.Minimum + (u.Maximum - u.Minimum) * i / (grid - 1), t = v.Minimum + (v.Maximum - v.Minimum) * j / (grid - 1);
                var d = surface.Derivatives(s, t, 1);
                var n = d.DerivativeU.Cross(d.DerivativeV);
                bool inside = i > 0 && j > 0 && i < grid - 1 && j < grid - 1;
                if (n.Magnitude <= 1e-12 * Math.Max(1e-300, d.DerivativeU.Magnitude * d.DerivativeV.Magnitude))
                {
                    if (inside)
                        return true;
                    continue;
                }
                normals[i, j] = n.Normalized();
            }
        for (int i = 0; i < grid; i++)
            for (int j = 0; j < grid; j++)
            {
                if (normals[i, j] is not { } n)
                    continue;
                if (i + 1 < grid && normals[i + 1, j] is { } nu && n.Dot(nu) < 0)
                    return true;
                if (j + 1 < grid && normals[i, j + 1] is { } nv && n.Dot(nv) < 0)
                    return true;
            }
        return false;
    }

    // The plate's settings at one rung of the ladder
    private readonly record struct Rung(int Samples, int Degree, int Segments, int Iterations);

    // The plate: at degree 3 where a face is asked tangent, 2 otherwise, through the ladder (coarse first, each rung finer,
    // stopping at the first within the tolerance); then checked against a second plate, and refused if the two differ. A
    // plate off its boundary is refused there and then, without the check (decision 3322; review 2, S1)
    private static (Face, PatchReport) Plate(Loop loop)
    {
        // The owner's degree (decision 3322): 3 where a face is asked tangent, whose G1 condition pins the plate; 2
        // otherwise, which the boundary determines (the kernel's degree 3 on a C0 loop is left to rounding, and refused
        // there as construction.fill-undetermined, decision 3330, only where it leans far on it)
        bool tangent = loop.Runs.Any(r => r.Support is not null);
        int degree = tangent ? 3 : 2;
        var (face, measure, unsettled) = PlateAt(loop, degree, tangent);
        if (unsettled is not null)
            throw unsettled;
        CheckPlateFolds(face, loop);
        return Finished(measure, face, loop);
    }

    private static (Face Face, Measure Measure, ModelingException? Unsettled) PlateAt(Loop loop, int degree, bool tangent)
    {
        var options = loop.Options;
        var constraints = Constraints(loop.Runs.Select(r => (r.Edge, r.Support, OnSupport(r))));
        Rung[] rungs = [new(15, 8, 9, 2), new(30, 10, 20, 2), new(60, options.MaxDegree, options.MaxSegments, 3)];
        var initial = InitialPlane(loop);
        var tried = new HashSet<Rung>();
        (Measure Measure, Face Face, Rung Rung, ImmutableArray<Diagnostic> Warnings)? best = null;
        ImmutableArray<Diagnostic> lastFailure = [];
        ImmutableArray<Diagnostic> notTangent = [];
        foreach (var asked in rungs)
        {
            var rung = asked with { Degree = Math.Min(asked.Degree, options.MaxDegree), Segments = Math.Min(asked.Segments, options.MaxSegments) };
            // Far off after the second rung, made or not: the finest won't close it (review 2, S1; a second rung that failed is
            // no better, as at 1000 times the size, where the finest then takes 7 s to fail as well: decision 3322)
            if (tried.Count >= 2 && best is { } sofar && sofar.Measure.Off > HopelessFactor * loop.Tolerance)
                break;
            if (!tried.Add(rung))
                continue;
            var fill = Fill(constraints, rung, rung.Samples, degree, initial, loop, options.Points);
            Face face;
            if (fill.TryGetValue(out var made))
                face = made.Shape;
            else
            {
                lastFailure = fill.Diagnostics;
                // The kernel's tangency check is at the plate's own angular tolerance, a tenth of the patch's: its face is
                // measured here against the patch's, unless the kernel found it invalid as well
                if (!fill.Diagnostics.Any(d => d.IsError && d.Code == ConstructionDiagnostics.FillNotTangent) || !fill.TryGetInvalid(out var invalid))
                    continue;
                notTangent = fill.Diagnostics;
                if (fill.Diagnostics.Any(d => d.IsError && d.Code != ConstructionDiagnostics.FillNotTangent))
                    continue;
                face = invalid.Shape;
            }
            if (Measured(PatchConstruction.Plate, face, loop) is not { } measure)
                continue;
            // Inside, the face only approximates its plate, within its degree and segments: where it meets its boundary, it is
            // compared with a far finer approximation of the same plate (decision 3322)
            if (Within(measure.Report, loop))
                measure = measure with { Approximation = Approximation(face, constraints, rung, degree, initial, loop) };
            if (best is null || measure.Off < best.Value.Measure.Off)
                best = (measure, face, rung, [.. fill.Diagnostics.Where(d => !d.IsError)]);
            if (Within(measure, loop))
                break;
        }
        if (best is not { } found)
        {
            if (notTangent.FirstOrDefault(d => d.IsError && d.Code == ConstructionDiagnostics.FillNotTangent) is { } error)
            {
                // The kernel's figure: its edge is the constraint's, so the loop's. Every error the kernel gave follows it
                var edge = error.TryGetValue("edge", out var e) ? (int)e : 1;
                var run = loop.Runs[Math.Clamp(edge - 1, 0, loop.Runs.Count - 1)];
                var angle = error.TryGetValue("angle", out var a) ? a : double.NaN;
                throw NotTangent(run, angle, options, PatchConstruction.Plate, notTangent);
            }
            var reason = lastFailure.FirstOrDefault(d => d.IsError)?.Message;
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.PatchFailed, string.Create(CultureInfo.InvariantCulture,
                $"The patch's plate surface couldn't be made through its boundary at any of its {tried.Count} settings, at degree {degree}, within {loop.Tolerance:G3} mm{(reason is null ? "." : $": the kernel's plate failed ({reason})")}"))
                .WithValue("degree", degree).WithValue("settings", tried.Count).WithValue("tolerance", loop.Tolerance)
                .WithShapes([.. loop.Runs.Select(r => (Shape)r.Given)]), .. lastFailure]);
        }
        // Off its boundary: refused as that, without the second plate (review 2, S1)
        if (!Within(found.Measure, loop))
            return (found.Face, found.Measure, null);
        var unsettled = Unsettled(found.Face, found.Rung, constraints, degree, initial, loop, out bool responded);
        if (unsettled is null)
            // The kernel's word that its plate is off its own tolerance is said here, as the patch's, with the patch's figure
            foreach (var warning in found.Warnings)
                if (!warning.IsError && warning.Code != ConstructionDiagnostics.FillInexact)
                    WarningLog.Raise(warning);
        return (found.Face, found.Measure with { Responded = responded }, unsettled);
    }

    // Whether a plate is within the patch's tolerances: its boundary, its tangency and its points
    private static bool Within(Measure measure, Loop loop) => Within(measure.Report, loop) && measure.Approximation <= loop.Tolerance;

    // How far the face lies inside from a far finer approximation of the same plate (degree 14, twice the segments and at
    // least 30), at the points of the inside grid: the face's own approximation error, near enough, as the finer one's is
    // far smaller. NaN where the finer one can't be made: not known, so not within
    private static double Approximation(Face face, List<FillConstraint> constraints, Rung rung, int degree, Face? initial, Loop loop)
    {
        var finer = Fill(constraints, rung with { Degree = Math.Max(rung.Degree, ReferenceDegree), Segments = Math.Max(2 * rung.Segments, 30) },
                         rung.Samples, degree, initial, loop, loop.Options.Points);
        Face reference;
        if (finer.TryGetValue(out var made))
            reference = made.Shape;
        else if (finer.TryGetInvalid(out var invalid) && !finer.Diagnostics.Any(d => d.IsError && d.Code != ConstructionDiagnostics.FillNotTangent))
            reference = invalid.Shape;
        else
            return double.NaN;
        if (!face.ToSurface().TryGetValue(out var surface) || !reference.ToSurface().TryGetValue(out var other))
            return double.NaN;
        double worst = 0;
        foreach (var (u, v, p) in Inside(face, surface))
            worst = Math.Max(worst, NearestOn(other, p, u, v).DistanceTo(p));
        return worst;
    }

    private static bool Within(PatchReport report, Loop loop) =>
        report.Deviation.Value <= loop.Tolerance
        && (report.TangentAngle is null || report.TangentAngle.Value.Degrees <= loop.Options.AngularTolerance.Degrees)
        && (report.CurvatureError is null || report.CurvatureError.Value.Value <= loop.Options.CurvatureTolerance)
        && report.PointDeviations.All(d => d <= loop.Tolerance);

    // The plate's constraints: each edge, tangent (G1) to its face along that face's own edge where it has one
    private static List<FillConstraint> Constraints(IEnumerable<(Edge Edge, Face? Support, Edge OnSupport)> edges) =>
        [.. edges.Select(x => x.Support is { } face
            ? new FillConstraint(x.OnSupport, Continuity.G1) { AdjacentFace = face }
            : new FillConstraint(x.Edge))];

    // The kernel's plate at a rung, of the plate's degree (the kernel's own is 3)
    private static Result<ShapeWithHistory<Face>> Fill(List<FillConstraint> constraints, Rung rung, int samples, int degree, Face? initial, Loop loop,
                                                       ImmutableArray<Point3D> points) =>
        Surfaces.Fill(constraints, FillOptions.Default with
        {
            Degree = degree,
            SamplesPerCurve = samples,
            MaxDegree = rung.Degree,
            MaxSegments = rung.Segments,
            Iterations = rung.Iterations,
            Tolerance3D = loop.Tolerance / 10,
            AngularTolerance = Angle.FromRadians(loop.Options.AngularTolerance.Radians / 10),
            Points = points,
            InitialSurface = initial,
        });

    // The loop's mean plane: its center, axes and normal, and the mean distance of its points from the center
    private sealed record Frame(Point3D Center, Vector3D X, Vector3D Y, Vector3D Normal, double Scale);

    private static Frame? MeanPlane(Loop loop)
    {
        if (!(loop.Area.Magnitude > 0))
            return null;
        var points = loop.Points;
        var normal = loop.Area.Normalized();
        var center = new Point3D(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
        var x = Math.Abs(normal.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
        x = (x - normal * x.Dot(normal)).Normalized();
        var y = normal.Cross(x);
        double scale = Math.Sqrt(points.Average(p => { var d = p - center; double u = d.Dot(x), v = d.Dot(y); return u * u + v * v; }));
        return scale > 0 ? new Frame(center, x, y, normal, scale) : null;
    }

    // The plate starts from the loop's average plane: left to find its own start, the kernel fits a surface to the
    // boundary's points alone, whose inside nothing holds (decision 3315)
    private static Face? InitialPlane(Loop loop)
    {
        if (!(loop.Area.Magnitude > 0))
            return null;
        var points = loop.Points;
        var normal = loop.Area.Normalized();
        var center = new Point3D(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
        var x = Math.Abs(normal.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
        x = (x - normal * x.Dot(normal)).Normalized();
        var y = normal.Cross(x);
        double half = points.Max(p => p.DistanceTo(center)) * 1.5;
        Point3D Corner(double a, double b) => center + x * (a * half) + y * (b * half);
        return ShapeFactory.Polygon([Corner(-1, -1), Corner(1, -1), Corner(1, 1), Corner(-1, 1)], closed: true).TryGetValue(out var square)
               && ShapeFactory.FromWire(square, planarOnly: true).TryGetValue(out var plane) ? plane : null;
    }

    // The face's surface at points of a grid over its parameters, those inside the face kept
    private static List<(double U, double V, Point3D Point)> Inside(Face face, FaceSurface surface)
    {
        double uMin = double.MaxValue, uMax = double.MinValue, vMin = double.MaxValue, vMax = double.MinValue;
        foreach (var edge in face.SubShapes<Edge>())
        {
            if (!edge.CurveOnFace(face).TryGetValue(out var onFace) || onFace is not { } pcurve)
                continue;
            var r = pcurve.Range;
            for (int k = 0; k <= Samples; k++)
            {
                var uv = pcurve.Curve.Evaluate(r.Minimum + (r.Maximum - r.Minimum) * k / Samples);
                (uMin, uMax, vMin, vMax) = (Math.Min(uMin, uv.X), Math.Max(uMax, uv.X), Math.Min(vMin, uv.Y), Math.Max(vMax, uv.Y));
            }
        }
        var inside = new List<(double, double, Point3D)>();
        if (uMin > uMax)
            return inside;
        var classifier = face.ParameterClassifier();
        for (int i = 1; i < InsideGrid; i++)
            for (int j = 1; j < InsideGrid; j++)
            {
                double u = uMin + (uMax - uMin) * i / InsideGrid, v = vMin + (vMax - vMin) * j / InsideGrid;
                if (classifier.Classify(new Point2D(u, v)).TryGetValue(out var where) && where == Containment.In)
                    inside.Add((u, v, surface.Evaluate(u, v)));
            }
        return inside;
    }

    // The plate checked against one more (decisions 3320 to 3322):
    // - asked tangent (degree 3): built again at the same rung from another sampling of its boundary: where its inside
    //   moves by more than half the patch's tolerance, its sampling set it, not the loop and what was asked;
    // - otherwise (degree 2, which converges, so resampling it only costs): built from the boundary bent square to the
    //   loop's plane by a thousandth of its diagonal, in a saddle: where its inside moves by more than ResponseLimit times as much, the
    //   boundary's least part decides it, and any error in the boundary is magnified as much
    private static ModelingException? Unsettled(Face face, Rung rung, List<FillConstraint> constraints, int degree, Face? initial, Loop loop, out bool responded)
    {
        responded = false;
        double limit = SettledFraction * loop.Diagonal;
        Shape[] edges = [.. loop.Runs.Select(r => (Shape)r.Given)];
        if (!face.ToSurface().TryGetValue(out var surface))
            return null;
        var inside = Inside(face, surface);

        // How far the other plate is from this one inside, and where; or the failure if it can't be built
        (double Worst, Point3D At)? Moved(List<FillConstraint> other, int samples, string how, out ModelingException? failed)
        {
            failed = null;
            var again = Fill(other, rung, samples, degree, initial, loop, loop.Options.Points);
            Face second;
            if (again.TryGetValue(out var made))
                second = made.Shape;
            else if (again.TryGetInvalid(out var invalid) && !again.Diagnostics.Any(d => d.IsError && d.Code != ConstructionDiagnostics.FillNotTangent))
                second = invalid.Shape;
            else
            {
                failed = Failures.Failed([Diagnostic.Error(ModelingDiagnostics.PatchUnsettled, string.Create(CultureInfo.InvariantCulture,
                    $"The patch's plate surface couldn't be {how}, to show that the loop settles its shape: the kernel couldn't make that second plate, so it isn't known to."))
                    .WithValue("limit", limit).WithValue("degree", degree).WithShapes(edges), .. again.Diagnostics]);
                return null;
            }
            // A second plate off its own boundary by more than the move isn't the plate of that boundary: nothing to compare
            if (again.Diagnostics.FirstOrDefault(d => d.Code == ConstructionDiagnostics.FillInexact) is { } stray
                && stray.TryGetValue("deviation", out var strays) && strays > limit)
            {
                failed = Failures.Failed([Diagnostic.Error(ModelingDiagnostics.PatchUnsettled, string.Create(CultureInfo.InvariantCulture,
                    $"The patch's plate surface couldn't be {how}, to show that the loop settles its shape: that plate is {strays:G3} mm off its own boundary, more than {limit:G3}, so it isn't known to."))
                    .WithValue("distance", strays).WithValue("limit", limit).WithValue("degree", degree).WithShapes(edges)]);
                return null;
            }
            if (!second.ToSurface().TryGetValue(out var otherSurface))
                return null;
            double worst = 0;
            Point3D at = loop.Points[0];
            foreach (var (u, v, p) in inside)
            {
                var d = NearestOn(otherSurface, p, u, v).DistanceTo(p);
                if (d > worst)
                    (worst, at) = (d, p);
            }
            return (worst, at);
        }

        // A face asked tangent (degree 3): built again from another sampling, which must agree; a C0 loop (degree 2, which
        // its boundary determines): the boundary bent, to which the plate must respond in proportion (decision 3322)
        bool tangent = loop.Runs.Any(r => r.Support is not null);
        const string resampled = "built again from another sampling of the same boundary";
        ModelingException? failure = null;
        var settled = tangent ? Moved(constraints, (int)Math.Round(rung.Samples * ResampleFactor), resampled, out failure) : null;
        // Held to the patch's own tolerance, halved as the move found is a little less than the error it shows: a point
        // inside a tangent cap that its tangency's surface doesn't pass through leaves the plate to its sampling, by up to
        // ten times the tolerance, moving 0.85 to 0.94 times as much (decision 3322)
        double settledLimit = loop.Tolerance * SettledTolerance;
        if (failure is not null)
            return failure;
        if (settled is { } s1)
        {
            if (s1.Worst > settledLimit)
                return Refusal(ModelingDiagnostics.PatchUnsettled, string.Create(CultureInfo.InvariantCulture,
                    $"The patch's plate surface isn't settled by its loop: {resampled}, its inside moves {s1.Worst:G3} mm at {Formatting.Point(s1.At)}, more than {settledLimit:G3} (half its tolerance). Its shape there was set by how its boundary was sampled, not by the loop and what was asked: a point the surface tangent to its faces doesn't pass through pulls it so. Leave out the point, or give no tangency."),
                    [("distance", s1.Worst), ("limit", settledLimit), ("degree", degree)], edges);
        }

        if (tangent || MeanPlane(loop) is not { } plane || Perturbed(loop, plane, limit) is not { } moved)
            return null;
        const string perturbed = "built again from its boundary bent by a thousandth of the loop's size";
        var response = Moved(moved, rung.Samples, perturbed, out failure);
        if (failure is not null)
            return failure;
        if (response is not { } s2)
            return null;
        double ratio = s2.Worst / limit;
        responded = ratio <= ResponseLimit;
        return responded ? null : Refusal(ModelingDiagnostics.PatchUnsettled, string.Create(CultureInfo.InvariantCulture,
            $"The patch's plate surface isn't settled by its loop: {perturbed} ({limit:G3} mm, in a saddle across its plane), its inside moves {s2.Worst:G3} mm at {Formatting.Point(s2.At)}, {ratio:G3} times as far, more than {ResponseLimit:G3}. Its middle hangs on the boundary's least part, so any error in the boundary is magnified as much. Give it points or faces to follow, or patch it in parts."),
            [("distance", s2.Worst), ("limit", ResponseLimit * limit), ("ratio", ratio), ("degree", degree)], edges);
    }

    // The loop's edges moved square to its plane by up to size, in a saddle: the plate's constraints for the response
    // check. Null if a moved edge can't be made
    private static List<FillConstraint>? Perturbed(Loop loop, Frame plane, double size)
    {
        // A saddle in the plane's axes, smooth along any loop; the nearest conic's value, used before, is noise along a loop
        // that lies on it (a ring), and the edges through it ring (decision 3322)
        double Bend(Point3D p)
        {
            double u = (p - plane.Center).Dot(plane.X) / plane.Scale, v = (p - plane.Center).Dot(plane.Y) / plane.Scale;
            return u * u - v * v;
        }
        double largest = loop.Points.Max(p => Math.Abs(Bend(p)));
        if (!(largest > 0))
            return null;
        const int count = 2 * Samples + 1;
        var constraints = new List<FillConstraint>();
        var points = new Point3D[count];
        foreach (var run in loop.Runs)
        {
            for (int k = 0; k < count; k++)
            {
                var p = run.At((double)k / (count - 1));
                points[k] = p + plane.Normal * (size * Bend(p) / largest);
            }
            if (!GeometryOperations.Interpolate(points).TryGetValue(out var curve) || !ShapeFactory.FromCurve(curve).TryGetValue(out var edge))
                return null;
            constraints.Add(new FillConstraint(edge));
        }
        return constraints;
    }

    // The point of the surface nearest p, by Gauss-Newton steps from the parameters (u, v): the two plates share the initial
    // plane's parameters, so p's own are a close start
    private static Point3D NearestOn(FaceSurface surface, Point3D p, double u, double v)
    {
        var (us, vs) = surface.Bounds;
        var q = surface.Evaluate(u, v);
        double close = 1e-12 * (1 + p.DistanceTo(Point3D.Origin));
        // Where it starts within rounding of p, there is nothing nearer to find
        for (int iteration = 0; iteration < 8 && q.DistanceTo(p) >= 0.1 * close; iteration++)
        {
            var d = surface.Derivatives(u, v, 1);
            Vector3D su = d.DerivativeU, sv = d.DerivativeV, r = p - q;
            double a = su.Dot(su), b = su.Dot(sv), c = sv.Dot(sv), det = a * c - b * b;
            if (!(Math.Abs(det) > 1e-300))
                break;
            double ru = su.Dot(r), rv = sv.Dot(r);
            double du = (c * ru - b * rv) / det, dv = (a * rv - b * ru) / det;
            u = Math.Clamp(u + du, us.Minimum, us.Maximum);
            v = Math.Clamp(v + dv, vs.Minimum, vs.Maximum);
            var next = surface.Evaluate(u, v);
            bool done = next.DistanceTo(q) < close;
            q = next;
            if (done)
                break;
        }
        return q;
    }

    // A plate folds where, inside the loop, its normal points both ways across the loop's mean plane (decision 3320)
    private static void CheckPlateFolds(Face face, Loop loop)
    {
        if (!(loop.Area.Magnitude > 0) || !face.ToSurface().TryGetValue(out var surface))
            return;
        var mean = loop.Area.Normalized();
        double up = 0, down = 0;
        Point3D upAt = default, downAt = default;
        foreach (var (u, v, p) in Inside(face, surface))
        {
            var d = surface.Derivatives(u, v, 1);
            var n = d.DerivativeU.Cross(d.DerivativeV);
            if (n.Magnitude <= 1e-14 * Math.Max(1e-300, d.DerivativeU.Magnitude * d.DerivativeV.Magnitude))
                continue;
            var c = n.Normalized().Dot(mean);
            if (c > up)
                (up, upAt) = (c, p);
            if (-c > down)
                (down, downAt) = (-c, p);
        }
        const double sine = 1e-3;   // normals within 0.06° of the plane count as neither way
        if (up <= sine || down <= sine)
            return;
        // The lesser way is the fold
        var (turn, where) = up >= down ? (90 + Math.Asin(Math.Min(1, down)) * 180 / Math.PI, downAt) : (90 + Math.Asin(Math.Min(1, up)) * 180 / Math.PI, upAt);
        throw Refusal(ModelingDiagnostics.PatchFolds, string.Create(CultureInfo.InvariantCulture,
            $"The patch's plate surface folds over itself: at {Formatting.Point(where)} its normal turns {turn:F1}° from the loop's mean plane's, so it faces back across the plane. Patch it in parts, or give it points or faces to follow."),
            [("angle", turn), ("x", where.X), ("y", where.Y), ("z", where.Z)], [.. loop.Runs.Select(r => (Shape)r.Given)]);
    }

    private static ModelingException NotTangent(Run run, double angle, PatchOptions options, PatchConstruction construction, ImmutableArray<Diagnostic> kernel = default)
    {
        // Why, for a plate, the one construction that is asked tangent and can miss it by its nature
        string why = construction == PatchConstruction.Plate
            ? " A plate surface lies over its average plane, so it can't turn square to it (a cylinder's side, a box's walls), nor fold back onto the face (180°)."
            : "";
        var error = Diagnostic.Error(ModelingDiagnostics.PatchNotTangent, string.Create(CultureInfo.InvariantCulture,
                $"The patch's {Name(construction)} meets the face it is asked tangent to along edge {run.Index + 1} at up to {angle:G3}°, more than its angular tolerance of {options.AngularTolerance.Degrees:G3}°.{why}"))
            .WithShapes(run.Support is { } face ? (Shape[])[run.Given, face] : (Shape[])[run.Given]);
        if (double.IsFinite(angle))
            error = error.WithValue("angle", angle);
        error = error.WithValue("tolerance", options.AngularTolerance.Degrees).WithValue("edge", run.Index + 1);
        return Failures.Failed(kernel.IsDefaultOrEmpty ? [error] : [error, .. kernel]);
    }

    // What to try for a plate that is off its boundary, where a looser tolerance could help and isn't out of all measure
    private static string Looser(PatchConstruction construction, double off, Loop loop)
    {
        if (construction != PatchConstruction.Plate || loop.Crossing)
            return "";
        double looser = LooserFactor * off;
        return off <= HopelessFactor * loop.Tolerance && looser <= LooserMost * loop.Diagonal
            ? $" A Tolerance of {Up(looser)} mm may be enough, if that will do; or raise MaxDegree or MaxSegments, or patch the loop in parts."
            : " Patch the loop in parts.";
    }

    // The patch accepted: valid, within the tolerance and tangent as asked, or refused with the figure; a raise said
    private static (Face, PatchReport) Finished(Measure measure, Face face, Loop loop)
    {
        var (report, outside, surfaceGaps) = measure;
        var options = loop.Options;
        double tolerance = loop.Tolerance;
        if (report.TangentAngle is { } angle && angle.Degrees > options.AngularTolerance.Degrees)
        {
            var worst = report.Edges.Select((e, i) => (e, i)).Where(x => x.e.TangentAngle is not null).MaxBy(x => x.e.TangentAngle!.Value.Degrees);
            throw NotTangent(loop.Runs.First(r => r.Index == worst.i), angle.Degrees, options, report.Construction);
        }
        if (report.CurvatureError is { Value: var bent } && !(bent <= options.CurvatureTolerance))
        {
            var worst = measure.Curvatures.MaxBy(c => c.Error);
            throw NotCurved(loop.Runs.First(r => r.Index == worst.Run), worst.Error, worst.At, worst.Patch, worst.Face, report.Construction, options.CurvatureTolerance);
        }
        var largest = report.Edges.Select((e, i) => (e, i)).MaxBy(x => x.e.Deviation.Value);
        if (largest.e.Deviation.Value > tolerance)
            throw Refusal(ModelingDiagnostics.PatchInexact, string.Create(CultureInfo.InvariantCulture,
                $"The patch's {Name(report.Construction)} is {largest.e.Deviation.Value:G3} mm off edge {largest.i + 1} of its boundary at its finest, more than its tolerance of {tolerance:G3} mm.{Looser(report.Construction, largest.e.Deviation.Value, loop)}"),
                [("deviation", largest.e.Deviation.Value), ("tolerance", tolerance), ("edge", largest.i + 1)], largest.e.Boundary);
        // Inside, a plate's face approximates the plate: off it past the tolerance there, or not known not to be, though it
        // meets its boundary (decision 3322)
        if (!(measure.Approximation <= tolerance))
            throw double.IsNaN(measure.Approximation)
                ? Refusal(ModelingDiagnostics.PatchInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The patch's {Name(report.Construction)} couldn't be checked inside against a finer approximation of its plate, so it isn't known to be within its tolerance of {tolerance:G3} mm there. Patch the loop in parts, or give it points or faces to follow."),
                    [("tolerance", tolerance)], [.. loop.Runs.Select(r => (Shape)r.Given)])
                : Refusal(ModelingDiagnostics.PatchInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The patch's {Name(report.Construction)} lies {measure.Approximation:G3} mm inside its boundary from a far finer approximation of the same plate, more than its tolerance of {tolerance:G3} mm, though it meets its boundary: its degree and segments ran out first. Raise MaxDegree or MaxSegments, or patch the loop in parts."),
                    [("deviation", measure.Approximation), ("tolerance", tolerance)], [.. loop.Runs.Select(r => (Shape)r.Given)]);
        for (int k = 0; k < report.PointDeviations.Length; k++)
        {
            if (report.PointDeviations[k] <= tolerance)
                continue;
            var point = options.Points[k];
            if (outside[k])
                throw Refusal(ModelingDiagnostics.PatchPointOutside, string.Create(CultureInfo.InvariantCulture,
                    $"Point {k + 1} asked, {Formatting.Point(point)}, lies outside the patch's loop: the surface passes {surfaceGaps[k]:G3} mm from it, but only beyond the face's boundary; the face itself is {report.PointDeviations[k]:G3} mm away. Points asked are inside the loop."),
                    [("point", k + 1), ("distance", report.PointDeviations[k])]);
            throw Refusal(ModelingDiagnostics.PatchInexact, string.Create(CultureInfo.InvariantCulture,
                $"The patch passes {report.PointDeviations[k]:G3} mm from point {k + 1} asked, {Formatting.Point(point)}, more than its tolerance of {tolerance:G3} mm."),
                [("deviation", report.PointDeviations[k]), ("tolerance", tolerance), ("point", k + 1)]);
        }
        var validation = face.Validate();
        if (!validation.IsValid)
            throw Failures.Invalid(face, validation, $"The patch's {Name(report.Construction)}");
        double own = Math.Max(1e-7, loop.Runs.Max(r => r.Given.Tolerance));
        if (largest.e.Deviation.Value > own)
            WarningLog.Raise(Raised(report, face, largest.e, largest.i, own, tolerance, measure.Responded));
        return (face, report);
    }

    // The raise said as it is: which of the patch's edges carry a tolerance raised to cover the distance, or that none does;
    // and for a plate whose response to its boundary was checked, how far inside it may be from the plate of the exact loop:
    // the response check holds that, for the bend it tries, to ResponseLimit times the boundary's deviation, an estimate
    // (decision 3325)
    private static Diagnostic Raised(PatchReport report, Face face, PatchEdgeReport edge, int index, double own, double tolerance, bool responded)
    {
        var carrying = report.Edges.Select((e, i) => (e, i)).Where(x => x.e.PatchEdge.Tolerance > own).ToList();
        string said;
        if (carrying.Count > 0)
        {
            var numbers = string.Join(", ", carrying.Select(x => (x.i + 1).ToString(CultureInfo.InvariantCulture)));
            said = string.Create(CultureInfo.InvariantCulture,
                $"the patch's edges along edge{(carrying.Count == 1 ? "" : "s")} {numbers} given carry tolerances up to {carrying.Max(x => x.e.PatchEdge.Tolerance):G3} mm to cover it, and so does everything made from them");
        }
        else
        {
            double kept = face.SubShapes<Edge>().Select(e => e.Tolerance).DefaultIfEmpty(0).Max();
            said = string.Create(CultureInfo.InvariantCulture,
                $"none of the patch's edges carries it (they keep tolerances of at most {kept:G3} mm): the distance is between the patch and the edges given, whose gaps it closed, so joining it to the faces those edges bound takes a tolerance of {edge.Deviation.Value:G3}");
        }
        double inside = ResponseLimit * edge.Deviation.Value;
        string within = responded
            ? string.Create(CultureInfo.InvariantCulture, $" Inside, the plate may be about {inside:G3} mm from the plate of the exact loop ({ResponseLimit:G2} times that distance, the most its checked response to its boundary allows, as far as that check shows), which may be more than its tolerance.")
            : "";
        var warning = Diagnostic.Warning(ModelingDiagnostics.PatchToleranceRaised, string.Create(CultureInfo.InvariantCulture,
                $"The patch's {Name(report.Construction)} is {edge.Deviation.Value:G3} mm off edge {index + 1} of its boundary, within its tolerance of {tolerance:G3} mm but more than the edge's own {own:G3}: {said}.{within}"))
            .WithValue("deviation", edge.Deviation.Value).WithValue("tolerance", tolerance).WithValue("edge", index + 1);
        if (responded)
            warning = warning.WithValue("inside", inside);
        return warning.WithShapes([edge.Boundary]);
    }

    private static string Name(PatchConstruction construction) => construction switch
    {
        PatchConstruction.Plane => "plane",
        PatchConstruction.Coons => "Coons patch",
        PatchConstruction.Quadric => "quadric surface",
        PatchConstruction.Variational => "variational surface",
        _ => "plate surface",
    };

    // ---- Measuring ----

    /// <summary>The report; for each point asked, whether it lies outside the face, and its distance from the untrimmed surface.</summary>
    private sealed record Measure(PatchReport Report, ImmutableArray<bool> Outside, ImmutableArray<double> SurfaceGaps)
    {
        /// <summary>Each edge asked curvature continuous: its index given, its largest error, where, and the two normal
        /// curvatures across it there.</summary>
        public ImmutableArray<(int Run, double Error, Point3D At, double Patch, double Face)> Curvatures { get; init; } = [];

        /// <summary>How far a plate's face lies inside from a far finer approximation of its plate (NaN if that couldn't be
        /// made); 0 until measured, which is only where the face meets its boundary.</summary>
        public double Approximation { get; init; }

        /// <summary>Whether a plate's response to its boundary bent was checked and found within ResponseLimit: then its inside
        /// is estimated within ResponseLimit times its boundary's deviation of the plate of the exact loop (decision 3325).</summary>
        public bool Responded { get; init; }

        /// <summary>The larger of the boundary's deviation and the inside's, by which rungs are compared.</summary>
        public double Off => double.IsNaN(Approximation) ? double.PositiveInfinity : Math.Max(Report.Deviation.Value, Approximation);
    }

    // The patch measured against the loop: each edge's deviation both ways, the angle to each face asked tangent, and each
    // point's distance from the face
    private static Measure? Measured(PatchConstruction construction, Face face, Loop loop)
    {
        var runs = loop.Runs;
        if (!face.ToSurface().TryGetValue(out var surface))
            return null;
        // The patch's edges, each with its 3D curve and the surface's points along its curve on the face
        var patchEdges = new List<PatchEdge>();
        foreach (var edge in face.SubShapes<Edge>())
        {
            // A seam of the surface inside the face isn't its boundary
            if (edge.IsDegenerate || edge.IsSeam(face) || !edge.TryGetCurve(out var curve, out var range) || curve is null)
                continue;
            if (!edge.CurveOnFace(face).TryGetValue(out var onFace) || onFace is not { } pcurve)
                return null;
            patchEdges.Add(new PatchEdge(edge, curve, range, pcurve.Curve, pcurve.Range));
        }
        if (patchEdges.Count == 0)
            return null;
        // Which patch edges run along which runs: each run has the patch edge nearest its middle, and each patch edge the run
        // nearest its own middle. So a run that the surface's seam or pole divides has every piece of it, and a patch edge
        // joined from several runs (a Coons patch's side) has all of them (decision 3324)
        var owner = new int[runs.Count];
        var edgesOf = new List<int>[runs.Count];
        var runsOf = new List<int>[patchEdges.Count];
        for (int k = 0; k < patchEdges.Count; k++)
            runsOf[k] = [];
        for (int i = 0; i < runs.Count; i++)
        {
            var middle = runs[i].At(0.5);
            owner[i] = Enumerable.Range(0, patchEdges.Count).MinBy(k => Distance(patchEdges[k].Curve, patchEdges[k].Range, middle));
            edgesOf[i] = [owner[i]];
            runsOf[owner[i]].Add(i);
        }
        for (int k = 0; k < patchEdges.Count; k++)
        {
            var (_, curve, range, _, _) = patchEdges[k];
            var middle = curve.Evaluate(0.5 * (range.Minimum + range.Maximum));
            int i = Enumerable.Range(0, runs.Count).MinBy(j => Distance(runs[j].Curve, runs[j].Range, middle));
            if (!runsOf[k].Contains(i))
            {
                runsOf[k].Add(i);
                edgesOf[i].Add(k);
            }
        }
        // The surface's points along each patch edge, to the nearest of the runs it runs along
        // Each on every span of its curves, the face's surface's and the runs' (decision 3573), its breaks' points kept for
        // the runs' measures
        var spans = SurfaceSpans.Of(face);
        // A foot found from the last within half the tolerance is kept (Near): a figure may overstate by that, never understate
        double accept = 0.5 * loop.Tolerance;
        // What the measures round with (decision 3515): the largest coordinate of the face's and the loop's boxes (poles). A
        // distance under a few hundred of its rounding errors is rounding, and no peak of it is sought (decision 84308)
        double scale = ToleranceSizes.Of([face, .. runs.Select(r => (Shape)r.Given)]).Extent, rounding = 1e-13 * scale;
        var faceSide = new double[patchEdges.Count];
        var edgePoints = new List<Point3D>[patchEdges.Count];
        for (int k = 0; k < patchEdges.Count; k++)
        {
            var along = runsOf[k].Select(i => runs[i]).ToList();
            var (_, edgeCurve, edgeRange, onFace, onRange) = patchEdges[k];
            var (breaks, breakPoints) = EdgeBreaks(patchEdges[k], along, spans, accept);
            var nears = along.Select(r => new Near(r.Curve, r.Range, accept)).ToList();
            edgePoints[k] = breakPoints;
            var sites = breaks.Sites();
            faceSide[k] = Largest(s =>
            {
                var uv = onFace.Evaluate(onRange.Minimum + (onRange.Maximum - onRange.Minimum) * s);
                var p = surface.Evaluate(uv.X, uv.Y);
                return nears.Min(r => r.Distance(p));
            }, sites, rounding);
            // And the patch edge's own points from the surface (PTB review 2): the surface's points measured to the nearest
            // point of the loop's edge find only a narrow tooth's flank, never its tip, where the patch edge is the given
            // curve itself. Each point's foot on the surface by Newton's steps from its curve on the face, a point of the
            // surface, so never nearer than the surface truly is
            faceSide[k] = Math.Max(faceSide[k], Largest(s =>
            {
                var uv = onFace.Evaluate(onRange.Minimum + (onRange.Maximum - onRange.Minimum) * s);
                var p = edgeCurve.Evaluate(edgeRange.Minimum + (edgeRange.Maximum - edgeRange.Minimum) * s);
                return NearestOn(surface, p, uv.X, uv.Y).DistanceTo(p);
            }, sites, rounding));
        }
        var reports = new PatchEdgeReport[runs.Count];
        double? largestAngle = null;
        // And a curvature's, run by run: the shortest span of the run's curve, the larger degree of it and the face's (decision 3515)
        int faceDegree = face.TryGetSurface(out var basis) && basis is not null ? DenseMeasure.DegreeOf(basis) : 3;
        double BentScale(Run r) => CurvatureScale(scale, loop.Diagonal, DenseMeasure.ShortestSpan(r.Curve, r.Range), Math.Max(faceDegree, DenseMeasure.DegreeOf(r.Curve)));
        var curvatures = ImmutableArray.CreateBuilder<(int, double, Point3D, double, double)>();
        for (int i = 0; i < runs.Count; i++)
        {
            var run = runs[i];
            var mine = edgesOf[i].Select(k => patchEdges[k]).ToList();
            double deviation = Math.Max(run.Moved, edgesOf[i].Max(k => faceSide[k]));
            // Parted where its own curve's knots are and where its patch edges' measures part; where asked tangent, where its
            // face's edge's do too
            var ownPoints = edgesOf[i].SelectMany(k => edgePoints[k]).ToList();
            var mineNear = mine.Select(e => new Near(e.Curve, e.Range, accept)).ToList();
            deviation = Math.Max(deviation, Largest(s => { var p = run.At(s); return mineNear.Min(e => e.Distance(p)); }, RunBreaks(run, ownPoints, accept).Sites(), rounding));
            Angle? angle = null;
            double[]? supportSites = run.Support is { } face0 ? RunBreaks(run, ownPoints.Concat(SupportPoints(face0, run.SupportEdge)), accept).Sites() : null;
            if (run.Support is { } support)
            {
                var worst = TangentAngle(run, support, face, surface, mine, loop.Diagonal, supportSites!, accept);
                angle = Angle.FromDegrees(worst);
                largestAngle = Math.Max(largestAngle ?? 0, worst);
            }
            double? bent = null;
            Point3D? bentAt = null;
            if (run.Curved && run.Support is { } curvedTo)
            {
                var (error, at, kp, kf) = CurvatureError(run, curvedTo, surface, mine, loop.Diagonal, supportSites!, accept);
                (bent, bentAt) = (error, at);
                curvatures.Add((run.Index, error, at, kp, kf));
            }
            // Measured (decisions 3483, 3516): every knot span along the measure, every local peak refined (decision 3573);
            // raised by its rounding (decision 3515): a distance by its points', a relative curvature error by theirs over
            // the loop's size (a curvature's relative rounding grows as the coordinates' magnitude over the size)
            reports[run.Index] = new PatchEdgeReport(run.Given, patchEdges[owner[i]].Edge, Figure.Measured(deviation, scale), run.Support, run.Match, angle,
                                                     bent is { } b ? Figure.Measured(b, BentScale(run)) : null, bentAt);
        }
        // Each point's distance from the face, within its boundary: a point the surface passes through only beyond the
        // boundary is outside the loop
        var points = loop.Options.Points;
        var deviations = new double[points.Length];
        var outside = new bool[points.Length];
        var gaps = new double[points.Length];
        for (int k = 0; k < points.Length; k++)
        {
            var (uv, gap) = face.ParametersOf(points[k]);
            gaps[k] = gap;
            if (face.Classify(uv).TryGetValue(out var where) && where is Containment.In or Containment.On)
            {
                deviations[k] = gap;
                continue;
            }
            deviations[k] = MeasureOperations.Distance(face, ShapeFactory.VertexAt(points[k])).TryGetValue(out var d) ? d.Value : double.PositiveInfinity;
            outside[k] = gap <= loop.Tolerance;
        }
        var report = new PatchReport(construction, loop.Sides, new AppliedTolerance(loop.Tolerance, loop.Term), reports.Aggregate(default(Figure), (most, r) => most.Max(r.Deviation)),
                                     largestAngle is { } a ? Angle.FromDegrees(a) : null, [.. reports], [.. deviations],
                                     curvatures.Count == 0 ? null : reports.Where(r => r.CurvatureError is not null).Aggregate(default(Figure), (most, r) => most.Max(r.CurvatureError!.Value)));
        return new Measure(report, [.. outside], [.. gaps]) { Curvatures = curvatures.ToImmutable() };
    }

    // The rounding scale of a curvature error relative to a part of this size (decision 3515): a curvature from second
    // derivatives on spans `span` long, of degree n, rounds by about n² ε M / span² (the second derivative's rounding over its
    // spans' length squared); relative to the curvature it is compared at, no less than one over the size, that is
    // n² M size / span². Spans as long as the part, cubic: 9 M / size
    internal static double CurvatureScale(double scale, double size, double span, int degree)
    {
        if (!(size > 0))
            return 0;
        double s = span > 0 ? Math.Min(span, size) : size;
        int n = Math.Max(2, degree);
        return n * n * scale * size / (s * s);
    }

    // One of the patch's edges, with its 3D curve and its curve on the patch's surface
    private readonly record struct PatchEdge(Edge Edge, Curve3D Curve, Interval Range, Curve2D OnFace, Interval OnRange);

    // The largest angle between the patch and the face it is asked tangent to along the run, 0 to 180°: between the patch's
    // way away from the edge across its surface and the face's continued across the edge (decision 3318). A patch folded
    // back onto the face reads 180°. Where the side either face lies on can't be told, the angle between the normals as
    // lines, 0 to 90°. The patch's normal at a point of the run is taken on the nearest of its edges along the run
    private static double TangentAngle(Run run, Face support, Face face, FaceSurface surface, List<PatchEdge> along, double size, double[] sites, double accept)
    {
        var nears = along.Select(e => new Near(e.Curve, e.Range, accept)).ToList();
        var supportNear = SupportNear(run.SupportEdge, accept);
        Vector3D? PatchNormal(Point3D p)
        {
            int nearest = along.Count == 1 ? 0 : Enumerable.Range(0, along.Count).MinBy(k => nears[k].Distance(p));
            var (_, curve, range, onFace, onRange) = along[nearest];
            var t = nears[nearest].Parameter(p);
            var uv = onFace.Evaluate(onRange.Minimum + (t - range.Minimum) / (range.Maximum - range.Minimum) * (onRange.Maximum - onRange.Minimum));
            var d = surface.Derivatives(uv.X, uv.Y, 1);
            var normal = d.DerivativeU.Cross(d.DerivativeV);
            return normal.Magnitude <= 1e-14 * Math.Max(1, d.DerivativeU.Magnitude * d.DerivativeV.Magnitude) ? null : normal.Normalized();
        }
        // Each face's side of the edge, from the run's middle
        var middle = run.At(0.5);
        var tangent = run.DirectionAt(0.5);
        int? patchSide = PatchNormal(middle) is { } np ? Inward(face, middle, np, tangent, size) : null;
        int? faceSide = NormalNear(support, run.SupportEdge, middle) is { } nf ? Inward(support, middle, nf, tangent, size) : null;
        return Largest(s =>
        {
            var p = run.At(s);
            if (PatchNormal(p) is not { } n1 || NormalNear(support, run.SupportEdge, p, supportNear) is not { } n2)
                return 0;
            if (patchSide is not { } sp || faceSide is not { } sf)
                return LineAngle(n1, n2);
            var t = run.DirectionAt(s);
            var away = n1.Cross(t) * sp;                    // into the patch
            var onward = (n2.Cross(t) * sf).Reversed();     // the face continued across the edge
            return away.Magnitude <= 1e-12 || onward.Magnitude <= 1e-12 ? LineAngle(n1, n2) : away.AngleTo(onward).Degrees;
        }, sites);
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
