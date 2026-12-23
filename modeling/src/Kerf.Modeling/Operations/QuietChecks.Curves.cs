namespace Kerf.Modeling;

internal static partial class QuietChecks
{
    /// <summary>
    /// Notes that a spline through two points with a tangent at one alone stands still at the other: its derivative is zero there,
    /// so a derivative asked for there is no use (decision 83503). A note, as the curve is sound, and TangentAt right there.
    /// </summary>
    internal static void SplineEnds(IReadOnlyList<SplinePoint> points, bool periodic)
    {
        if (periodic || points.Count != 2)
            return;
        bool first = !points[0].Tangents.IsDefaultOrEmpty, last = !points[1].Tangents.IsDefaultOrEmpty;
        if (first == last)
            return;
        int free = first ? 1 : 0;
        var at = points[free].Point;
        WarningLog.Raise(Diagnostic.Info(ModelingDiagnostics.SplineEndStops,
                Text($"The spline has a tangent at one of its two points alone, so it comes to a stop at the other, at {Formatting.Point(at)}: its derivative is zero there, though TangentAt gives the way it runs to that end. Give a tangent there too for a curve that arrives at speed, or a third point."))
            .WithValue("point", free));
    }

    // ---- curves connected end to end ----

    /// <summary>
    /// Warns of curves given to <c>ConnectEdges</c> that make no one chain: one given twice, or three ends or more at a point,
    /// where which two are joined depends on the order given (decision 83503).
    /// </summary>
    internal static void Connected(IReadOnlyList<Edge> edges, double tolerance)
    {
        double within = Math.Max(tolerance, 1e-9), cell = 2 * within;
        var cells = new Dictionary<(double, double, double), List<int>>();
        var places = new List<Point3D>();
        int Place(Point3D p)
        {
            var key = (Math.Floor(p.X / cell), Math.Floor(p.Y / cell), Math.Floor(p.Z / cell));
            for (int i = -1; i <= 1; i++)
                for (int j = -1; j <= 1; j++)
                    for (int k = -1; k <= 1; k++)
                        if (cells.TryGetValue((key.Item1 + i, key.Item2 + j, key.Item3 + k), out var near))
                            foreach (int n in near)
                                if (places[n].DistanceTo(p) <= within)
                                    return n;
            places.Add(p);
            if (!cells.TryGetValue(key, out var there))
                cells[key] = there = [];
            there.Add(places.Count - 1);
            return places.Count - 1;
        }

        var between = new Dictionary<(int, int), List<(Edge Edge, Curve3D Curve, Interval Range)>>();
        var ends = new Dictionary<int, List<Edge>>();
        var repeated = new List<Edge>();
        foreach (var edge in edges)
        {
            if (edge.IsEmpty || !edge.TryGetCurve(out var curve, out var range))
                continue;
            int a = Place(curve.Evaluate(range.Minimum)), b = Place(curve.Evaluate(range.Maximum));
            var key = a <= b ? (a, b) : (b, a);
            if (!between.TryGetValue(key, out var same))
                between[key] = same = [];
            if (same.Any(s => s.Edge.IsSame(edge) || Lies(edge, s.Edge, within)))
            {
                repeated.Add(edge);
                continue;
            }
            same.Add((edge, curve, range));
            // One shorter than the tolerance has both its ends at the one place, and is no branch of the two it joins
            if (a == b && edge.Length <= 2 * within)
                continue;
            foreach (int end in new[] { a, b })
            {
                if (!ends.TryGetValue(end, out var list))
                    ends[end] = list = [];
                list.Add(edge);
            }
        }
        if (repeated.Count > 0)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.EdgesRepeated,
                    Text($"{(repeated.Count == 1 ? "An edge lies" : $"{repeated.Count} edges lie")} along another of those given to connect, so a wire may run there and back, or hold it twice. Give each edge once."))
                .WithValue("count", repeated.Count).WithShapes([.. repeated.Select(e => (Shape)e)]));
        var branches = ends.Where(e => e.Value.Count > 2).ToList();
        if (branches.Count == 0)
            return;
        var at = places[branches[0].Key];
        WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.EdgesBranch,
                Text($"{branches[0].Value.Count} edges end at {Formatting.Point(at)}{(branches.Count == 1 ? "" : Text($", and more than two at {branches.Count - 1} other points"))}, where a wire goes on along one of them alone: which it is depends on the order they are given in. Connect the edges of each wire on their own."))
            .WithValue("count", branches.Count).WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z)
            .WithShapes([.. branches[0].Value.Distinct(ShapeComparer<Edge>.Same).Select(e => (Shape)e)]));
    }

    // Whether two edges with the same ends run through the same places, one way or the other
    private static bool Lies(Edge a, Edge b, double within)
    {
        within = Math.Max(within, Constants.Tolerance);
        bool Along(bool backwards) => new[] { 0.13, 0.31, 0.5, 0.77 }.All(t => a.PositionAt(t).DistanceTo(b.PositionAt(backwards ? 1 - t : t)) <= within);
        return Math.Abs(a.Length - b.Length) <= 4 * within && (Along(false) || Along(true));
    }

    // ---- a trace ----

    /// <summary>
    /// Warns where a trace's faces don't lie in one plane (decision 83503): the line that is swept lies in the workplane's
    /// plane, so along a path that leaves the plane it starts in with that line, the faces turn out of it. A straight line
    /// is flat whichever way it runs.
    /// </summary>
    internal static void TraceFlat(Wire path, Edge pen)
    {
        var start = path.PositionAt(0);
        var points = path.Edges().SelectMany(e => Enumerable.Range(0, 9).Select(i => e.PositionAt(i / 8.0))).ToList();
        var across = pen.PositionAt(1) - pen.PositionAt(0);
        var along = path.TangentAt(0);
        var square = along.Cross(across);
        if (!(square.Magnitude > 0))
            return;
        square = square.Normalized();
        double size = points.Max(p => p.DistanceTo(start));
        var worst = points.MaxBy(p => Math.Abs((p - start).Dot(square)));
        double off = Math.Abs((worst - start).Dot(square));
        if (off <= Math.Max(1e-5, 1e-6 * size))
            return;
        WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.TraceNotFlat,
                Text($"The line traced leaves the plane its width starts in by {off:G4}, at {Formatting.Point(worst)}, so its faces don't lie in one plane and are no flat sketch. Trace each flat part on its own, or trace the line flat and place the sketch."))
            .WithValue("distance", off).WithShapes(path));
    }

    // ---- a polyline ----

    // The most pairs of segments compared: past it a polyline is long enough that the rest is left unsaid
    private const long MostPairs = 20_000_000;

    /// <summary>Warns where a polyline doubles back along itself, or crosses or touches itself (decision 83503).</summary>
    internal static void PolylineClear(IReadOnlyList<Point3D> points, bool closed)
    {
        double tolerance = Constants.Tolerance;
        int n = points.Count - 1;
        // The same rule as the polyline's own: closed by hand or by the option, its last segment meets its first
        bool meets = n > 1 && (closed || points[0].DistanceTo(points[n]) <= 1e-5);
        if (closed && points[0].DistanceTo(points[n]) > 1e-5)
            n++;
        Point3D At(int i) => points[i % points.Count];
        void Say(int a, int b, Point3D at, string how) =>
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.PolylineCrossesItself,
                    Text($"The polyline {how}: its segments {a} and {b}, from 0, meet at {Formatting.Point(at)}. A face made from it, or a sweep along it, would be wrong there; Trace, which fuses its strokes, is right."))
                .WithValue("first", a).WithValue("second", b).WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z));

        for (int i = 0; i < n; i++)
        {
            if (i == n - 1 && !meets)
                break;
            int next = (i + 1) % n;
            if (next == i || (n == 2 && i == 1))
                break;
            var corner = At(i + 1);
            Vector3D back = At(i) - corner, on = At(next + 1) - corner;
            double reach = Math.Min(back.Magnitude, on.Magnitude);
            if (reach > tolerance && back.Dot(on) > 0 && (back / back.Magnitude * reach - on / on.Magnitude * reach).Magnitude <= tolerance)
            {
                Say(Math.Min(i, next), Math.Max(i, next), corner, "doubles back along itself");
                return;
            }
        }

        // The others by a sweep along a way that few of them share, their boxes compared first
        var (low, high) = Boxes(points, n);
        var order = new int[n];
        for (int i = 0; i < n; i++)
            order[i] = i;
        Array.Sort([.. low[0]], order);
        // In the order swept, the segments' boxes next to each other in memory
        var box = new double[6 * n];
        for (int i = 0; i < n; i++)
            for (int k = 0; k < 3; k++)
                (box[6 * i + 2 * k], box[6 * i + 2 * k + 1]) = (low[k][order[i]] - tolerance, high[k][order[i]]);
        long pairs = 0;
        for (int i = 0; i < n; i++)
        {
            double end = box[6 * i + 1], low1 = box[6 * i + 2], high1 = box[6 * i + 3], low2 = box[6 * i + 4], high2 = box[6 * i + 5];
            for (int j = i + 1; j < n && box[6 * j] <= end; j++)
            {
                if (++pairs > MostPairs)
                    return;
                if (box[6 * j + 2] > high1 || box[6 * j + 3] < low1 || box[6 * j + 4] > high2 || box[6 * j + 5] < low2)
                    continue;
                int a = Math.Min(order[i], order[j]), b = Math.Max(order[i], order[j]);
                if (b - a == 1 || (meets && a == 0 && b == n - 1))
                    continue;
                if (Meeting(At(a), At(a + 1), At(b), At(b + 1), tolerance) is { } at)
                {
                    Say(a, b, at, "crosses or touches itself");
                    return;
                }
            }
        }
    }

    // The segments' extents along three square directions, the first the one along which the fewest overlap: of the axes, or
    // square to the longest segment, as the lines of a hatch lie side by side whichever way they run
    private static (double[][] Low, double[][] High) Boxes(IReadOnlyList<Point3D> points, int n)
    {
        (double[][] Low, double[][] High) Along(Vector3D first, Vector3D second, Vector3D third)
        {
            Vector3D[] ways = [first, second, third];
            double[][] low = [new double[n], new double[n], new double[n]], high = [new double[n], new double[n], new double[n]];
            var origin = points[0];
            for (int k = 0; k < 3; k++)
            {
                double from = 0;
                for (int i = 0; i < n; i++)
                {
                    double to = (points[(i + 1) % points.Count] - origin).Dot(ways[k]);
                    (low[k][i], high[k][i]) = from < to ? (from, to) : (to, from);
                    from = to;
                }
            }
            return (low, high);
        }

        // How many pairs overlap: for each, those that start before it ends, less those that start before it
        static long Overlapping(double[] low, double[] high)
        {
            double[] starts = [.. low], ends = [.. high];
            Array.Sort(starts);
            Array.Sort(ends);
            long count = 0;
            for (int i = 0, k = 0; i < ends.Length; i++)
            {
                while (k < starts.Length && starts[k] <= ends[i])
                    k++;
                count += k - i - 1;
            }
            return count;
        }

        var best = Along(new(1, 0, 0), new(0, 1, 0), new(0, 0, 1));
        long fewest = Overlapping(best.Low[0], best.High[0]);
        for (int k = 1; k < 3; k++)
            if (Overlapping(best.Low[k], best.High[k]) is var count && count < fewest)
            {
                fewest = count;
                (best.Low[0], best.Low[k], best.High[0], best.High[k]) = (best.Low[k], best.Low[0], best.High[k], best.High[0]);
            }
        if (fewest <= 16L * n)
            return best;

        Vector3D longest = default;
        for (int i = 0; i < n; i++)
            if (points[(i + 1) % points.Count] - points[i] is var segment && segment.Magnitude > longest.Magnitude)
                longest = segment;
        longest = longest.Normalized();
        Vector3D across = default;
        foreach (var p in points)
            if (p - points[0] is var off && off - longest * off.Dot(longest) is var aside && aside.Magnitude > across.Magnitude)
                across = aside;
        if (!(across.Magnitude > 0))
            return best;
        across = (across - longest * across.Dot(longest)).Normalized();
        var turned = Along(across, longest, longest.Cross(across));
        return Overlapping(turned.Low[0], turned.High[0]) < fewest ? turned : best;
    }

    // The point where two segments come within the tolerance of each other, or null
    private static Point3D? Meeting(Point3D p0, Point3D p1, Point3D q0, Point3D q1, double tolerance)
    {
        Vector3D d1 = p1 - p0, d2 = q1 - q0, r = p0 - q0;
        double a = d1.Dot(d1), e = d2.Dot(d2), f = d2.Dot(r), c = d1.Dot(r), b = d1.Dot(d2);
        double denominator = a * e - b * b;
        // Nearly parallel segments are nearest at an end of one of them, which the clamps below find from s = 0 or 1
        foreach (double from in denominator > 1e-12 * a * e ? [Math.Clamp((b * f - c * e) / denominator, 0, 1)] : new[] { 0.0, 1.0 })
        {
            double t = Math.Clamp((b * from + f) / e, 0, 1);
            double s = Math.Clamp((b * t - c) / a, 0, 1);
            var at = p0 + d1 * s;
            if (at.DistanceTo(q0 + d2 * t) <= tolerance)
                return at;
        }
        return null;
    }
}
