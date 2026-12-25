using System.Globalization;
using Kerf.Construction;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// Whether a Coons patch folds, passes through itself or turns back over itself (decision 84302): the first two proved by
/// the kernel (<see cref="Surfaces.Folds(Face, CancellationToken)"/>) and refused; the last, a sound surface that is
/// seldom the one meant, warned of.
/// </summary>
internal static partial class PatchBuilder
{
    // Turning back is looked for along this many parameter lines each way, each in at least this many steps
    private const int TurnLines = 17;
    private const int TurnSteps = 32;
    // The sheet turns back where its normal turns by this much across a strip in which its two parameter directions come
    // to less than TurnSine of square and less than half what they are on a side of it
    private const double TurnDegrees = 100;
    private const double TurnSine = 0.35;
    // and where, beyond the strip, it lies over itself closer than a half circle's ends for the way between them, 2/π
    private const double TurnGap = 2 / Math.PI;
    private const int TurnGrid = 24;
    // A crossing within a fill's face is looked for from the triangles of this grid over its surface
    private const int CrossingGrid = 96;

    // Whether the kernel proves the face neither folds nor passes through itself
    private static bool Unfolded(Face face) => Surfaces.Folds(face).TryGetValue(out var proof) && proof.Outcome == SurfaceFoldOutcome.Proved;

    // A Coons patch that folds or passes through itself, as the error; null if it is proved not to, or that isn't known,
    // which `unproved` then says
    private static Diagnostic? Crosses(Face face, Loop loop, out Diagnostic? unproved)
    {
        unproved = null;
        if (Spread(face))
            return null;
        var result = Surfaces.Folds(face);
        Shape[] edges = [.. loop.Runs.Select(r => (Shape)r.Given)];
        if (!result.TryGetValue(out var proof) || proof.Outcome == SurfaceFoldOutcome.NotProved)
        {
            unproved = Diagnostic.Warning(ModelingDiagnostics.PatchFolds, string.Create(CultureInfo.InvariantCulture,
                $"The patch's Coons patch couldn't be shown not to fold or pass through itself{(proof?.At is { } near ? $" near {Formatting.Point(near)}" : "")}: {proof?.Reason ?? "the check failed"}. Look at it before building on it.")).WithShapes(edges);
            return null;
        }
        if (proof.Outcome == SurfaceFoldOutcome.Proved)
            return null;
        var error = Diagnostic.Error(ModelingDiagnostics.PatchFolds, string.Create(CultureInfo.InvariantCulture,
            $"The Coons patch of the loop {(proof.Outcome == SurfaceFoldOutcome.Folds ? "folds over" : "passes through")} itself{(proof.At is { } at ? $" at {Formatting.Point(at)}" : "")}, and no other surface was made of the loop (the reason follows). Patch it in parts."));
        if (proof.At is { } p)
            error = error.WithValue("x", p.X).WithValue("y", p.Y).WithValue("z", p.Z);
        return error.WithShapes(edges);
    }

    // Where a fill's face folds or passes through itself, as the error; null if it isn't shown to. The kernel's proof covers
    // the surface's whole box, and a fill's runs on past its loop, where it may cross itself and leave the face sound: so
    // where the proof fails, a fold counts if it lies in the face, and a crossing is looked for in the face
    private static Diagnostic? FillCrosses(Face face, double tolerance)
    {
        if (!Surfaces.Folds(face).TryGetValue(out var proof) || proof.Outcome == SurfaceFoldOutcome.Proved)
            return null;
        bool folds = proof.Outcome == SurfaceFoldOutcome.Folds && proof.At is { } fold && Holds(face, fold, tolerance);
        if ((folds ? proof.At : CrossingIn(face, tolerance)) is not { } at)
            return null;
        return Diagnostic.Error(ModelingDiagnostics.PatchFolds, string.Create(CultureInfo.InvariantCulture,
                $"The patch's variational surface {(folds ? "folds over" : "passes through")} itself at {Formatting.Point(at)}."))
            .WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z);
    }

    // A point at which the face passes through itself, both times within it or within the tolerance of its boundary: from
    // each two triangles of a grid over it that cross, by Newton's method to a point the surface has at both parameters. Null
    // if none is found, which a crossing smaller than the grid's cells may be
    private static Point3D? CrossingIn(Face face, double tolerance)
    {
        if (!face.ToSurface().TryGetValue(out var surface))
            return null;
        var classifier = face.ParameterClassifier();
        var (bu, bv) = surface.Bounds;
        const int n = CrossingGrid;
        double du = (bu.Maximum - bu.Minimum) / n, dv = (bv.Maximum - bv.Minimum) / n;
        var points = new Point3D[n + 1, n + 1];
        var inside = new bool[n + 1, n + 1];
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
            {
                double u = bu.Minimum + i * du, v = bv.Minimum + j * dv;
                points[i, j] = surface.Evaluate(u, v);
                inside[i, j] = classifier.Classify(new Point2D(u, v)).TryGetValue(out var where) && where is Containment.In or Containment.On;
            }
        // The triangles of the cells that reach into the face, and the boxes of space each passes through
        var triangles = new List<(Point3D A, Point3D B, Point3D C, int I, int J)>();
        double cell = 0;
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                if (!inside[i, j] && !inside[i + 1, j] && !inside[i, j + 1] && !inside[i + 1, j + 1])
                    continue;
                triangles.Add((points[i, j], points[i + 1, j], points[i + 1, j + 1], i, j));
                triangles.Add((points[i, j], points[i + 1, j + 1], points[i, j + 1], i, j));
                cell += points[i, j].DistanceTo(points[i + 1, j + 1]);
            }
        cell /= Math.Max(1, triangles.Count / 2);
        if (!(cell > 0))
            return null;
        int Box(double x) => (int)Math.Floor(x / cell);
        var boxes = new Dictionary<(int, int, int), List<int>>();
        var tried = new HashSet<(int, int)>();
        for (int k = 0; k < triangles.Count; k++)
        {
            var (a, b, c, i, j) = triangles[k];
            for (int x = Box(Math.Min(a.X, Math.Min(b.X, c.X))); x <= Box(Math.Max(a.X, Math.Max(b.X, c.X))); x++)
                for (int y = Box(Math.Min(a.Y, Math.Min(b.Y, c.Y))); y <= Box(Math.Max(a.Y, Math.Max(b.Y, c.Y))); y++)
                    for (int z = Box(Math.Min(a.Z, Math.Min(b.Z, c.Z))); z <= Box(Math.Max(a.Z, Math.Max(b.Z, c.Z))); z++)
                    {
                        if (!boxes.TryGetValue((x, y, z), out var held))
                            boxes[(x, y, z)] = held = [];
                        foreach (int m in held)
                        {
                            var o = triangles[m];
                            if ((Math.Abs(o.I - i) <= 1 && Math.Abs(o.J - j) <= 1) || !tried.Add((m, k)))
                                continue;
                            if ((Cuts(a, b, c, o.A, o.B, o.C) || Cuts(o.A, o.B, o.C, a, b, c))
                                && Meeting(classifier, surface, (bu.Minimum + (i + 0.5) * du, bv.Minimum + (j + 0.5) * dv),
                                    (bu.Minimum + (o.I + 0.5) * du, bv.Minimum + (o.J + 0.5) * dv), du, dv, tolerance) is { } at)
                                return at;
                        }
                        held.Add(k);
                    }
        }
        return null;
    }

    // Whether a side of the first triangle passes through the second
    private static bool Cuts(Point3D a, Point3D b, Point3D c, Point3D p, Point3D q, Point3D r)
    {
        var normal = (q - p).Cross(r - p);
        bool Side(Point3D from, Point3D to)
        {
            double before = (from - p).Dot(normal), after = (to - p).Dot(normal);
            if (before * after >= 0)
                return false;
            var x = from + (to - from) * (before / (before - after));
            return (q - p).Cross(x - p).Dot(normal) > 0 && (r - q).Cross(x - q).Dot(normal) > 0 && (p - r).Cross(x - r).Dot(normal) > 0;
        }
        return Side(a, b) || Side(b, c) || Side(c, a);
    }

    // The point the surface has at two parameters near those given, by the least steps that close the gap; null unless both
    // are held by the face, more than a cell apart
    private static Point3D? Meeting(FaceParameterClassifier face, FaceSurface surface, (double U, double V) a, (double U, double V) b, double du, double dv, double tolerance)
    {
        var (bu, bv) = surface.Bounds;
        for (int step = 0; step < 30; step++)
        {
            Point3D p = surface.Evaluate(a.U, a.V), q = surface.Evaluate(b.U, b.V);
            var gap = q - p;
            if (gap.Magnitude <= 1e-10)
                return (Math.Abs(a.U - b.U) > du || Math.Abs(a.V - b.V) > dv) && Holds(face, surface, new Point2D(a.U, a.V), tolerance) && Holds(face, surface, new Point2D(b.U, b.V), tolerance) ? p : null;
            var da = surface.Derivatives(a.U, a.V, 1);
            var db = surface.Derivatives(b.U, b.V, 1);
            // Steps in cells, so that neither direction outweighs the other
            Vector3D[] ways = [da.DerivativeU * du, da.DerivativeV * dv, db.DerivativeU * -du, db.DerivativeV * -dv];
            Vector3D x = default, y = default, z = default;
            foreach (var w in ways)
                (x, y, z) = (x + w * w.X, y + w * w.Y, z + w * w.Z);
            double det = x.Dot(y.Cross(z));
            if (!(Math.Abs(det) > 1e-300))
                return null;
            var pull = new Vector3D(y.Cross(z).Dot(gap), z.Cross(x).Dot(gap), x.Cross(y).Dot(gap)) / det;
            a = (Math.Clamp(a.U + ways[0].Dot(pull) * du, bu.Minimum, bu.Maximum), Math.Clamp(a.V + ways[1].Dot(pull) * dv, bv.Minimum, bv.Maximum));
            b = (Math.Clamp(b.U + ways[2].Dot(pull) * du, bu.Minimum, bu.Maximum), Math.Clamp(b.V + ways[3].Dot(pull) * dv, bv.Minimum, bv.Maximum));
        }
        return null;
    }

    // Whether p, a point of the face's surface, lies in the face or within the tolerance of its boundary
    private static bool Holds(Face face, Point3D p, double tolerance)
    {
        var (uv, gap) = face.ParametersOf(p);
        return gap <= 1e-6 && face.ToSurface().TryGetValue(out var surface) && Holds(face.ParameterClassifier(), surface, uv, tolerance);
    }

    private static bool Holds(FaceParameterClassifier face, FaceSurface surface, Point2D uv, double tolerance)
    {
        bool In(Point2D at) => face.Classify(at).TryGetValue(out var where) && where is Containment.In or Containment.On;
        if (In(uv))
            return true;
        // A tolerance away along the surface, round about
        var d = surface.Derivatives(uv.X, uv.Y, 1);
        double u = d.DerivativeU.Magnitude, v = d.DerivativeV.Magnitude;
        if (!(u > 0) || !(v > 0))
            return false;
        for (int k = 0; k < 16; k++)
        {
            var (sin, cos) = Math.SinCos(k * Math.PI / 8);
            if (In(new Point2D(uv.X + tolerance * cos / u, uv.Y + tolerance * sin / v)))
                return true;
        }
        return false;
    }

    /// <summary>
    /// Whether the surface is shown by its control points alone to pass through no point twice and to fold nowhere: a cheap
    /// bound that gently curved patches meet, so that only the rest need the kernel's proof.
    /// </summary>
    /// <remarks>
    /// Along u the surface runs in the cone spanned by the differences of neighbouring control points along u, and so for v:
    /// for a B-spline, by its derivative's control points; for a rational one, where its weights are the products of a factor
    /// a row and a factor a column, because the ratio of one basis function to an earlier one never falls. Two points of the
    /// surface differ by a step along u and one along v, each a sum of directions within its cone. Where neither cone, nor
    /// its reverse, meets the other's, two such steps never cancel, and the two directions are nowhere parallel.
    /// </remarks>
    private static bool Spread(Face face)
    {
        if (!face.TryGetSurface(out var basis) || basis is not BSplineSurface surface)
            return false;
        var poles = surface.ControlPoints;
        var weights = surface.Weights;
        int nu = surface.UControlPointCount, nv = surface.VControlPointCount;
        for (int i = 1; i < nu; i++)
            for (int j = 1; j < nv; j++)
                if (Math.Abs(weights[i, j] * weights[0, 0] - weights[i, 0] * weights[0, j]) > 1e-12 * weights[i, 0] * weights[0, j])
                    return false;
        var alongU = new List<Vector3D>();
        var alongV = new List<Vector3D>();
        for (int i = 0; i < nu; i++)
            for (int j = 0; j < nv; j++)
            {
                if (i + 1 < nu)
                    alongU.Add(poles[i + 1, j] - poles[i, j]);
                if (j + 1 < nv)
                    alongV.Add(poles[i, j + 1] - poles[i, j]);
            }
        // The cones apart: a plane with all of u's on one side and v's on the other, and a plane with both on one side
        return Within(alongU, alongV, 1) && Within(alongU, alongV, -1);
    }

    // Whether some direction makes less than a right angle with every vector of the first and, taken `sign` times, of the
    // second: the shortest vector of their directions' hull, neared by Gilbert's steps, which is such a direction where
    // there is one. Not found in the steps tried, it says no
    private static bool Within(List<Vector3D> first, List<Vector3D> second, int sign)
    {
        const double margin = 1e-6;
        var directions = new List<Vector3D>(first.Count + second.Count);
        foreach (var (vectors, by) in new[] { (first, 1.0), (second, (double)sign) })
        {
            double longest = vectors.Max(d => d.Magnitude);
            foreach (var d in vectors)
            {
                // One that all but vanishes has no direction to rely on
                if (!(d.Magnitude > 1e-9 * longest))
                    return false;
                directions.Add(d * (by / d.Magnitude));
            }
        }
        var x = directions.Aggregate(new Vector3D(0, 0, 0), (sum, d) => sum + d) * (1.0 / directions.Count);
        for (int step = 0; step < 100; step++)
        {
            var worst = directions.MinBy(d => d.Dot(x));
            double size = x.Magnitude;
            if (worst.Dot(x) > margin * size)
                return true;
            if (!(size > margin))
                return false;
            var way = worst - x;
            x += way * Math.Clamp(-x.Dot(way) / way.Dot(way), 0, 1);
        }
        return false;
    }

    // The warning where a Coons patch, sound though it is, turns back over itself, as one does past a corner that turns in
    private static Diagnostic? TurnsBack(Face face, Loop loop)
    {
        if (!face.ToSurface().TryGetValue(out var surface))
            return null;
        var (us, vs) = surface.Bounds;
        double U(double u) => us.Minimum + (us.Maximum - us.Minimum) * u;
        double V(double v) => vs.Minimum + (vs.Maximum - vs.Minimum) * v;
        (Vector3D Du, Vector3D Dv) Slopes(double u, double v)
        {
            var d = surface.Derivatives(U(u), V(v), 1);
            return (d.DerivativeU * (us.Maximum - us.Minimum), d.DerivativeV * (vs.Maximum - vs.Minimum));
        }
        if (SharpestTurn(Slopes) is not var (sine, _, _, degrees)
            || Doubled((u, v) => surface.Evaluate(U(u), V(v)), Slopes, 2 * sine) is not var (gap, at))
            return null;
        return Diagnostic.Warning(ModelingDiagnostics.PatchFolds, string.Create(CultureInfo.InvariantCulture,
                $"The patch's Coons patch turns back over itself: its normal turns {degrees:F0}° across a narrow strip, and at {Formatting.Point(at)} it lies {gap:G3} mm over itself. It doesn't touch itself, but runs past its boundary, as a loop's corner that turns in makes it. Patch the loop in parts, from that corner."))
            .WithValue("angle", degrees).WithValue("distance", gap).WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z)
            .WithShapes([.. loop.Runs.Select(r => (Shape)r.Given)]);
    }

    private readonly record struct TurnPoint(double X, Vector3D Along, Vector3D Normal, double Sine, double Turned);

    // The turn across the narrowest strip along the parameter lines: the sine of the angle between the derivatives at its
    // middle, where, and the normal's turn about the line across it, in degrees; null if none is a turn back. The turn is
    // the normal's about the line's own direction, against the normal carried along it without turning, so a line that
    // itself winds round (a wrap, a bowl) turns nothing
    private static (double Sine, double U, double V, double Degrees)? SharpestTurn(Func<double, double, (Vector3D Du, Vector3D Dv)> slopes)
    {
        (double, double, double, double)? sharpest = null;
        double least = TurnSine;
        var line = new List<TurnPoint>();
        for (int way = 0; way < 2; way++)
            for (int l = 0; l < TurnLines; l++)
            {
                double across = (double)l / (TurnLines - 1);
                TurnPoint? At(double x)
                {
                    var (along, other) = way == 0 ? slopes(x, across) : slopes(across, x);
                    double size = along.Magnitude * other.Magnitude;
                    var normal = along.Cross(other);
                    return size > 0 && normal.Magnitude > 1e-14 * size ? new TurnPoint(x, along.Normalized(), normal.Normalized(), normal.Magnitude / size, 0) : null;
                }
                void Add(TurnPoint from, TurnPoint to, int depth)
                {
                    double turn = TurnAbout(from.Along, from.Normal, to.Along, to.Normal);
                    if ((Math.Abs(turn) > 0.35 || from.Along.Dot(to.Along) < 0.9) && depth < 14 && At((from.X + to.X) / 2) is { } middle)
                    {
                        Add(from, middle, depth + 1);
                        Add(middle, to, depth + 1);
                        return;
                    }
                    line.Add(to with { Turned = line[^1].Turned + turn });
                }
                line.Clear();
                // A line with no normal somewhere (a corner's point) is left out: the kernel's proof answers for it
                if (At(0) is not { } previous)
                    continue;
                line.Add(previous);
                bool whole = true;
                for (int k = 1; k <= TurnSteps && whole; k++)
                {
                    if (At((double)k / TurnSteps) is { } next)
                    {
                        Add(previous, next, 0);
                        previous = next;
                    }
                    else
                        whole = false;
                }
                if (!whole)
                    continue;
                for (int k = 0; k < line.Count; k++)
                {
                    double sine = line[k].Sine;
                    if (sine >= least || (k > 0 && line[k - 1].Sine < sine) || (k + 1 < line.Count && line[k + 1].Sine < sine))
                        continue;
                    int a = k, b = k;
                    while (a > 0 && line[a].Sine < 2 * sine)
                        a--;
                    while (b < line.Count - 1 && line[b].Sine < 2 * sine)
                        b++;
                    double turned = Math.Abs(line[b].Turned - line[a].Turned) * 180 / Math.PI;
                    // A dip, not a slope: well out of it on one side and a little on the other, where the boundary may cut it
                    if (turned < TurnDegrees || Math.Max(line[a].Sine, line[b].Sine) < 1.999 * sine || Math.Min(line[a].Sine, line[b].Sine) < 1.15 * sine)
                        continue;
                    least = sine;
                    sharpest = way == 0 ? (sine, line[k].X, across, turned) : (sine, across, line[k].X, turned);
                }
            }
        return sharpest;
    }

    // The turn from normal n0 to n1 about a line whose direction goes from t0 to t1, n0 carried by the least rotation
    private static double TurnAbout(Vector3D t0, Vector3D n0, Vector3D t1, Vector3D n1)
    {
        var axis = t0.Cross(t1);
        double sine = axis.Magnitude, cosine = t0.Dot(t1);
        var carried = n0;
        if (sine > 1e-12)
        {
            axis *= 1 / sine;
            carried = n0 * cosine + axis.Cross(n0) * sine + axis * (axis.Dot(n0) * (1 - cosine));
        }
        return Math.Atan2(carried.Cross(n1).Dot(t1), carried.Dot(n1));
    }

    // Where the sheet lies over itself across a strip whose derivatives come to `sine` or less: from a grid's points along
    // their normals to the grid's triangles facing the other way, nearer than TurnGap of the way between along the sheet,
    // that way running through the strip. The least gap by that measure, and the point; null if none
    private static (double Gap, Point3D At)? Doubled(Func<double, double, Point3D> point, Func<double, double, (Vector3D Du, Vector3D Dv)> slopes, double sine)
    {
        const int n = TurnGrid;
        var grid = new Point3D[n + 1, n + 1];
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
                grid[i, j] = point((double)i / n, (double)j / n);
        (double Gap, Point3D At)? found = null;
        double least = TurnGap;
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
            {
                var (du, dv) = slopes((double)i / n, (double)j / n);
                var normal = du.Cross(dv);
                if (!(normal.Magnitude > 0))
                    continue;
                normal = normal.Normalized();
                var p = grid[i, j];
                for (int k = 0; k < n; k++)
                    for (int l = 0; l < n; l++)
                        for (int half = 0; half < 2; half++)
                        {
                            Point3D a = grid[k, l], b = half == 0 ? grid[k + 1, l] : grid[k + 1, l + 1], c = half == 0 ? grid[k + 1, l + 1] : grid[k, l + 1];
                            var m = (b - a).Cross(c - a);
                            double facing = normal.Dot(m);
                            if (!(facing < -0.5 * m.Magnitude))
                                continue;
                            double gap = (a - p).Dot(m) / facing;
                            var q = p + normal * gap;
                            if ((b - a).Cross(q - a).Dot(m) < 0 || (c - b).Cross(q - b).Dot(m) < 0 || (a - c).Cross(q - c).Dot(m) < 0)
                                continue;
                            const int steps = 16;
                            double way = 0, narrowest = 1;
                            var last = p;
                            for (int s = 1; s <= steps; s++)
                            {
                                double u = (i + (k + 0.5 - i) * s / steps) / n, v = (j + (l + 0.5 - j) * s / steps) / n;
                                var next = point(u, v);
                                way += next.DistanceTo(last);
                                last = next;
                                var (su, sv) = slopes(u, v);
                                double size = su.Magnitude * sv.Magnitude;
                                if (size > 0)
                                    narrowest = Math.Min(narrowest, su.Cross(sv).Magnitude / size);
                            }
                            if (way > 0 && narrowest <= sine && Math.Abs(gap) < least * way)
                                (least, found) = (Math.Abs(gap) / way, (Math.Abs(gap), p));
                        }
            }
        return found;
    }
}
