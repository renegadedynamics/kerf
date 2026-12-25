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
    // where the proof fails, a fold counts if it lies in the face, and a crossing is looked for in the face. One that lies
    // past the face's boundary, but within its tolerance, leaves the patch sound: `near` then says so, as a warning
    private static Diagnostic? FillCrosses(Face face, double tolerance, out Diagnostic? near)
    {
        near = null;
        if (!Surfaces.Folds(face).TryGetValue(out var proof) || proof.Outcome == SurfaceFoldOutcome.Proved)
            return null;
        if (proof.Outcome == SurfaceFoldOutcome.Folds && proof.At is { } fold && Holds(face, fold))
            return Refused("folds over", fold);
        if (CrossingIn(face, tolerance) is not var (at, apart))
            return null;
        if (apart == 0)
            return Refused("passes through", at);
        near = Diagnostic.Warning(ModelingDiagnostics.PatchFolds, string.Create(CultureInfo.InvariantCulture,
                $"The patch comes within {apart:G2} mm of itself near {Formatting.Point(at)}, less than its tolerance of {tolerance:G3} mm. It doesn't pass through itself as made: its surface does so only past its boundary. Ask a finer Tolerance to hold it apart."))
            .WithValue("distance", apart).WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z);
        return null;

        static Diagnostic Refused(string how, Point3D at) => Diagnostic.Error(ModelingDiagnostics.PatchFolds, string.Create(CultureInfo.InvariantCulture,
                $"The patch's variational surface {how} itself at {Formatting.Point(at)}. Patch the loop in parts."))
            .WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z);
    }

    // Where the face passes through itself, 0 mm apart; or, if it is found to nowhere, where its surface does past the
    // face's boundary with the two sheets of the face no more than the tolerance from each other there, and how far that is
    // at most. From each two triangles of a grid over it that cross, by Newton's method to a point the surface has at two
    // parameters, and from there along the curve the two sheets cross in to where that lies deepest in the face. Null if
    // none is found, which a crossing smaller than the grid's cells may be
    private static (Point3D At, double Apart)? CrossingIn(Face face, double tolerance)
    {
        if (!face.ToSurface().TryGetValue(out var surface))
            return null;
        var cancel = Cancellation.Current;
        var classifier = face.ParameterClassifier();
        var (bu, bv) = surface.Bounds;
        const int n = CrossingGrid;
        double du = (bu.Maximum - bu.Minimum) / n, dv = (bv.Maximum - bv.Minimum) / n;
        var points = new Point3D[n + 1, n + 1];
        // The cells that reach into the face: those with a corner in it, and those beside them, which its boundary may cut
        // between corners
        var reach = new bool[n, n];
        for (int i = 0; i <= n; i++)
        {
            Cancellation.ThrowIfRequested(cancel);
            for (int j = 0; j <= n; j++)
            {
                double u = bu.Minimum + i * du, v = bv.Minimum + j * dv;
                points[i, j] = surface.Evaluate(u, v);
                if (!Inside(classifier, new Point2D(u, v)))
                    continue;
                for (int k = Math.Max(0, i - 2); k <= Math.Min(n - 1, i + 1); k++)
                    for (int l = Math.Max(0, j - 2); l <= Math.Min(n - 1, j + 1); l++)
                        reach[k, l] = true;
            }
        }
        // Their triangles, and the boxes of space each passes through
        var triangles = new List<(Point3D A, Point3D B, Point3D C, int I, int J)>();
        double cell = 0;
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                if (!reach[i, j])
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
        var sheets = new Sheets(face, surface, classifier, du, dv, cell);
        for (int k = 0; k < triangles.Count; k++)
        {
            if ((k & 63) == 63)
                Cancellation.ThrowIfRequested(cancel);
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
                                && sheets.Deepest(new(bu.Minimum + (i + 0.5) * du, bv.Minimum + (j + 0.5) * dv), new(bu.Minimum + (o.I + 0.5) * du, bv.Minimum + (o.J + 0.5) * dv)))
                                return sheets.Nearest;
                        }
                        held.Add(k);
                    }
        }
        return sheets.Nearest is { } nearest && nearest.Apart <= tolerance ? nearest : null;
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

    private static bool Inside(FaceParameterClassifier face, Point2D at) => face.Classify(at).TryGetValue(out var where) && where is Containment.In or Containment.On;

    // Whether p, a point of the face's surface, lies in the face
    private static bool Holds(Face face, Point3D p)
    {
        var (uv, gap) = face.ParametersOf(p);
        return gap <= 1e-6 && Inside(face.ParameterClassifier(), uv);
    }

    /// <summary>Where two sheets of a face's surface cross, and how far past the face's boundary that is.</summary>
    private sealed class Sheets
    {
        private readonly FaceSurface _surface;
        private readonly FaceParameterClassifier _classifier;
        private readonly double _du, _dv, _cell;
        // The face's boundary, in its surface's parameters
        private readonly List<Point2D[]> _boundary = [];
        // The crossings gone along already
        private readonly List<(Point2D A, Point2D B)> _seen = [];

        // A crossing is gone along by this share of a cell, for this many steps each way
        private const double Stride = 1.0 / 8;
        private const int Strides = 16;

        public Sheets(Face face, FaceSurface surface, FaceParameterClassifier classifier, double du, double dv, double cell)
        {
            (_surface, _classifier, _du, _dv, _cell) = (surface, classifier, du, dv, cell);
            foreach (var edge in face.Edges())
                if (edge.CurveOnFace(face).TryGetValue(out var on) && on is { } pcurve)
                    _boundary.Add([.. Enumerable.Range(0, 513).Select(k => pcurve.Curve.Evaluate(pcurve.Range.Minimum + (pcurve.Range.Maximum - pcurve.Range.Minimum) * k / 512))]);
        }

        /// <summary>The crossing nearest to lying in the face, and how far apart the face's sheets are there at most: 0 in it.</summary>
        public (Point3D At, double Apart)? Nearest { get; private set; }

        /// <summary>Whether the sheets crossing near a and b do so in the face: at the point found, or along the curve they
        /// cross in, a cell or two either way.</summary>
        public bool Deepest(Point2D a, Point2D b)
        {
            if (Meet(a, b) is not { } from)
                return false;
            double start = Past(from);
            if (start == 0)
                return true;
            // Too far out for what is gone along to reach in, or gone along before
            if (start > 2 * Strides * Stride * _cell || _seen.Any(s => Near(s, from) || Near((s.B, s.A), from)))
                return false;
            double stride = Stride * _cell;
            var line = new List<(Point2D A, Point2D B, double Past)> { (from.A, from.B, start) };
            for (int way = -1; way <= 1; way += 2)
            {
                var at = from;
                for (int k = 0; k < Strides; k++)
                {
                    if (Along(at, way * stride) is not { } next)
                        break;
                    at = next;
                    double past = Past(at);
                    if (past == 0)
                        return true;
                    line.Insert(way < 0 ? 0 : line.Count, (at.A, at.B, past));
                }
            }
            _seen.AddRange(line.Select(x => (x.A, x.B)));
            // Between the steps, about each least: a poke through may be far shorter than one
            for (int k = 0; k < line.Count; k++)
            {
                if ((k > 0 && line[k - 1].Past < line[k].Past) || (k + 1 < line.Count && line[k + 1].Past < line[k].Past) || line[k].Past > 2 * stride)
                    continue;
                var here = (line[k].A, line[k].B);
                double lo = k > 0 ? -stride : 0, hi = k + 1 < line.Count ? stride : 0;
                double At(double s) => s == 0 ? line[k].Past : Along(here, s) is { } there ? Past(there) : double.PositiveInfinity;
                const double golden = 0.6180339887498949;
                double x = hi - golden * (hi - lo), y = lo + golden * (hi - lo), fx = At(x), fy = At(y);
                for (int step = 0; step < 32 && hi - lo > 1e-9 * _cell; step++)
                {
                    if (fx == 0 || fy == 0)
                        return true;
                    if (fx < fy)
                    {
                        (hi, y, fy) = (y, x, fx);
                        x = hi - golden * (hi - lo);
                        fx = At(x);
                    }
                    else
                    {
                        (lo, x, fx) = (x, y, fy);
                        y = lo + golden * (hi - lo);
                        fy = At(y);
                    }
                }
            }
            return false;
        }

        private bool Near((Point2D A, Point2D B) x, (Point2D A, Point2D B) y) =>
            Math.Abs(x.A.X - y.A.X) <= _du / 4 && Math.Abs(x.A.Y - y.A.Y) <= _dv / 4 && Math.Abs(x.B.X - y.B.X) <= _du / 4 && Math.Abs(x.B.Y - y.B.Y) <= _dv / 4;

        // How far past the face's boundary the two sheets' crossing lies, both ways together: the face has a point within
        // each, so its sheets are no further apart there. 0 where both are in it
        private double Past((Point2D A, Point2D B) at)
        {
            var p = _surface.Evaluate(at.A.X, at.A.Y);
            double out1 = ToFace(at.A, p), out2 = ToFace(at.B, p);
            // Within rounding of the boundary is on it
            double past = out1 + out2 <= 1e-6 ? 0 : out1 + out2;
            if (Nearest is not { } least || past < least.Apart)
                Nearest = (p, past);
            return past;
        }

        // How far the face is from p, the surface's point at `at`, along that sheet: 0 in it, else to the point of its boundary
        // nearest in the parameters as the surface stretches them there. Not the nearest in space, which may be the other
        // sheet's
        private double ToFace(Point2D at, Point3D p)
        {
            if (Inside(_classifier, at))
                return 0;
            var d = _surface.Derivatives(at.X, at.Y, 1);
            double uu = d.DerivativeU.Dot(d.DerivativeU), uv = d.DerivativeU.Dot(d.DerivativeV), vv = d.DerivativeV.Dot(d.DerivativeV);
            double least = double.PositiveInfinity;
            var nearest = at;
            foreach (var line in _boundary)
                for (int k = 0; k + 1 < line.Length; k++)
                {
                    double x = line[k].X - at.X, y = line[k].Y - at.Y, sx = line[k + 1].X - line[k].X, sy = line[k + 1].Y - line[k].Y;
                    double length = uu * sx * sx + 2 * uv * sx * sy + vv * sy * sy, along = uu * x * sx + uv * (x * sy + y * sx) + vv * y * sy;
                    double t = length > 0 ? Math.Clamp(-along / length, 0, 1) : 0;
                    (x, y) = (x + sx * t, y + sy * t);
                    double off = uu * x * x + 2 * uv * x * y + vv * y * y;
                    if (off < least)
                        (least, nearest) = (off, new(at.X + x, at.Y + y));
                }
            return _surface.Evaluate(nearest.X, nearest.Y).DistanceTo(p);
        }

        // A way along the curve two sheets cross in, from where they do; null where they touch without crossing
        private (Point2D A, Point2D B)? Along((Point2D A, Point2D B) at, double way)
        {
            var da = _surface.Derivatives(at.A.X, at.A.Y, 1);
            var db = _surface.Derivatives(at.B.X, at.B.Y, 1);
            Vector3D na = da.DerivativeU.Cross(da.DerivativeV), nb = db.DerivativeU.Cross(db.DerivativeV);
            var along = na.Cross(nb);
            if (!(along.Magnitude > 1e-9 * na.Magnitude * nb.Magnitude))
                return null;
            along *= way / along.Magnitude;
            // The parameters' steps that go that way in space: along lies in both tangent planes
            Point2D Step(Point2D from, Vector3D u, Vector3D v, Vector3D normal)
            {
                double size = normal.Dot(normal);
                return new(from.X + along.Cross(v).Dot(normal) / size, from.Y + u.Cross(along).Dot(normal) / size);
            }
            return Meet(Step(at.A, da.DerivativeU, da.DerivativeV, na), Step(at.B, db.DerivativeU, db.DerivativeV, nb));
        }

        // The two parameters near those given at which the surface has one point, by the least steps that close the gap; null
        // unless they are more than a cell apart
        private (Point2D A, Point2D B)? Meet(Point2D a, Point2D b)
        {
            var (bu, bv) = _surface.Bounds;
            Point2D Kept(double u, double v) => new(Math.Clamp(u, bu.Minimum, bu.Maximum), Math.Clamp(v, bv.Minimum, bv.Maximum));
            (a, b) = (Kept(a.X, a.Y), Kept(b.X, b.Y));
            for (int step = 0; step < 30; step++)
            {
                var gap = _surface.Evaluate(b.X, b.Y) - _surface.Evaluate(a.X, a.Y);
                if (gap.Magnitude <= 1e-10)
                    return Math.Abs(a.X - b.X) > _du || Math.Abs(a.Y - b.Y) > _dv ? (a, b) : null;
                var da = _surface.Derivatives(a.X, a.Y, 1);
                var db = _surface.Derivatives(b.X, b.Y, 1);
                // Steps in cells, so that neither direction outweighs the other
                Vector3D[] ways = [da.DerivativeU * _du, da.DerivativeV * _dv, db.DerivativeU * -_du, db.DerivativeV * -_dv];
                Vector3D x = default, y = default, z = default;
                foreach (var w in ways)
                    (x, y, z) = (x + w * w.X, y + w * w.Y, z + w * w.Z);
                double det = x.Dot(y.Cross(z));
                if (!(Math.Abs(det) > 1e-300))
                    return null;
                var pull = new Vector3D(y.Cross(z).Dot(gap), z.Cross(x).Dot(gap), x.Cross(y).Dot(gap)) / det;
                a = Kept(a.X + ways[0].Dot(pull) * _du, a.Y + ways[1].Dot(pull) * _dv);
                b = Kept(b.X + ways[2].Dot(pull) * _du, b.Y + ways[3].Dot(pull) * _dv);
            }
            return null;
        }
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
