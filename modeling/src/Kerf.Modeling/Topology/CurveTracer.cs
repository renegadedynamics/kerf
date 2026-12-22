using System.Collections.Immutable;
using System.Globalization;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// The work of <see cref="ProjectedCurve"/> and <see cref="SectionCurve"/> (decisions 94701 to 94705): a curve's points
/// projected one by one and the projection traced along it into branches, one chosen, fitted piece by piece and measured
/// against the true projection found afresh; and two faces' section from the kernel, its pieces joined into branches, one
/// chosen and measured against both surfaces.
/// </summary>
internal static class CurveTracer
{
    // The most jumps the fit may find and send back to the tracing
    private const int MostJumps = 64;
    // Samples along each edge of the given curve to start with
    private const int StartSamples = 32;
    // A stretch of the curve is split no finer than this share of one edge's parameter
    private const double FinestShare = 1e-11;
    // The most points projected while tracing, and the most a branch's fit may pass through
    private const int MostSamples = 40_000, MostFitPoints = 8_000;
    // A link between two neighboring projected points moving this many times further than the curve's points is looked at
    // more closely (a jump, or a projection at a grazing angle)
    private const double Steep = 16;
    // Two branches whose nearest points to the Near point are within this share of the size of each other are a tie
    private const double TieShare = 1e-9;
    // A curve within this share of its size (or of 1 mm) of the true one is exact: rounding
    private const double RoundingShare = 1e-10;
    // Faces whose normals are within this sine of each other at every point of a curve where they meet are tangent there;
    // the kernel's answer is taken only where they are within the closed-form one
    private const double TangentSine = 1e-3, ClosedFormSine = 1e-9;
    // Each part of a fit's measure (between two of its points, or a knot of the curve or face) is sampled at this many
    // points at least, every local largest then refined (decision 98702)
    private const int MeasureSteps = 8;
    // A measured peak's place is found to this share of its bracket (decision 98702), what it could still rise there added
    // to its figure, where each point measured is a projection or a Newton point on two surfaces
    private const double PeakPrecision = 1e-6;
    // Peaks sampled under this share of the largest are refined coarsely first, fully only where they climb past it
    // (decision 98702: every peak refined; the share only orders the cost)
    private const double PeakShare = 0.25;
    // Two surfaces this share of the size (or of 1 mm) apart are one: rounding
    private const double OneSurfaceShare = 1e-11;
    // Points measured evenly along each piece of a section, besides every knot span's (decision 98702)
    private const int SectionChecks = 128;
    // A projection line's point within this of a face's boundary is on it: finer than the kernel's 1e-7, since a point taken
    // on a face's surface extended past its edge by that much is off the true projection by as much times the slope
    private const double OnFace = 1e-9;

    /// <summary>A projection asked for, checked as a caller could check it.</summary>
    internal sealed record ProjectionRequest(Edge[] Curve, Face[] Onto, Vector3D? Direction, Point3D? Near, double? Tolerance,
                                             ProjectionOptions Options, Shape[] Given);

    /// <summary>A section asked for: two faces, or two views (<see cref="Views"/> set).</summary>
    internal sealed record SectionRequest(Face A, Face B, ProjectionRequest? Views, SectionCurveOptions Options);

    // ---- Requests ----

    internal static ProjectionRequest Projection(IShape curve, IEnumerable<Face> onto, ProjectionOptions options)
    {
        LayerArgumentNullException.ThrowIfNull(options);
        var edges = CurveEdges(curve, nameof(curve));
        LayerArgumentNullException.ThrowIfNull(onto);
        var faces = new List<Face>();
        foreach (var face in onto)
        {
            if (face.IsDefault || face.IsEmpty)
                throw new LayerArgumentException($"Face {faces.Count + 1} to project onto is empty.", nameof(onto));
            faces.Add(face);
        }
        if (faces.Count == 0)
            throw new LayerArgumentException("No face was given to project onto.", nameof(onto));
        if (options.Direction is { } d && (!double.IsFinite(d.X) || !double.IsFinite(d.Y) || !double.IsFinite(d.Z) || !(d.Magnitude > 0)))
            throw new LayerArgumentException("The direction to project along must be finite and have a length.", nameof(options));
        CheckCommon(options.Near, options.Tolerance, nameof(options));
        return new ProjectionRequest(edges, [.. faces], options.Direction, options.Near, options.Tolerance, options,
                                     [curve.AsShape(), .. faces.Select(f => (Shape)f)]);
    }

    internal static SectionRequest Section(Face a, Face b, SectionCurveOptions options)
    {
        LayerArgumentNullException.ThrowIfNull(options);
        if (a.IsDefault || a.IsEmpty)
            throw new LayerArgumentException("The first face is empty.", nameof(a));
        if (b.IsDefault || b.IsEmpty)
            throw new LayerArgumentException("The second face is empty.", nameof(b));
        CheckCommon(options.Near, options.Tolerance, nameof(options));
        return new SectionRequest(a, b, null, options);
    }

    internal static SectionRequest Views(IShape curveA, Vector3D directionA, IShape curveB, Vector3D directionB, SectionCurveOptions options)
    {
        LayerArgumentNullException.ThrowIfNull(options);
        var a = CurveEdges(curveA, nameof(curveA));
        var b = CurveEdges(curveB, nameof(curveB));
        var da = Unit(directionA, nameof(directionA));
        var db = Unit(directionB, nameof(directionB));
        if (!(da.Cross(db).Magnitude > 1e-9))
            throw new LayerArgumentException("The two views' directions lie along each other, so the curves seen along them don't fix a curve between them.", nameof(directionB));
        CheckCommon(options.Near, options.Tolerance, nameof(options));
        // The second curve swept both ways along its direction, far enough to take in both curves seen from any side
        var points = a.Concat(b).SelectMany(e => Samples(e, 8)).ToList();
        double reach = 2 * Diagonal(points) + 1;
        // An edge of the second curve seen end on (a line along its view's direction) sweeps no surface
        for (int i = 0; i < b.Length; i++)
        {
            var seen = Samples(b[i], 16).Select(p => p - db * (p - Point3D.Origin).Dot(db)).ToList();
            if (seen.Max(p => (p - seen[0]).Magnitude) <= 1e-9 * Math.Max(1, reach))
                throw new LayerArgumentException(string.Create(CultureInfo.InvariantCulture,
                    $"The second curve is seen end on: its edge {i + 1} runs along the second view's direction, so it shows as a point in that view and sweeps no surface."), nameof(curveB));
        }
        var faces = new Face[b.Length];
        for (int i = 0; i < b.Length; i++)
        {
            var c = b[i].AsCurve();
            if (c.TryGetLine(out _))
            {
                // A line swept is a plane, met far faster than its sweep: the parallelogram its ends sweep
                Point3D p0 = b[i].StartPoint(), p1 = b[i].EndPoint();
                var along = (p1 - p0) * (1 / (p1 - p0).Magnitude);
                var normal = along.Cross(db);
                var plane = new Plane3D(new CoordinateSystem(p0, new Direction3D(normal.X, normal.Y, normal.Z), new Direction3D(along.X, along.Y, along.Z)));
                var sweep = db * reach;
                var outline = Failures.Get(ShapeFactory.Polygon([p0 - sweep, p1 - sweep, p1 + sweep, p0 + sweep], closed: true), () => "the second view's line swept");
                faces[i] = Failures.Get(ShapeFactory.FromPlane(plane, outline), () => "the second view's line swept along its direction");
                continue;
            }
            var swept = new ExtrusionSurface(Trimmed(b[i]), new Direction3D(db.X, db.Y, db.Z));
            faces[i] = Failures.Get(Face.FromSurface(swept, (c.Range, new Interval(-reach, reach))), () => "the second view's curve swept along its direction");
        }
        var projection = new ProjectionRequest(a, faces, da, options.Near, options.Tolerance, ProjectionOptions.Default,
                                               [curveA.AsShape(), curveB.AsShape()]);
        return new SectionRequest(default, default, projection, options);
    }

    private static Curve3D Trimmed(Edge edge)
    {
        if (!edge.TryGetCurve(out var curve, out var range) || curve is null)
            throw new LayerArgumentException("An edge of the second view's curve has no 3D curve.", "curveB");
        return new TrimmedCurve3D(curve, range.Minimum, range.Maximum);
    }

    private static Vector3D Unit(Vector3D d, string name)
    {
        if (!double.IsFinite(d.X) || !double.IsFinite(d.Y) || !double.IsFinite(d.Z) || !(d.Magnitude > 0))
            throw new LayerArgumentException("A view's direction must be finite and have a length.", name);
        return d * (1 / d.Magnitude);
    }

    private static void CheckCommon(Point3D? near, double? tolerance, string name)
    {
        if (near is { } p && (!double.IsFinite(p.X) || !double.IsFinite(p.Y) || !double.IsFinite(p.Z)))
            throw new LayerArgumentException("The near point must be finite.", name);
        if (tolerance is { } t && (!(t > 0) || !double.IsFinite(t)))
            throw new LayerArgumentException(string.Create(CultureInfo.InvariantCulture, $"The tolerance must be positive and finite, not {t}."), name);
    }

    // A curve given: its edges in order, each as it runs along the curve
    private static Edge[] CurveEdges(IShape curve, string name)
    {
        LayerArgumentNullException.ThrowIfNull(curve, name);
        var shape = curve.AsShape();
        if (shape.IsDefault || shape.IsEmpty)
            throw new LayerArgumentException("The curve is empty.", name);
        if (shape.Type == ShapeKind.Compound)
        {
            var wires = shape.SubShapes<Wire>().ToList();
            var edges = shape.SubShapes<Edge>().ToList();
            if (shape.SubShapes<Face>().Any() || !(edges.Count == 1 || wires.Count == 1 && wires[0].SubShapes<Edge>().Count() == edges.Count))
                throw new LayerArgumentException($"The curve must be one edge or one wire, not a compound of {edges.Count} edges.", name);
            shape = edges.Count == 1 ? edges[0] : wires[0];
        }
        if (shape.Type == ShapeKind.Edge)
        {
            var edge = (Edge)shape;
            if (edge.IsDegenerate)
                throw new LayerArgumentException("The curve is a degenerate edge, with no length.", name);
            return [edge];
        }
        if (shape.Type != ShapeKind.Wire)
            throw new LayerArgumentException($"The curve must be an edge, a wire or a curve object, not a {TopoUtil.KindName(shape)}.", name);
        var wire = (Wire)shape;
        var all = wire.SubShapes<Edge>().Where(e => !e.IsDegenerate).Count();
        var ordered = Failures.Get(wire.OrderedEdges(), () => "the curve's edges in order").Where(e => !e.IsDegenerate).ToArray();
        if (ordered.Length == 0 || ordered.Length != all)
            throw new LayerArgumentException("The curve's wire branches: its edges don't run one after another.", name);
        return ordered;
    }

    private static IEnumerable<Point3D> Samples(Edge edge, int n)
    {
        var c = edge.AsCurve();
        for (int i = 0; i <= n; i++)
            yield return c.Evaluate(c.Range.Minimum + (c.Range.Maximum - c.Range.Minimum) * i / n);
    }

    private static double Diagonal(IEnumerable<Point3D> points)
    {
        var box = BoundingBox.Empty;
        foreach (var p in points)
            box = box.Including(p);
        return box.IsEmpty ? 0 : box.Size.Magnitude;
    }

    // The tolerance asked, as given; by default the curve rule's: 1e-5 of the size, at least 1e-6 and the numeric floor, no
    // ceiling (decision 97804), the size and extent from the box of what is given
    // The curve rule's default for what lies in the box, not stated
    private static double RuleDefault(BoundingBox box)
    {
        var (size, extent) = ToleranceSizes.Of(box);
        return ModelingTolerances.Current.Curve.Apply(size, double.PositiveInfinity, extent).Value;
    }

    private static AppliedTolerance Applied(double? asked, BoundingBox box)
    {
        var (size, extent) = ToleranceSizes.Of(box);
        // Said once the curve states its deviation (decision 99101)
        return ToleranceSizes.Applied(asked, ModelingTolerances.Current.Curve, "curve", size, double.PositiveInfinity, extent, state: false, judged: true);
    }

    private static BoundingBox BoxOf(IEnumerable<Point3D> points)
    {
        var box = BoundingBox.Empty;
        foreach (var p in points)
            box = box.Including(p);
        return box;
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

    private static (string, double)[] At(Point3D p, params (string, double)[] values) => [.. values, ("x", p.X), ("y", p.Y), ("z", p.Z)];

    // ---- The given curve ----

    /// <summary>The given curve as one parameter t from 0 to the number of edges, each edge's own parameter scaled to one
    /// unit and turned the way the curve runs.</summary>
    private sealed class Source
    {
        private readonly EdgeCurve[] _curves;
        private readonly bool[] _forward;
        private readonly double[] _lengths;
        private readonly (double[] Knots, int Each)[] _stretches;

        public Source(Edge[] edges)
        {
            // Each edge's knots, and the points a span of it takes (decision 98702)
            _stretches = [.. edges.Select(e => e.TryGetCurve(out var c, out var r) && c is not null ? DenseMeasure.Stretches(c, r) : ([], 8))];
            _curves = [.. edges.Select(e => e.AsCurve())];
            _forward = [.. edges.Select(e => e.Orientation != Orientation.Reversed)];
            _lengths = [.. _curves.Select(c => c.Length)];
            Count = edges.Length;
            Length = _lengths.Sum();
            Closed = (At(0) - At(Count)).Magnitude <= Constants.Tolerance;
        }

        public int Count { get; }
        public double Length { get; }
        public bool Closed { get; }

        private (int Edge, double Param) Locate(double t)
        {
            // A closed curve's branch through its start runs on past its end (Wrapped)
            if (Closed && t > Count)
                t -= Count;
            int k = Math.Clamp((int)Math.Floor(t), 0, Count - 1);
            double f = Math.Clamp(t - k, 0, 1);
            var r = _curves[k].Range;
            return (k, _forward[k] ? r.Minimum + f * (r.Maximum - r.Minimum) : r.Maximum - f * (r.Maximum - r.Minimum));
        }

        public Point3D At(double t)
        {
            var (k, p) = Locate(t);
            return _curves[k].Evaluate(p);
        }

        /// <summary>The given curve's breaks strictly between <paramref name="t0"/> and <paramref name="t1"/> in t (its edges'
        /// joins and every edge's knots, a closed curve's past its end too), and the most points a span of them takes.</summary>
        public (List<double> Breaks, int Each) Breaks(double t0, double t1)
        {
            var breaks = new List<double>();
            int each = 0;
            int turns = Closed ? 2 : 1;
            for (int turn = 0; turn < turns; turn++)
                for (int k = 0; k < Count; k++)
                {
                    var r = _curves[k].Range;
                    var (knots, n) = _stretches[k];
                    each = Math.Max(each, n);
                    double width = r.Maximum - r.Minimum;
                    breaks.Add(turn * Count + k);
                    if (!(width > 0))
                        continue;
                    foreach (double x in knots)
                    {
                        double f = (x - r.Minimum) / width;
                        breaks.Add(turn * Count + k + (_forward[k] ? f : 1 - f));
                    }
                }
            return ([.. breaks.Where(x => x > t0 && x < t1)], each);
        }

        // The length from the curve's start to t, as a fraction of the whole
        public double Fraction(double t)
        {
            if (Closed && t > Count)
                t -= Count;
            var (k, p) = Locate(t);
            var r = _curves[k].Range;
            double along = _forward[k] ? _curves[k].LengthBetween(r.Minimum, p) : _curves[k].LengthBetween(p, r.Maximum);
            double before = 0;
            for (int i = 0; i < k; i++)
                before += _lengths[i];
            return Length > 0 ? Math.Clamp((before + along) / Length, 0, 1) : 0;
        }
    }

    // ---- Projection ----

    /// <summary>A projected point: where, on which face (its index among those given), and its parameters on the face's
    /// surface (NaN where not known).</summary>
    private readonly record struct Hit(Point3D Point, int Face, double U = double.NaN, double V = double.NaN);

    /// <summary>A point of the given curve and its projections.</summary>
    private sealed class Sample(double t, Point3D source, Hit[] hits)
    {
        public double T { get; } = t;
        public Point3D Source { get; } = source;
        public Hit[] Hits { get; } = hits;
        // The link from the sample before couldn't be settled finer: branches end or jump there
        public bool Break { get; set; }
    }

    private sealed class Projector
    {
        private readonly Source _source;
        private readonly Face[] _faces;
        private readonly Surface[] _surfaces;
        private readonly FaceParameterClassifier[] _classifiers;
        private readonly (double U0, double U1, double V0, double V1)[] _ranges;
        private readonly Direction3D? _direction;
        private readonly double _merge;
        public int Evaluations;

        public Projector(Source source, Face[] faces, Vector3D? direction, double merge)
        {
            _source = source;
            _faces = faces;
            _surfaces = [.. faces.Select(f => f.AsSurface())];
            _classifiers = [.. faces.Select(f => f.ParameterClassifier(OnFace))];
            _ranges = [.. faces.Select(f => f.ParameterRange())];
            _direction = direction is { } d ? new Direction3D(d.X, d.Y, d.Z) : null;
            _merge = merge;
            _spans = new DenseMeasure.SurfaceSpans?[faces.Length];
        }

        public Face FaceAt(int index) => _faces[index];

        /// <summary>A face's surface's knot lines (null where it has none to cross), for the measure's breaks.</summary>
        public DenseMeasure.SurfaceSpans? SpansOf(int index) => _spans[index] ??= DenseMeasure.SurfaceSpans.Of(_faces[index]);

        private readonly DenseMeasure.SurfaceSpans?[] _spans;

        /// <summary>The largest coordinate magnitude of the curve's and faces' boxes: what a measured figure's rounding
        /// scales with (decision 98701).</summary>
        public double Scale { get; init; }

        // A measure's points (counted: false) aren't the tracing's: the tracing's limit is on finding the projection, and the
        // measure of every span honours the caller's cancellation instead
        public Sample At(double t, bool counted = true)
        {
            Cancellation.ThrowIfRequested();
            if (counted && ++Evaluations > MostSamples)
                throw Refusal(ModelingDiagnostics.CurveInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The projection couldn't be traced within {MostSamples} points: it changes too often along the curve (faces crossed at grazing angles, or many gaps)."),
                    [], [.. _faces.Select(f => (Shape)f)]);
            var p = _source.At(t);
            return new Sample(t, p, _direction is { } d ? Along(p, d) : Square(p));
        }

        private Hit[] Along(Point3D p, Direction3D d)
        {
            var line = new Line3D(p, d);
            var hits = new List<Hit>();
            var onEdge = new List<bool>();
            for (int i = 0; i < _faces.Length; i++)
            {
                var found = Failures.Get(MeasureOperations.Intersect(_faces[i], in line, OnFace), () => "where the projection line meets a face");
                foreach (var h in found)
                {
                    if (h.Containment is not (Containment.In or Containment.On))
                        continue;
                    // One point on two faces' common edge is one hit, the face it is inside rather than on kept
                    bool on = h.Containment == Containment.On;
                    int same = hits.FindIndex(x => (x.Point - h.Point).Magnitude <= _merge);
                    if (same < 0)
                    {
                        hits.Add(new Hit(h.Point, i, h.U, h.V));
                        onEdge.Add(on);
                    }
                    else if (onEdge[same] && !on)
                    {
                        (hits[same], onEdge[same]) = (new Hit(h.Point, i, h.U, h.V), false);
                    }
                }
            }
            return [.. hits];
        }

        // The nearest point of the faces' surfaces that is inside its face
        private Hit[] Square(Point3D p)
        {
            Hit? best = null;
            double nearest = double.PositiveInfinity;
            for (int i = 0; i < _faces.Length; i++)
            {
                var (uv, gap) = _faces[i].ParametersOf(p, Tolerances.Linear);
                double u = Into(uv.X, _ranges[i].U0, _ranges[i].U1, _surfaces[i].IsUPeriodic ? _surfaces[i].UPeriod : 0);
                double v = Into(uv.Y, _ranges[i].V0, _ranges[i].V1, _surfaces[i].IsVPeriodic ? _surfaces[i].VPeriod : 0);
                var state = Failures.Get(_classifiers[i].Classify(new Point2D(u, v)), () => "whether the projected point is inside its face");
                if (state is Containment.In or Containment.On && gap < nearest)
                    (best, nearest) = (new Hit(_surfaces[i].Evaluate(u, v), i, u, v), gap);
            }
            return best is { } b ? [b] : [];
        }

        private static double Into(double x, double lo, double hi, double period)
        {
            if (period <= 0)
                return x;
            const double slack = 1e-9;
            while (x < lo - slack * period)
                x += period;
            while (x > hi + slack * period)
                x -= period;
            return x;
        }
    }

    /// <summary>Matches two samples' hits one to one, each to its nearest, where that is clear.</summary>
    /// <returns>False where the counts differ, or a match isn't mutual or is nearly as near another.</returns>
    private static bool Match(Sample a, Sample b, out (int A, int B, double D)[] pairs)
    {
        pairs = [];
        if (a.Hits.Length != b.Hits.Length)
            return false;
        var found = new (int, int, double)[a.Hits.Length];
        for (int i = 0; i < a.Hits.Length; i++)
        {
            var (j, d1, d2) = Nearest(a.Hits[i].Point, b.Hits);
            var (back, _, _) = Nearest(b.Hits[j].Point, a.Hits);
            if (back != i || d1 > 0.25 * d2)
                return false;
            found[i] = (i, j, d1);
        }
        pairs = found;
        return true;
    }

    private static (int Index, double Nearest, double Second) Nearest(Point3D p, Hit[] hits)
    {
        int best = -1;
        double d1 = double.PositiveInfinity, d2 = double.PositiveInfinity;
        for (int i = 0; i < hits.Length; i++)
        {
            double d = (hits[i].Point - p).Magnitude;
            if (d < d1)
                (d2, d1, best) = (d1, d, i);
            else if (d < d2)
                d2 = d;
        }
        return (best, d1, d2);
    }

    private static bool IsSteep(Sample a, Sample b, (int A, int B, double D)[] pairs, double tolerance)
    {
        double step = (a.Source - b.Source).Magnitude;
        return pairs.Any(p => p.D > Steep * step + tolerance);
    }

    /// <summary>The samples along [t0, t1], refined until each link is clear: the same number of hits each side matched one
    /// to one, moving smoothly; or until the stretch is too short to split, where the link is a break.</summary>
    private static void Walk(Projector projector, Sample a, Sample b, double finest, double tolerance, List<Sample> into)
    {
        if (Match(a, b, out var pairs) && (pairs.Length == 0 || !IsSteep(a, b, pairs, tolerance)))
        {
            into.Add(b);
            return;
        }
        if (b.T - a.T <= finest)
        {
            b.Break = true;
            into.Add(b);
            return;
        }
        var m = projector.At(0.5 * (a.T + b.T));
        if (pairs.Length > 0 && Match(a, m, out var left) && Match(m, b, out var right)
            && pairs.All(p => Halfway(a.Hits[p.A].Point, m, b.Hits[p.B].Point, p.D, tolerance)))
        {
            // Steep but smooth: a projection at a grazing angle, not a jump
            into.Add(m);
            into.Add(b);
            return;
        }
        Walk(projector, a, m, finest, tolerance, into);
        Walk(projector, m, b, finest, tolerance, into);
    }

    // Whether the midpoint's hit nearest the two ends lies about halfway between them, as on a smooth curve
    private static bool Halfway(Point3D a, Sample m, Point3D b, double d, double tolerance)
    {
        var (i, _, _) = Nearest(a, m.Hits);
        if (i < 0)
            return false;
        var q = m.Hits[i].Point;
        return (q - a).Magnitude <= 0.75 * d + tolerance && (q - b).Magnitude <= 0.75 * d + tolerance;
    }

    /// <summary>The branches: chains of hits linked from sample to sample.</summary>
    private static List<List<(Sample S, Hit H)>> Branches(List<Sample> samples, double tolerance)
    {
        var done = new List<List<(Sample, Hit)>>();
        var open = new List<(Sample, Hit)>?[0];
        for (int s = 0; s < samples.Count; s++)
        {
            var b = samples[s];
            var next = new List<(Sample, Hit)>?[b.Hits.Length];
            if (s > 0)
            {
                var a = samples[s - 1];
                if (Match(a, b, out var pairs) && (!b.Break || !IsSteep(a, b, pairs, tolerance)))
                {
                    foreach (var p in pairs)
                        next[p.B] = open[p.A];
                }
                else if (b.Break)
                {
                    // Count changes or jumps: carry on only the links that are clear and smooth one by one
                    double step = (a.Source - b.Source).Magnitude;
                    for (int i = 0; i < a.Hits.Length; i++)
                    {
                        var (j, d1, d2) = Nearest(a.Hits[i].Point, b.Hits);
                        if (j < 0 || next[j] is not null)
                            continue;
                        var (back, _, _) = Nearest(b.Hits[j].Point, a.Hits);
                        if (back == i && d1 <= 0.25 * d2 && d1 <= Steep * step + tolerance)
                            next[j] = open[i];
                    }
                }
                foreach (var chain in open)
                    if (chain is not null && !next.Contains(chain))
                        done.Add(chain);
            }
            for (int j = 0; j < b.Hits.Length; j++)
            {
                next[j] ??= [];
                next[j]!.Add((b, b.Hits[j]));
            }
            open = next;
        }
        foreach (var chain in open)
            if (chain is not null)
                done.Add(chain);
        return done;
    }

    internal static (Edge, ProjectionReport) Project(ProjectionRequest request) =>
        Projected(request);

    private static (Edge, ProjectionReport) Projected(ProjectionRequest request)
    {
        var source = new Source(request.Curve);
        var start = Enumerable.Range(0, request.Curve.Length * StartSamples + 1).Select(i => (double)i / StartSamples).ToList();
        var boxes = request.Onto.Select(f => Failures.Get(f.Bounds(), () => "the bounds of a face to project onto"));
        var all = BoxOf(start.Select(source.At).Concat(boxes.SelectMany(b => new[] { b.Minimum, b.Maximum })));
        var size = all.IsEmpty ? 0 : all.Size.Magnitude;
        var applied = Applied(request.Tolerance, all);
        return ToleranceSizes.Judging(applied, "curve", size, double.PositiveInfinity, () => Projected(request, source, start, size, ToleranceSizes.Of(all).Extent, applied.Term == ToleranceTerm.Given ? RuleDefault(all) : applied.Value, applied), made => made.Item2.Deviation);
    }

    // The projection held to the tolerance applied
    private static (Edge, ProjectionReport) Projected(ProjectionRequest request, Source source, List<double> start, double size, double extent, double policy, AppliedTolerance applied)
    {
        var token = Cancellation.Current;
        double tolerance = applied.Value;
        double merge = Math.Max(10 * Tolerances.Linear, 1e-3 * tolerance);
        var projector = new Projector(source, request.Onto, request.Direction, merge) { Scale = extent };

        // Traced: every link between neighboring samples settled
        var samples = new List<Sample> { projector.At(0) };
        for (int i = 1; i < start.Count; i++)
        {
            Cancellation.ThrowIfRequested(token);
            var b = projector.At(start[i]);
            Walk(projector, samples[^1], b, FinestShare, tolerance, samples);
        }
        var clean = new Dictionary<(double, double, int, Point3D), Fit>();
        for (int round = 0; ; round++)
        {
            var branches = Branches(samples, tolerance);
            // A closed curve's branch running through its start is one branch, from before the start to after it
            if (source.Closed && branches.Count > 1)
                branches = Wrapped(branches, samples, source.Count, tolerance);
            int touches = branches.Count(c => Span(c) <= tolerance);
            branches = [.. branches.Where(c => Span(c) > tolerance)];
            if (branches.Count == 0)
                throw Refusal(ModelingDiagnostics.ProjectionMisses, touches == 0
                        ? "The curve, projected, meets none of the faces anywhere along it."
                        : string.Create(CultureInfo.InvariantCulture, $"The curve, projected, meets the faces only at {touches} point{(touches == 1 ? "" : "s")}, with no stretch of curve on them."),
                    [("touches", touches)], request.Given);
            // Every branch fitted and checked before any is counted, chosen or shown, so the count and the branches shown
            // are the true ones (a branch the tracing joined across a hole is two); a branch already fitted is kept
            var fits = new Fit[branches.Count];
            var redo = new List<Fit>();
            for (int i = 0; i < branches.Count; i++)
            {
                var key = (branches[i][0].S.T, branches[i][^1].S.T, branches[i].Count, branches[i][0].H.Point);
                if (!clean.TryGetValue(key, out var fit))
                {
                    fit = Fitted(branches[i], projector, source, tolerance, size);
                    if (fit.Jump is null && fit.Lost is null)
                        clean[key] = fit;
                    else
                        redo.Add(fit);
                }
                fits[i] = fit;
            }
            if (redo.Count == 0)
            {
                var branch = Chosen(branches.Select(c => c.Select(x => x.H.Point).ToList()).ToList(), request.Near, size, request.Given,
                                    "The curve, projected, falls into");
                return Finished(fits[branch], branches[branch], branches.Count, source, applied, size, projector.Scale, policy, request.Given);
            }
            if (round >= MostJumps)
                throw Refusal(ModelingDiagnostics.CurveInexact, string.Create(CultureInfo.InvariantCulture,
                        $"The projection couldn't be traced: after {MostJumps} rounds the fit still finds it leaving the faces or jumping between points the tracing linked, near {redo[0].Worst.Describe()}."),
                    At(redo[0].Worst), request.Given);
            foreach (var fitted in redo)
            {
                if (fitted.Jump is { } jump)
                {
                    // The fit found the projection jumping where the tracing saw it move smoothly (a jump small beside the
                    // samples' spacing): the samples are split there and the branches found again
                    Split(samples, projector, jump, source.Count);
                }
                else
                {
                    // The fit found a point where the projection isn't on the branch's face (a hole, a gap, another face
                    // rising between samples): it is traced afresh either side of that point and the branches found again
                    Reveal(samples, projector, fitted.Lost!.Value, source.Count, tolerance);
                }
            }
        }
    }

    // Two samples either side of a jump the fit found, the second breaking the link between them
    private static void Split(List<Sample> samples, Projector projector, (double A, double B) jump, int count)
    {
        foreach (var (t, isBreak) in new[] { (jump.A, false), (jump.B, true) })
        {
            double at = t > count ? t - count : t;
            var sample = projector.At(at);
            sample.Break = isBreak;
            int i = samples.FindIndex(x => x.T >= at);
            if (i < 0)
                samples.Add(sample);
            else if (samples[i].T == at)
                samples[i].Break |= isBreak;
            else
                samples.Insert(i, sample);
        }
    }

    // A point where the fit found the projection off its branch's face: the tracing redone either side of it, so the
    // place where the projection leaves the face (or changes) is found to the finest split
    private static void Reveal(List<Sample> samples, Projector projector, double t, int count, double tolerance)
    {
        double at = t > count ? t - count : t;
        int hi = samples.FindIndex(x => x.T > at);
        if (hi <= 0)
            return;
        var lo = samples[hi - 1];
        if (lo.T == at)
            return;
        var upper = samples[hi];
        var m = projector.At(at);
        var walked = new List<Sample>();
        Walk(projector, lo, m, FinestShare, tolerance, walked);
        Walk(projector, m, upper, FinestShare, tolerance, walked);
        samples.RemoveAt(hi);
        samples.InsertRange(hi, walked);
    }

    private static (Edge, ProjectionReport) Finished(Fit fitted, List<(Sample S, Hit H)> chosen, int branches, Source source, AppliedTolerance applied,
                                                     double size, double scale, double policy, Shape[] given)
    {
        double tolerance = applied.Value;
        var (curve, found, worst, pieces) = (fitted.Curve!, fitted.Deviation, fitted.Worst, fitted.Pieces);
        // Measured (decisions 98701, 98702): every span of the fit, the curve and the faces, every peak refined; raised by its
        // rounding, and judged against the tolerance as stated
        var figure = Figure.Measured(found, scale);
        double deviation = figure.Value;
        // Refused where what was found is past the tolerance, or the figure past both the tolerance and the default the rule
        // would give (as a section is: decision 97804); where only the rounding allowance carries the figure past a tolerance
        // given tighter than that, within the default, stated and said
        if (found <= tolerance && deviation > tolerance && deviation <= Math.Max(tolerance, policy))
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.CurveToleranceUnmet, string.Create(CultureInfo.InvariantCulture,
                    $"The projected curve was asked within {tolerance:G3} and measured {found:G3} from the true projection, but its figure, {deviation:G3}, adds the rounding of coordinates {scale:G3} from the origin, which passes the tolerance; it is within the default {policy:G3}, so it is given.")).WithValue("deviation", deviation).WithValue("tolerance", tolerance).WithValue("default", policy));
        else if (deviation > tolerance)
            throw Refusal(ModelingDiagnostics.CurveInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The projected curve couldn't be fitted within its tolerance of {tolerance:G3}: it is {deviation:G3} from the true projection at {worst.Describe()}."),
                At(worst, ("deviation", deviation), ("tolerance", tolerance)), given);
        // Exact where what was found is rounding (the allowance, which grows with the distance from the origin, doesn't decide it)
        bool exact = found <= RoundingShare * Math.Max(1, size);
        if (!exact)
            Approximate(deviation, tolerance);
        double from = source.Fraction(chosen[0].S.T), to = source.Fraction(chosen[^1].S.T);
        if (source.Closed && chosen[^1].S.T > source.Count)
            to = source.Fraction(chosen[^1].S.T - source.Count);
        return (EdgeExtensions.FromCurve(curve), new ProjectionReport(figure, applied, exact, branches, pieces, from, to));
    }

    private static void Approximate(double deviation, double tolerance) =>
        WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.CurveApproximate, string.Create(CultureInfo.InvariantCulture,
                $"The curve is a fit to the true one, measured within {deviation:G3} of it (tolerance {tolerance:G3})."))
            .WithValue("deviation", deviation).WithValue("tolerance", tolerance));

    private static double Span(List<(Sample S, Hit H)> chain)
    {
        double most = 0;
        foreach (var (_, h) in chain)
            most = Math.Max(most, (h.Point - chain[0].H.Point).Magnitude);
        return most;
    }

    // A closed curve's branches ending at its end each joined to the one starting at its start where they meet there
    private static List<List<(Sample S, Hit H)>> Wrapped(List<List<(Sample S, Hit H)>> branches, List<Sample> samples, int count, double tolerance)
    {
        var result = new List<List<(Sample S, Hit H)>>(branches);
        foreach (var last in branches.Where(c => c[^1].S == samples[^1]))
        {
            var first = result.FirstOrDefault(c => c[0].S == samples[0] && !ReferenceEquals(c, last) && (c[0].H.Point - last[^1].H.Point).Magnitude <= tolerance);
            if (first is null || !result.Contains(last))
                continue;
            var joined = new List<(Sample S, Hit H)>(last);
            foreach (var (s, h) in first.Skip(1))
                joined.Add((new Sample(s.T + count, s.Source, s.Hits) { Break = s.Break }, h));
            result.Remove(first);
            result[result.IndexOf(last)] = joined;
        }
        return result;
    }

    /// <summary>The branch to take: the only one, or the one nearest the near point; refused otherwise.</summary>
    private static int Chosen(List<List<Point3D>> branches, Point3D? near, double size, Shape[] given, string what)
    {
        if (branches.Count == 1)
            return 0;
        if (near is { } p)
        {
            var distances = branches.Select(b => Distance(p, b)).ToArray();
            var order = Enumerable.Range(0, distances.Length).OrderBy(i => distances[i]).ToArray();
            if (distances[order[1]] - distances[order[0]] > TieShare * Math.Max(1, size))
                return order[0];
            throw Refusal(ModelingDiagnostics.IntersectionCount, string.Create(CultureInfo.InvariantCulture,
                    $"{what} {branches.Count} separate curves, and two are equally near the near point {p.Describe()} ({distances[order[0]]:G6} from it), so neither is chosen."),
                [("branches", branches.Count)], [.. given, .. branches.Select(Polyline)]);
        }
        throw Refusal(ModelingDiagnostics.IntersectionCount, string.Create(CultureInfo.InvariantCulture,
                $"{what} {branches.Count} separate curves; give a near point (the options' Near) to choose one. Each is among this error's shapes, after the inputs."),
            [("branches", branches.Count)], [.. given, .. branches.Select(Polyline)]);
    }

    private static double Distance(Point3D p, List<Point3D> polyline)
    {
        double best = (polyline[0] - p).Magnitude;
        for (int i = 1; i < polyline.Count; i++)
        {
            var a = polyline[i - 1];
            var ab = polyline[i] - a;
            double l2 = ab.Dot(ab);
            double f = l2 > 0 ? Math.Clamp((p - a).Dot(ab) / l2, 0, 1) : 0;
            best = Math.Min(best, (a + ab * f - p).Magnitude);
        }
        return best;
    }

    // A branch shown as a wire of straight pieces through at most 65 of its points
    private static Shape Polyline(List<Point3D> points)
    {
        int stride = Math.Max(1, (points.Count - 1) / 64);
        var kept = new List<Point3D>();
        for (int i = 0; i < points.Count; i += stride)
            if (kept.Count == 0 || (points[i] - kept[^1]).Magnitude > Constants.Tolerance)
                kept.Add(points[i]);
        if ((points[^1] - kept[^1]).Magnitude > Constants.Tolerance)
            kept.Add(points[^1]);
        if (kept.Count < 2)
            return ShapeFactory.VertexAt(points[0]);
        return Failures.Get(ShapeFactory.Polygon([.. kept]), () => "a branch shown as a wire");
    }

    /// <summary>
    /// The branch fitted: cut where it moves to another face or the given curve to another edge, each piece a cubic
    /// interpolated through its points at the given curve's parameters, refined where the true projection between two
    /// points is further than half the tolerance from it, then measured at a quarter, half and three quarters between every
    /// two points; the pieces joined end to end.
    /// </summary>
    /// <summary>A branch fitted: its curve, measured; or, where the fit found the projection jumping between two of its
    /// points, those points' parameters and no curve.</summary>
    private sealed record Fit(Curve3D? Curve, double Deviation, Point3D Worst, int Pieces, (double A, double B)? Jump, double? Lost = null);

    private static Fit Fitted(List<(Sample S, Hit H)> branch, Projector projector, Source source, double tolerance, double size)
    {
        var pieces = new List<List<(double T, Point3D P, int Face)>>();
        var current = new List<(double T, Point3D P, int Face)> { (branch[0].S.T, branch[0].H.Point, branch[0].H.Face) };
        for (int i = 1; i < branch.Count; i++)
        {
            var (s, h) = branch[i];
            var last = current[^1];
            if (h.Face != last.Face)
            {
                // Find where it crosses to the other face, finely: the piece before ends there, the next starts there
                var (before, after) = Crossing(projector, (last.T, last.P, last.Face), (s.T, h.Point, h.Face));
                // Apart where the faces change: the projection jumps there, from one face to another not joined to it
                if ((after.P - before.P).Magnitude > tolerance)
                    return new Fit(null, 0, before.P, 0, (before.T, after.T));
                if (before.T > last.T)
                    current.Add(before);
                pieces.Add(current);
                current = [after];
                if (after.T < s.T)
                    current.Add((s.T, h.Point, h.Face));
                continue;
            }
            current.Add((s.T, h.Point, h.Face));
            if (IsJoint(s.T) && i < branch.Count - 1)
            {
                pieces.Add(current);
                current = [(s.T, h.Point, h.Face)];
            }
        }
        pieces.Add(current);
        pieces = [.. pieces.Where(p => p.Count > 1 && Extent(p) > Math.Max(Constants.Tolerance, 1e-9 * size))];
        if (pieces.Count == 0)
            throw Refusal(ModelingDiagnostics.ProjectionMisses, "The curve, projected, meets the faces only at a point.", [("touches", 1)]);

        var curves = new List<BoundedCurve3D>();
        double deviation = 0;
        var worst = pieces[0][0].P;
        foreach (var piece in pieces)
        {
            var (fit, d, at, jump, lost) = Piece(piece, projector, source, tolerance, size);
            if (jump is not null || lost is not null)
                return new Fit(null, 0, at, 0, jump, lost);
            // Certified: the piece is on its face all along (the kernel's edge × face meetings, which leave out no place
            // within the tolerance); where it isn't, the projection left the face between the points measured
            if (Uncovered(fit!, projector.FaceAt(piece[0].Face), tolerance) is { } off)
                return new Fit(null, 0, fit!.Evaluate(off), 0, null, off);
            curves.Add(fit!);
            if (d > deviation)
                (deviation, worst) = (d, at);
        }
        if (curves.Count == 1)
            return new Fit(curves[0], deviation, worst, 1, null);
        double gap = 0;
        for (int i = 1; i < curves.Count; i++)
            gap = Math.Max(gap, (curves[i].StartPoint - curves[i - 1].EndPoint).Magnitude);
        var joined = Failures.Get(GeometryOperations.Join(curves, Math.Max(Tolerances.Linear, 2 * gap)), () => "the projected curve's pieces joined");
        return new Fit(joined, deviation + gap, worst, curves.Count, null);
    }

    private static bool IsJoint(double t) => Math.Abs(t - Math.Round(t)) <= 1e-12 * Math.Max(1, Math.Abs(t));

    private static double Extent(List<(double T, Point3D P, int Face)> piece)
    {
        double most = 0;
        foreach (var x in piece)
            most = Math.Max(most, (x.P - piece[0].P).Magnitude);
        return most;
    }

    // The last point on the first face and the first on the second, closer than the finest split
    private static ((double T, Point3D P, int Face) Before, (double T, Point3D P, int Face) After) Crossing(
        Projector projector, (double T, Point3D P, int Face) a, (double T, Point3D P, int Face) b)
    {
        double width = Math.Max(1, Math.Abs(a.T)) * FinestShare;
        for (int k = 0; k < 60 && b.T - a.T > width; k++)
        {
            var m = projector.At(0.5 * (a.T + b.T));
            var mid = a.P + (b.P - a.P) * 0.5;
            var (i, _, _) = Nearest(mid, m.Hits);
            if (i < 0)
                break;
            var h = m.Hits[i];
            if (h.Face == a.Face)
                a = (m.T, h.Point, h.Face);
            else
                b = (m.T, h.Point, h.Face);
        }
        return (a, b);
    }

    // The middle of the first stretch of the piece that isn't on its face, by the kernel's certified meetings of the edge
    // with the face within the tolerance: a stretch over a hole or a gap longer than about twice the tolerance
    internal static double? Uncovered(BoundedCurve3D curve, Face face, double tolerance)
    {
        var edge = EdgeExtensions.FromCurve(curve);
        var meetings = Failures.Get(edge.FindMeetings(face, new MeetingOptions { Tolerance = tolerance, StretchLength = 4 * tolerance }), () => "whether the projected curve is on its face");
        double t0 = curve.FirstParameter, t1 = curve.LastParameter, slack = 1e-9 * (t1 - t0);
        double reached = t0;
        // A closed curve's stretch across its seam starts after it ends: it covers the curve's two ends, not what lies between
        // (decision 82803)
        var covered = meetings.SelectMany(m => m.Start.Parameter <= m.End.Parameter
            ? new[] { (A: m.Start.Parameter, B: m.End.Parameter) }
            : [(A: t0, B: m.End.Parameter), (A: m.Start.Parameter, B: t1)]);
        foreach (var (a, b) in covered.OrderBy(x => x.A))
        {
            if (a > reached + slack)
                return 0.5 * (reached + a);
            reached = Math.Max(reached, b);
        }
        return reached < t1 - slack ? 0.5 * (reached + t1) : null;
    }

    private static (BoundedCurve3D? Curve, double Deviation, Point3D Worst, (double, double)? Jump, double? Lost) Piece(List<(double T, Point3D P, int Face)> given,
                                                                                Projector projector, Source source, double tolerance, double size)
    {
        int face = given[0].Face;
        var token = Cancellation.Current;
        // Points too close to tell apart are one (the interpolation refuses them)
        double apart = Math.Max(10 * Tolerances.Linear, 1e-9 * size);
        var nodes = new List<(double T, Point3D P)>();
        foreach (var (t, p, _) in given)
            if (nodes.Count == 0 || (p - nodes[^1].P).Magnitude > apart)
                nodes.Add((t, p));
        if ((given[^1].P - nodes[^1].P).Magnitude > 0)
            nodes[^1] = (given[^1].T, given[^1].P);
        if (nodes.Count < 2)
            nodes = [(given[0].T, given[0].P), (given[^1].T, given[^1].P)];
        // Held within the tolerance less the figure's rounding allowance (decision 98701), so the figure stated, which adds it,
        // stays within; where the allowance is most of the tolerance (far from the origin), half the tolerance as before
        double allowance = Figure.RoundingAllowance(tolerance, projector.Scale);
        double held = tolerance - allowance > 0.5 * tolerance ? tolerance - allowance : tolerance;
        while (true)
        {
            Cancellation.ThrowIfRequested(token);
            var curve = Interpolated(nodes);
            var add = new List<(int After, double T, Point3D P)>();
            for (int i = 1; i < nodes.Count; i++)
            {
                double tm = 0.5 * (nodes[i - 1].T + nodes[i].T);
                var truth = Truth(projector, tm, nodes[i - 1].P, nodes[i].P, face);
                if (truth is not { } q)
                    return (null, 0, nodes[i - 1].P, null, tm);
                double err = (curve.Evaluate(tm) - q).Magnitude;
                if (!(err > 0.5 * held))
                    continue;
                // Off by more than the fit may be, between two points too close to split, or with the true point at one of
                // them: the projection jumps there
                if (nodes[i].T - nodes[i - 1].T <= FinestShare * Math.Max(1, Math.Abs(tm)) || (q - nodes[i - 1].P).Magnitude <= apart || (q - nodes[i].P).Magnitude <= apart)
                    return (null, err, q, (nodes[i - 1].T, nodes[i].T), null);
                add.Add((i, tm, q));
            }
            if (add.Count == 0 || nodes.Count + add.Count > MostFitPoints)
            {
                // Measured afresh (decision 98702): parted at every two of the fit's points (its knots), at the given
                // curve's knots and edges' joins and where the projection crosses a knot line of its face's surface, each
                // part at eight points, and every local largest above rounding's level refined to its peak
                var measured = Measure(curve, nodes, projector, source, face);
                if (measured.Lost is { } gone)
                    return (null, 0, nodes[0].P, null, gone);
                return (curve, measured.Deviation, measured.Worst, null, null);
            }
            for (int k = add.Count - 1; k >= 0; k--)
                nodes.Insert(add[k].After, (add[k].T, add[k].P));
        }
    }

    /// <summary>
    /// A fitted piece measured against the true projection (decision 98702): sampled on every stretch between the fit's
    /// points (its knot spans), every span of the given curve (its edges' knots, carried into t) and every span of its
    /// face's surface the projection crosses (placed between the samples by its parameters taken linearly there),
    /// each part at eight points or as many as its curve's spans take; every local largest above the rounding allowance
    /// refined by Brent's method between its neighbors. The true point at each is the projection's hit nearest the chord
    /// between the fit's two points about it, as the fit's own checks take it; a point where the projection isn't on the
    /// face is lost (the tracing is redone there).
    /// </summary>
    private static (double Deviation, Point3D Worst, double? Lost) Measure(BoundedCurve3D curve, List<(double T, Point3D P)> nodes, Projector projector,
                                                                           Source source, int face)
    {
        double t0 = nodes[0].T, t1 = nodes[^1].T;
        var (breaks, each) = source.Breaks(t0, t1);
        breaks.AddRange(nodes.Select(n => n.T));
        each = Math.Max(MeasureSteps, each);
        int Stretch(double t)
        {
            int lo = 1, hi = nodes.Count - 1;
            while (lo < hi)
            {
                int m = (lo + hi) / 2;
                if (nodes[m].T < t)
                    lo = m + 1;
                else
                    hi = m;
            }
            return lo;
        }
        double? lost = null;
        // Each place's true point found once (the samples are taken for the crossings and again for the largest)
        var known = new Dictionary<double, (Point3D Point, double U, double V)?>();
        (Point3D Point, double U, double V)? TruthAt(double t)
        {
            if (known.TryGetValue(t, out var had))
                return had;
            var found = Truth(t);
            known[t] = found;
            return found;
        }
        (Point3D Point, double U, double V)? Truth(double t)
        {
            int i = Stretch(t);
            var m = projector.At(t, counted: false);
            var (a, b) = (nodes[i - 1].P, nodes[i].P);
            var (k, _, _) = Nearest(a + (b - a) * 0.5, m.Hits);
            if (k < 0 || m.Hits[k].Face != face)
                return null;
            return (m.Hits[k].Point, m.Hits[k].U, m.Hits[k].V);
        }
        // The face's surface's knot lines crossed between the samples, placed linearly between them and added as breaks
        var sites = DenseMeasure.Sites(t0, t1, breaks, each);
        if (projector.SpansOf(face) is { } spans && (spans.U.Length > 0 || spans.V.Length > 0))
        {
            each = Math.Max(each, spans.Each);
            var uv = new (double U, double V)[sites.Length];
            for (int k = 0; k < sites.Length; k++)
            {
                if (TruthAt(sites[k]) is not { } q)
                    return (0, nodes[0].P, sites[k]);
                uv[k] = (q.U, q.V);
            }
            for (int k = 0; k + 1 < sites.Length; k++)
                for (int axis = 0; axis < 2; axis++)
                {
                    double x0 = axis == 0 ? uv[k].U : uv[k].V, x1 = axis == 0 ? uv[k + 1].U : uv[k + 1].V;
                    if (!double.IsFinite(x0) || !double.IsFinite(x1))
                        continue;
                    // Where the path crosses the knot line, by its parameters taken linearly between the two samples: a
                    // break near the line is what the parts need (each side sampled at its points), not the line itself
                    foreach (double knot in spans.Between(axis == 0, Math.Min(x0, x1), Math.Max(x0, x1)))
                        breaks.Add(sites[k] + (sites[k + 1] - sites[k]) * (knot - x0) / (x1 - x0));
                }
            sites = DenseMeasure.Sites(t0, t1, breaks, each);
        }
        double Error(double t)
        {
            if (TruthAt(t) is not { } q)
            {
                lost ??= t;
                return 0;
            }
            return (curve.Evaluate(t) - q.Point).Magnitude;
        }
        var (deviation, at) = DenseMeasure.LargestAt(Error, sites, Figure.RoundingAllowance(0, projector.Scale), PeakPrecision, PeakShare);
        if (lost is { } gone)
            return (0, nodes[0].P, gone);
        return (deviation, TruthAt(at)?.Point ?? curve.Evaluate(at), null);
    }

    // The true projection at t: the hit nearest the straight line's midpoint between its neighbors' points, if it is on
    // the piece's face; null where there is none there (the projection left the face, or another face rises between)
    private static Point3D? Truth(Projector projector, double t, Point3D a, Point3D b, int face)
    {
        var m = projector.At(t);
        var (i, _, _) = Nearest(a + (b - a) * 0.5, m.Hits);
        return i < 0 || m.Hits[i].Face != face ? null : m.Hits[i].Point;
    }

    private static BoundedCurve3D Interpolated(List<(double T, Point3D P)> nodes)
    {
        if (nodes.Count == 2)
            return new BSplineCurve3D([nodes[0].P, nodes[1].P], [nodes[0].T, nodes[1].T], [2, 2], 1);
        var points = nodes.Select(n => n.P).ToArray();
        var options = InterpolationOptions.Default with { Parameters = [.. nodes.Select(n => n.T)], Tolerance = Math.Min(Tolerances.Linear, 1e-12) };
        return Failures.Get(GeometryOperations.Interpolate(points, options), () => "a piece of the projected curve fitted through its points");
    }

    // ---- Section ----

    internal static (Edge, SectionCurveReport) Section(SectionRequest request)
    {
        if (request.Views is { } views)
        {
            var (edge, report) = Projected(views);
            return (edge, new SectionCurveReport(report.Deviation, report.AppliedTolerance, report.Exact, report.Branches, report.Pieces, report.Start, report.End));
        }
        Shape[] given = [request.A, request.B];
        return Sectioned(request, given);
    }

    private static (Edge, SectionCurveReport) Sectioned(SectionRequest request, Shape[] given)
    {
        Face a = request.A, b = request.B;
        var found = Failures.Get(BooleanOperations.SectionCurves(a, b, null, Cancellation.Current), () => "the section of the two faces");
        var boxA = Failures.Get(a.Bounds(), () => "the first face's bounds");
        var boxB = Failures.Get(b.Bounds(), () => "the second face's bounds");
        double size = boxA.Union(boxB).Size.Magnitude;
        var applied = Applied(request.Options.Tolerance, boxA.Union(boxB));
        return ToleranceSizes.Judging(applied, "curve", size, double.PositiveInfinity, () => Sectioned(request, given, found, boxA, boxB, size, applied), made => made.Item2.Deviation);
    }

    // The section held to the tolerance applied
    private static (Edge, SectionCurveReport) Sectioned(SectionRequest request, Shape[] given, SectionCurves found, BoundingBox boxA, BoundingBox boxB, double size, AppliedTolerance applied)
    {
        Face a = request.A, b = request.B;
        double tolerance = applied.Value;
        // What the measure's rounding scales with (decision 98701): the largest coordinate of the faces' boxes
        double scale = ToleranceSizes.Of(boxA.Union(boxB)).Extent;
        var pieces = found.Curves;
        if (pieces.Length == 0)
        {
            if (found.Touches.Length > 0)
            {
                var p = found.Touches[0].Point;
                throw Refusal(ModelingDiagnostics.IntersectionTangent, string.Create(CultureInfo.InvariantCulture,
                        $"The section found no curve, only {found.Touches.Length} point{(found.Touches.Length == 1 ? "" : "s")} where the faces touch ({p.Describe()} first). They touch there, or cross at so shallow an angle that their curves lie too close together to trace: either way no curve is given."),
                    At(p, ("touches", found.Touches.Length)), given);
            }
            if ((Overlap(a, b, size) ?? Overlap(b, a, size)) is { } shared)
                throw Refusal(ModelingDiagnostics.IntersectionTangent, string.Create(CultureInfo.InvariantCulture,
                        $"The faces lie on each other over an area (at {shared.Describe()} among others): they meet in a region, not a curve."),
                    At(shared, ("overlap", 1)), given);
            throw Refusal(ModelingDiagnostics.IntersectionCount, "The faces don't meet: there is no curve where they do.", [("branches", 0)], given);
        }

        // The pieces that meet end to end are branches
        double join = Math.Max(10 * pieces.Max(c => c.Tolerance), 10 * Tolerances.Linear);
        var chains = Chains(pieces, join);
        var branch = Chosen([.. chains.Select(c => c.SelectMany(x => Points(x.Piece, x.Reversed, 16)).ToList())], request.Options.Near, size,
                            given, "The faces meet in");
        var chain = chains[branch];

        var bounded = chain.Select(x => Bounded(x.Piece, x.Reversed)).ToList();
        Curve3D curve = bounded.Count == 1 ? bounded[0] : Failures.Get(GeometryOperations.Join(bounded, join), () => "the section's pieces joined");
        var edge = EdgeExtensions.FromCurve(curve);

        // Measured against the true section: from each point checked, Newton's method onto both surfaces at once finds a
        // point of the true curve, and its distance is the deviation there (the distance to each surface alone understates
        // it by up to one over the sine of their angle)
        Surface sa = a.AsSurface(), sb = b.AsSurface();
        // Nor finer than the coordinates' rounding allows (decision 97902): 1e6 from the origin a point is known only to about
        // 2e-10, and Newton's method held to 1e-12 of the size never settled there, which was called a tangency
        double floor = RoundingFloor(boxA.Union(boxB));
        double settled = Math.Max(1e-12 * Math.Max(1, size), floor);
        double exactWithin = Math.Max(RoundingShare * Math.Max(1, size), floor);
        double deviation = 0, sine = 0;
        var worst = curve.Evaluate(curve.FirstParameter);
        var widest = worst;
        // Each place's point of both surfaces found once (the samples are taken for the crossings and again for the largest)
        // (in order of t: a place's feet are sought from its nearest known neighbor's, Joint's seed, so they stay on the sheet
        // the curve lies on)
        var known = new SortedList<double, (double D, double Sine, Point2D OnA, Point2D OnB)>();
        (double D, double Sine, Point2D OnA, Point2D OnB) Off(double t)
        {
            if (known.TryGetValue(t, out var had))
                return had;
            var q = curve.Evaluate(t);
            Point2D? seedA = null, seedB = null;
            if (known.Count > 0)
            {
                var keys = known.Keys;
                int lo = 0, hi = keys.Count - 1;
                while (lo < hi)
                {
                    int m = (lo + hi) / 2;
                    if (keys[m] < t)
                        lo = m + 1;
                    else
                        hi = m;
                }
                int near = lo > 0 && Math.Abs(keys[lo - 1] - t) < Math.Abs(keys[lo] - t) ? lo - 1 : lo;
                (seedA, seedB) = (known.Values[near].OnA, known.Values[near].OnB);
            }
            if (Joint(sa, sb, q, settled, tolerance, seedA, seedB) is not { } found)
                throw Refusal(ModelingDiagnostics.IntersectionTangent, string.Create(CultureInfo.InvariantCulture,
                        $"The faces meet at so shallow an angle near {q.Describe()} that where their curve lies can't be measured (the two surfaces' normals are parallel there to rounding, and the point isn't on both). Faces touching or crossing that nearly tangent are refused."),
                    At(q), given);
            known[t] = found;
            return found;
        }
        // Measured (decision 98702): parted at every knot of the section's curve and wherever the true curve crosses a knot
        // line of either surface (placed linearly between the samples), each part at eight points or its degree plus
        // two, and evenly at 128 a piece besides; every local largest above the rounding allowance refined to its peak
        var (breaks, each) = Checked(curve);
        double t0 = curve.FirstParameter, t1 = curve.LastParameter;
        for (int i = 1; i < SectionChecks * chain.Count; i++)
            breaks.Add(t0 + (t1 - t0) * i / (SectionChecks * chain.Count));
        var parameters = DenseMeasure.Sites(t0, t1, breaks, each);
        var spansA = DenseMeasure.SurfaceSpans.Of(a);
        var spansB = DenseMeasure.SurfaceSpans.Of(b);
        var offs = new (double D, double Sine, Point2D OnA, Point2D OnB)[parameters.Length];
        for (int k = 0; k < parameters.Length; k++)
        {
            if ((k & 63) == 63)
                Cancellation.ThrowIfRequested();
            offs[k] = Off(parameters[k]);
            var (d, s) = (offs[k].D, offs[k].Sine);
            if (d > deviation)
                (deviation, worst) = (d, curve.Evaluate(parameters[k]));
            if (s > sine)
                (sine, widest) = (s, curve.Evaluate(parameters[k]));
        }
        // Tangent faces refused (below): decided on the samples' deviation before the crossings and peaks are refined, where
        // that already decides it (refining only raises the deviation), so a tangent pair isn't measured densely to be refused
        void RefuseTangent(double deviationSoFar)
        {
            // Tangent all along: faces lying on each other over an area meet in a region, whatever curves (their boundaries) the
            // section gives: an area found on a grid, or the curve itself along a boundary of either face
            var common = sine < TangentSine
                ? Overlap(a, b, size) ?? Overlap(b, a, size) ?? OneSurface(a, b, sa, sb, curve, size, tolerance) ?? OneSurface(b, a, sb, sa, curve, size, tolerance)
                : null;
            if (common is { } overlap)
                throw Refusal(ModelingDiagnostics.IntersectionTangent, string.Create(CultureInfo.InvariantCulture,
                        $"The faces lie on each other over an area (at {overlap.Describe()} among others): they meet in a region (or along a common edge), not only in a curve, and the curve the section gives is that region's outline."),
                    At(overlap, ("overlap", 1)), given);
            if (sine < TangentSine && !(sine <= ClosedFormSine && deviationSoFar <= exactWithin))
                throw Refusal(ModelingDiagnostics.IntersectionTangent, string.Create(CultureInfo.InvariantCulture,
                        $"The faces are tangent all along the curve where they meet (within {Math.Asin(Math.Min(1, sine)):G3} rad), where its place across them can't be told from their distance; the kernel's section there isn't the closed form, so it isn't taken."),
                    At(widest, ("angle", Math.Asin(Math.Min(1, sine)))), given);
        }
        if (sine < TangentSine && (sine > ClosedFormSine || deviation > exactWithin))
            RefuseTangent(deviation);
        int added = 0;
        foreach (var (spans, onA) in new[] { (spansA, true), (spansB, false) })
        {
            if (spans is null || (spans.U.Length == 0 && spans.V.Length == 0))
                continue;
            each = Math.Max(each, spans.Each);
            for (int k = 0; k + 1 < parameters.Length; k++)
                for (int axis = 0; axis < 2; axis++)
                {
                    double Coordinate((double D, double Sine, Point2D OnA, Point2D OnB) o) => onA ? (axis == 0 ? o.OnA.X : o.OnA.Y) : (axis == 0 ? o.OnB.X : o.OnB.Y);
                    double x0 = Coordinate(offs[k]), x1 = Coordinate(offs[k + 1]);
                    // Taken linearly between the samples, as the projection's (above)
                    foreach (double knot in spans.Between(axis == 0, Math.Min(x0, x1), Math.Max(x0, x1)))
                    {
                        breaks.Add(parameters[k] + (parameters[k + 1] - parameters[k]) * (knot - x0) / (x1 - x0));
                        added++;
                    }
                }
        }
        if (added > 0)
            parameters = DenseMeasure.Sites(t0, t1, breaks, each);
        var (largest, at) = DenseMeasure.LargestAt(t => Off(t).D, parameters, Figure.RoundingAllowance(0, scale), PeakPrecision, PeakShare);
        if (largest > deviation)
            (deviation, worst) = (largest, curve.Evaluate(at));
        // Nothing is measured finer than the point Newton's method settles to: the deviation is at least that
        double foundRaw = deviation;
        deviation = Math.Max(deviation, settled);
        // Raised by its rounding (decision 98701), and judged against the tolerance as stated; never below what Newton's method
        // settles to (the numeric floor, which already holds the coordinates' rounding); exact where what was found is
        // rounding (the allowance, which grows with the distance from the origin, doesn't decide it)
        double found0 = deviation;
        var figure = Figure.Measured(foundRaw, scale);
        if (figure.Value < settled)
            figure = figure with { Value = settled };
        deviation = figure.Value;
        // What can't be told from the closed form: its rounding at the part's size, or the coordinates' where they are larger
        // (the review of 97902: held to the size's alone, a plane tangent to a cylinder along a line 1e6 away, its deviation
        // the floor, was refused as tangent, and an exact ellipse warned as approximate)
        RefuseTangent(found0);
        // Asked tighter than the section reaches (its fit is the intersector's, fixed), but within the rule's default: stated,
        // not refused (MEA Q6, decision 97804); past the default too, refused
        // The default the rule would give, computed without stating it: a tolerance was given, so nothing is said of a
        // default (decision 97803; the review's F1: tolerance-large was raised for a tolerance given)
        double policy = applied.Term == ToleranceTerm.Given ? RuleDefault(boxA.Union(boxB)) : tolerance;
        if (deviation > Math.Max(tolerance, policy))
            throw Refusal(ModelingDiagnostics.CurveInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The section is {deviation:G3} from the true curve where the faces meet, at {worst.Describe()}, more than its tolerance of {tolerance:G3}{(policy > tolerance ? $" and the default {policy:G3}" : "")}{(tolerance < floor ? $" (no point of it can be placed finer than {floor:G3} there, the coordinates' rounding: 50 times the double precision of their largest, {RoundingFloorReach(boxA.Union(boxB)):G3})" : "")}."),
                At(worst, ("deviation", deviation), ("tolerance", tolerance)), given);
        if (deviation > tolerance)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.CurveToleranceUnmet, string.Create(CultureInfo.InvariantCulture,
                    $"The section was asked within {tolerance:G3} but is {deviation:G3} from the true curve where the faces meet, at {worst.Describe()}: the section's accuracy is the intersector's, and can't be raised{(tolerance < floor ? $", and no point of it can be placed finer than {floor:G3} there, the coordinates' rounding: 50 times the double precision of their largest, {RoundingFloorReach(boxA.Union(boxB)):G3}" : "")}; it is within the default {policy:G3}, so it is given, as close as it reaches.")).WithValue("deviation", deviation).WithValue("tolerance", tolerance).WithValue("default", policy)
                .WithShapes(given));
        bool exact = found0 <= exactWithin;
        if (!exact && deviation <= tolerance)
            Approximate(deviation, tolerance);
        return (edge, new SectionCurveReport(figure, applied, exact, chains.Count, chain.Count, null, null));
    }

    // Where a section's measure parts (decision 98702): every knot of its B-spline (the kernel's approximation, whose error
    // peaks once or twice a span), and the points each part takes: eight, or the degree plus two
    private static (List<double> Breaks, int Each) Checked(Curve3D curve)
    {
        var (knots, each) = DenseMeasure.Stretches(curve, new Interval(curve.FirstParameter, curve.LastParameter));
        return ([.. knots], Math.Max(8, each));
    }

    // The numeric floor (the owner's rule): 50 times the double precision of the largest coordinate a box reaches, the
    // finest a point there can be placed or measured
    private static double RoundingFloor(BoundingBox box) => 50 * 2.220446049250313e-16 * RoundingFloorReach(box);

    private static double RoundingFloorReach(BoundingBox box) =>
        Math.Max(Math.Max(Math.Max(Math.Abs(box.Minimum.X), Math.Abs(box.Maximum.X)), Math.Max(Math.Abs(box.Minimum.Y), Math.Abs(box.Maximum.Y))),
                 Math.Max(Math.Abs(box.Minimum.Z), Math.Abs(box.Maximum.Z)));

    /// <summary>
    /// The point of both surfaces that Newton's method reaches from <paramref name="q"/>, stepping each time the least
    /// distance that puts it on both tangent planes: its distance from q (plus what is left of its distance to either
    /// surface), and the sine of the surfaces' angle there; null where the normals are parallel to rounding before the
    /// point is on both (the faces nearly tangent: no step settles it). Each step's foot on a surface is Gauss-Newton's from
    /// the last foot (or the seed given, a neighboring place's), the kernel's projection taken only where that doesn't settle
    /// (or there is no seed) and then the nearer: the kernel's projection can settle on a farther sheet (a narrow ridge's
    /// other flank a hundredth of a mm across), from which the steps bounce and settle far off; the local foot keeps them on
    /// the sheet the curve lies on. What makes the figure an overstatement is a foot square to its surface (the step's plane
    /// then the surface's tangent plane there); where none is found, the whole miss to the foot is added.
    /// </summary>
    private static (double D, double Sine, Point2D OnA, Point2D OnB)? Joint(Surface sa, Surface sb, Point3D q, double settled, double tolerance,
                                                                       Point2D? seedA = null, Point2D? seedB = null)
    {
        var x = q;
        Point2D? lastA = seedA, lastB = seedB;
        for (int k = 0; k < 40; k++)
        {
            if (Foot(sa, x, lastA) is not { } pa || Foot(sb, x, lastB) is not { } pb)
                return null;
            (lastA, lastB) = (new Point2D(pa.U, pa.V), new Point2D(pb.U, pb.V));
            var na = Normal(sa, pa.U, pa.V);
            var nb = Normal(sb, pb.U, pb.V);
            if (na is not { } ua || nb is not { } ub)
                return null;
            double fa = (x - pa.Point).Dot(ua), fb = (x - pb.Point).Dot(ub);
            double c = ua.Dot(ub), sine = ua.Cross(ub).Magnitude;
            // What is left of x's distance to each surface: along the normal where the foot is square to the surface, else
            // the whole miss to the foot (no square foot found: the figure stays an overstatement)
            double Left() => Math.Max(pa.Square ? Math.Abs(fa) : (x - pa.Point).Magnitude, pb.Square ? Math.Abs(fb) : (x - pb.Point).Magnitude);
            if (Math.Abs(fa) <= settled && Math.Abs(fb) <= settled)
                return ((x - q).Magnitude + Left(), sine, lastA.Value, lastB.Value);
            double det = 1 - c * c;
            if (!(det > 1e-24))
                return null;
            double alpha = (-fa + c * fb) / det, beta = (-fb + c * fa) / det;
            x += ua * alpha + ub * beta;
            if (k == 39 && Math.Max(Math.Abs(fa), Math.Abs(fb)) <= 1e-3 * tolerance)
                return ((x - q).Magnitude + Left(), sine, lastA.Value, lastB.Value);
        }
        return null;
    }

    // A foot of x on the surface (see Joint): from a seed, Gauss-Newton's from it, on the sheet the seed is on; without one,
    // or where Gauss-Newton's steps don't settle, the kernel's projection too and the nearer. Square: the miss is along the
    // surface's normal there (Gauss-Newton settled, or the kernel's projection), so its normal component is x's distance to
    // the surface near it and the tangent plane there is the step's; not square (the steps stopped at a bound or seam and
    // the projection failed), Joint adds the whole miss, so its figure stays an overstatement
    private static (double U, double V, Point3D Point, bool Square)? Foot(Surface s, Point3D x, Point2D? from)
    {
        if (from is not { } seed)
            return s.TryProjectNearest(x, out var p0) ? (p0.U, p0.V, p0.Point, true) : null;
        var (ub, vb) = s.Bounds;
        double u = seed.X, v = seed.Y;
        var at = s.Evaluate(u, v);
        bool settles = false;
        for (int i = 0; i < 30; i++)
        {
            var d = s.Derivatives(u, v, 1);
            Vector3D su = d.DerivativeU, sv = d.DerivativeV, r = x - at;
            double a = su.Dot(su), b = su.Dot(sv), c = sv.Dot(sv), det = a * c - b * b;
            if (!(det > 1e-300))
                break;
            // Settled where the miss is square to the surface (to rounding of the point's coordinates)
            double square = 1e-12 * (r.Magnitude + 1e-300) * Math.Sqrt(Math.Max(a, c));
            if (Math.Abs(su.Dot(r)) <= square && Math.Abs(sv.Dot(r)) <= square)
            {
                settles = true;
                break;
            }
            double nu = Math.Clamp(u + (c * su.Dot(r) - b * sv.Dot(r)) / det, ub.Minimum, ub.Maximum);
            double nv = Math.Clamp(v + (a * sv.Dot(r) - b * su.Dot(r)) / det, vb.Minimum, vb.Maximum);
            var next = s.Evaluate(nu, nv);
            // No nearer: stopped (a parameter bound, a seam), not settled; settled only where the miss is square (above)
            if (!(next.DistanceTo(x) < at.DistanceTo(x)))
                break;
            (u, v, at) = (nu, nv, next);
        }
        if (settles)
            return (u, v, at, true);
        (double U, double V, Point3D Point, bool Square)? global = s.TryProjectNearest(x, out var p) ? (p.U, p.V, p.Point, true) : null;
        return global is { } g && g.Point.DistanceTo(x) <= at.DistanceTo(x) ? g : (u, v, at, false);
    }

    private static Vector3D? Normal(Surface s, double u, double v)
    {
        var d = s.Derivatives(u, v, 1);
        var n = d.DerivativeU.Cross(d.DerivativeV);
        double l = n.Magnitude;
        return l > 0 ? n * (1 / l) : null;
    }

    // A point of the curve where the faces lie on each other beside it (decision 94704; run in both orders, so the answer
    // never depends on which face is first). From 7 points of the curve, steps square to it within the first surface,
    // either way, at distances growing fourfold from the tolerance to a hundredth of the size, each projected onto both
    // surfaces:
    // - a step whose projection lies on the second surface's end (its parameter bound) says nothing: not known;
    // - a known step on both faces themselves, and on the second surface, to rounding (1e-11 of the size) is a shared
    //   region, unless the largest known step's parting, scaled back by the square of the steps (as merely tangent surfaces
    //   part), would itself be within four times rounding there: then nothing tells a shared region from a gentle tangency;
    // - where the curve runs along either face's boundary, each side must be seen to part by more than rounding at some
    //   known step; a side with no such step (all at rounding, or not known) is a shared region.
    // Merely tangent surfaces part by about the step squared times their curvature difference (a cylinder r = 1 on a plane:
    // 5e-9 at a step of 1e-4)
    private static Point3D? OneSurface(Face a, Face b, Surface sa, Surface sb, Curve3D curve, double size, double tolerance)
    {
        double same = OneSurfaceShare * Math.Max(1, size), far = 1e-2 * Math.Max(1, size);
        var steps = new List<double>();
        for (double d = Math.Min(tolerance, far); d < far; d *= 4)
            steps.Add(d);
        steps.Add(far);
        var points = Enumerable.Range(1, 7).Select(i => curve.FirstParameter + (curve.LastParameter - curve.FirstParameter) * i / 8).ToList();
        bool alongBoundary = OnBoundary([a, b], [.. points.Select(curve.Evaluate)], tolerance) is not null;
        foreach (double t in points)
        {
            var q = curve.Evaluate(t);
            var along = curve.Derivative(t, 1);
            if (!sa.TryProjectNearest(q, out var pq) || Normal(sa, pq.U, pq.V) is not { } n || !(along.Magnitude > 0))
                continue;
            var side = along.Cross(n);
            side *= 1 / side.Magnitude;
            foreach (double sign in (ReadOnlySpan<double>)[1, -1])
            {
                var known = new List<(double Step, double Apart, Point3D At)>();
                foreach (double d in steps)
                {
                    if (!sa.TryProjectNearest(q + side * (sign * d), out var onA) || !sb.TryProjectNearest(onA.Point, out var onB) || AtEnd(sb, onB))
                        continue;
                    known.Add((d, onB.Distance, onA.Point));
                }
                if (known.Count > 0)
                {
                    var largest = known[^1];
                    foreach (var (d, apart, at) in known)
                    {
                        double tangentWouldBe = largest.Apart * (d / largest.Step) * (d / largest.Step);
                        if (apart <= same && tangentWouldBe > 4 * same && a.DistanceTo(at) <= same && b.DistanceTo(at) <= same)
                            return at;
                    }
                }
                if (alongBoundary && !known.Any(k => k.Apart > same))
                    return q;
            }
        }
        return null;
    }

    // Whether a surface point lies on the surface's own end: a parameter at a bound that isn't periodic
    private static bool AtEnd(Surface s, SurfacePoint p)
    {
        var (u, v) = s.Bounds;
        static bool At(double x, Interval range, bool periodic) =>
            !periodic && double.IsFinite(range.Length) && range.Length < 1e100
            && (Math.Abs(x - range.Minimum) <= 1e-9 * range.Length || Math.Abs(x - range.Maximum) <= 1e-9 * range.Length);
        return At(p.U, u, s.IsUPeriodic) || At(p.V, v, s.IsVPeriodic);
    }

    // A point of the curve's, all of whose points lie within the tolerance of the faces' boundaries: the curve runs along them
    private static Point3D? OnBoundary(Face[] faces, List<Point3D> points, double tolerance)
    {
        var edges = faces.SelectMany(f => f.Edges()).ToList();
        foreach (var p in points)
            if (!edges.Any(e => e.DistanceTo(p) <= tolerance))
                return null;
        return points[points.Count / 2];
    }

    // A point of the first face, on a 7 x 7 grid of its parameter box, that lies on the second within the tolerance, with
    // its neighbors a sixteenth of the box along each parameter: the faces coincide over an area there (the section gives
    // nothing, or only boundaries, where two faces lie on each other). A tangent line or point isn't an area: one
    // neighbor leaves the second face
    private static Point3D? Overlap(Face a, Face b, double size)
    {
        var (u0, u1, v0, v1) = a.ParameterRange();
        var surface = a.AsSurface();
        var classifier = a.ParameterClassifier(OnFace);
        for (int i = 1; i <= 7; i++)
            for (int j = 1; j <= 7; j++)
            {
                double u = u0 + (u1 - u0) * i / 8, v = v0 + (v1 - v0) * j / 8;
                if (Failures.Get(classifier.Classify(new Point2D(u, v)), () => "whether a point is inside the first face") != Containment.In)
                    continue;
                double du = (u1 - u0) / 16, dv = (v1 - v0) / 16;
                var p = surface.Evaluate(u, v);
                // On the second to rounding, not merely within the tolerance: a loose tolerance would take a small cylinder
                // lying on a plane for a region (review 3)
                double same = OneSurfaceShare * Math.Max(1, size);
                if (b.DistanceTo(p) <= same && b.DistanceTo(surface.Evaluate(u + du, v)) <= same && b.DistanceTo(surface.Evaluate(u, v + dv)) <= same
                    && b.DistanceTo(surface.Evaluate(u - du, v)) <= same && b.DistanceTo(surface.Evaluate(u, v - dv)) <= same)
                    return p;
            }
        return null;
    }

    private static BoundedCurve3D Bounded(SectionPiece piece, bool reversed)
    {
        var trimmed = new TrimmedCurve3D(piece.Curve, piece.Range.Minimum, piece.Range.Maximum);
        return reversed ? (BoundedCurve3D)trimmed.Reversed() : trimmed;
    }

    private static IEnumerable<Point3D> Points(SectionPiece piece, bool reversed, int n)
    {
        for (int i = 0; i <= n; i++)
        {
            double f = reversed ? 1 - (double)i / n : (double)i / n;
            yield return piece.Curve.Evaluate(piece.Range.Minimum + f * (piece.Range.Maximum - piece.Range.Minimum));
        }
    }

    /// <summary>The pieces joined into chains end to end: through each point where exactly two pieces meet; where one ends
    /// alone, or three or more meet (branches crossing), a chain ends.</summary>
    private static List<List<(SectionPiece Piece, bool Reversed)>> Chains(ImmutableArray<SectionPiece> pieces, double join)
    {
        var ends = new List<Point3D>();
        int Node(Point3D p)
        {
            for (int i = 0; i < ends.Count; i++)
                if ((ends[i] - p).Magnitude <= join)
                    return i;
            ends.Add(p);
            return ends.Count - 1;
        }
        var nodes = pieces.Select(c => (Start: Node(c.Curve.Evaluate(c.Range.Minimum)), End: Node(c.Curve.Evaluate(c.Range.Maximum)))).ToArray();
        var degree = new int[ends.Count];
        foreach (var (s, e) in nodes)
        {
            degree[s]++;
            degree[e]++;
        }
        var used = new bool[pieces.Length];
        var chains = new List<List<(SectionPiece, bool)>>();
        // Open chains first, from a node that isn't a pass-through; then closed loops
        foreach (bool loops in (ReadOnlySpan<bool>)[false, true])
        {
            for (int i = 0; i < pieces.Length; i++)
            {
                if (used[i])
                    continue;
                bool fromStart = degree[nodes[i].Start] != 2, fromEnd = degree[nodes[i].End] != 2;
                if (!loops && !fromStart && !fromEnd)
                    continue;
                var chain = new List<(SectionPiece, bool)>();
                bool reversed = !fromStart && fromEnd;
                int at = i;
                while (true)
                {
                    used[at] = true;
                    chain.Add((pieces[at], reversed));
                    int tail = reversed ? nodes[at].Start : nodes[at].End;
                    if (degree[tail] != 2)
                        break;
                    int next = -1;
                    for (int k = 0; k < pieces.Length; k++)
                        if (!used[k] && (nodes[k].Start == tail || nodes[k].End == tail))
                        {
                            next = k;
                            break;
                        }
                    if (next < 0)
                        break;
                    reversed = nodes[next].End == tail && nodes[next].Start != tail;
                    at = next;
                }
                chains.Add(chain);
            }
        }
        return chains;
    }
}
