// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using System.Text;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.DataExchange.Tests.PublicApi;

/// <summary>
/// The public members that threw an expected failure before batch A1b (unit A1b-K): what each gives, value or failure, on
/// the same inputs, written down as text (ExpectedFailureForms.txt). Written on the commit before their <c>Result</c>
/// forms, so the forms are held to the figures, to the bit, and the diagnostics (code, message and values) the throwing
/// members gave. A value is written with every digit ("R"), a failure as its diagnostic, any other exception as its type;
/// since the forms, a failed result is written as the exception it replaces was, and a warning a result carries after it.
/// </summary>
public class ExpectedFailureFormsTests(ITestOutputHelper output)
{
    private static string SnapshotPath() => Path.Combine(ApiSurfaceRoot(), "kernel", "tests", "Kerf.Kernel.DataExchange.Tests", "PublicApi", "ExpectedFailureForms.txt");

    private static string ApiSurfaceRoot()
    {
        for (string? dir = AppContext.BaseDirectory; dir is not null; dir = Path.GetDirectoryName(dir))
        {
            if (File.Exists(Path.Combine(dir, "Kerf.slnx")))
            {
                return dir;
            }
        }

        throw new InvalidOperationException("Kerf.slnx wasn't found above " + AppContext.BaseDirectory);
    }

    private readonly StringBuilder _text = new();
    private int _unwatched;
    private int _watched;

    [Fact]
    public void Each_member_gives_what_it_gave()
    {
        Solid box = Primitives.Box(10, 8, 6).Value.Shape;
        Shape filleted = FilletOperations.Fillet(box, box.SubShapes<Edge>().ToList(), 1).Value.Shape;
        Shape round = BooleanOperations.Fuse([Primitives.Sphere(4).Value.Shape], [Primitives.Cylinder(2, 8).Value.Shape]).Value.Shape;
        BSplineCurve3D arch = ShortSpanArch(1e-3);
        Edge archEdge = ShapeFactory.FromCurve(arch).Value;
        Wire archWire = ShapeFactory.FromEdges([archEdge, ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(3, -5, 0)).Value,
            ShapeFactory.Line(new Point3D(3, -5, 0), new Point3D(0, 0, 0)).Value]).Value;
        Face archFace = ShapeFactory.FromWire(archWire, planarOnly: true).Value;
        Shape prism = Sweeps.Extrude(archFace, new Vector3D(0, 0, 5)).Value.Shape;

        foreach (var (name, shape) in new[] { ("box", (Shape)box), ("filleted", filleted), ("round", round), ("prism", prism) })
        {
            Shapes(name, shape);
        }

        // Where nothing confirms a face (decision 2460)
        foreach (var (name, shape) in new[] { ("box", (Shape)box), ("round", round) })
        {
            Unconfirmable(() => Measures(name + " unconfirmed", shape));
        }

        // And on a shape never measured, whose volume nothing has kept (decision 3020)
        Shape fresh = Primitives.Box(12, 7, 5).Value.Shape;
        Unconfirmable(() => Measures("fresh box unconfirmed", fresh));

        // An offset curve, whose B-spline form is a fit (decision 2793): its edge's curve on a plane is made on the fly
        Edge offsetEdge = ShapeFactory.FromCurve(new OffsetCurve3D(BumpedCircle(50, 32, 6), 0.7, Direction3D.UnitZ)).Value;
        Line("offset edge TryGetCurveOnPlane", () => CurveOnPlane(offsetEdge, new Plane3D(new Point3D(0, 0, 1), new Direction3D(0.2, 0.1, 1))));
        Line("offset edge TryGetCurveOnPlane XY", () => CurveOnPlane(offsetEdge, new Plane3D(new Point3D(0, 0, 0), Direction3D.UnitZ)));
        Line("offset edge Bounds", () => Bounds(offsetEdge, true));
        Line("offset edge OrientedBounds", () => OrientedBounds(offsetEdge));

        // A fit kept past its tolerance (decision 2793), on real geometry: joining the offset of the bumped circle approximates
        // it within 1e-4 and misses, so the join gives its curve and warns how far off it may be. No member converted by
        // A1b-K measured a fit on any input here, nor on any the reviews tried (their only route to one, an edge's curve
        // on a plane made on the fly, converts a line, exactly): their scopes are the bound the IL guard proves, and this
        // line is what a fit inside such a scope gives (decision 3010)
        var wider = new OffsetCurve3D(BumpedCircle(50, 32, 6), 3, Direction3D.UnitZ);
        Line("offset curve Join", () => BSplineCurve3D.Join([new TrimmedCurve3D(wider, wider.FirstParameter, wider.LastParameter)]).Map(c => c.Degree));

        // Points by length past the end (decision 2988)
        foreach (double span in new[] { 1e-3, 1e-5 })
        {
            BSplineCurve3D curve = ShortSpanArch(span);
            Edge edge = ShapeFactory.FromCurve(curve).Value;
            Wire wire = ShapeFactory.FromEdges([edge]).Value;
            foreach (double past in new[] { 1e-3, 0.5 })
            {
                string at = Invariant($"span {span:R} past {past:R}");
                Line($"Curve3D.ParameterAtLength {at}", () => ParameterAtLength(curve, past));
                Line($"EdgeCurve.ParameterAtLength {at}", () => ParameterAtLength(edge, past));
                Line($"WireCurve.ParameterAtLength {at}", () => ParameterAtLength(wire, past));
            }
        }

        // Points no line's crossings can be proved for (decision 2941)
        Solid spline = ShapeCasts(new Kerf.Engine.Construction.Api.NurbsConvert(Primitives.Sphere(10).Value.Shape).Shape());
        Kerf.Engine.Classification.RayProof.s_proveNothing = true;
        try
        {
            foreach (Point3D p in new[] { new Point3D(0, 0, 0), new Point3D(9.99, 0, 0.1), new Point3D(0, 0, 20) })
            {
                Line($"Classify(Solid) unproved {P(p)}", () => Classify(spline, p));
                Line($"ClassifyPoint unproved {P(p)}", () => ClassifyPoint(spline, p));
            }
        }
        finally
        {
            Kerf.Engine.Classification.RayProof.s_proveNothing = false;
        }

        // The checks, which return their failure as a diagnostic
        Solid cylinder = Primitives.Cylinder(3, 20, new Frame3D(new Point3D(5, 4, -5), Direction3D.UnitZ)).Value.Shape;
        Shape cut = box.Cut(cylinder, new BooleanOptions { CheckResult = false }).Value.Shape;
        Shape grown = box.Offset(1).Value.Shape;
        Checks("", box, cylinder, cut, grown);
        Unconfirmable(() => Checks(" unconfirmed", Primitives.Box(11, 8, 6).Value.Shape, cylinder,
            Primitives.Box(11, 8, 6).Value.Shape.Cut(cylinder, new BooleanOptions { CheckResult = false }).Value.Shape, grown));

        output.WriteLine($"{_unwatched} fits measured outside every scope, {_watched} inside");
        // Each Result form watches its fits, as every public boundary does (decision 2797)
        Assert.Equal(0, _unwatched);
        // and the fits were measured, inside a scope: the sweep reached one
        Assert.True(_watched > 0, "no fit was measured");
        string found = _text.ToString();
        string path = SnapshotPath();
        if (Environment.GetEnvironmentVariable("KERF_FORMS_UPDATE") == "1")
        {
            File.WriteAllText(path, found);
        }

        string expected = File.ReadAllText(path).Replace("\r\n", "\n", StringComparison.Ordinal);
        Assert.Equal(expected, found);
    }

    private void Shapes(string name, Shape shape)
    {
        Measures(name, shape);
        Line($"{name} Bounds", () => Bounds(shape, true));
        Line($"{name} Bounds loose", () => Bounds(shape, false));
        Line($"{name} OrientedBounds", () => OrientedBounds(shape));
        Line($"{name} CheckedBounds", () => CheckedBounds(shape));

        List<Face> faces = [.. shape.SubShapes<Face>()];
        for (int i = 0; i < Math.Min(4, faces.Count); i++)
        {
            Face face = faces[i];
            string f = $"{name} face {i}";
            List<Wire> wires = [.. face.SubShapes<Wire>()];
            Line($"{f} OuterWire", () => OuterWire(face, wires));
            Line($"{f} UVBounds", () => UVBounds(face));
            Line($"{f} ToSurface", () => Surface(face));
            Line($"{f} Classify", () => ClassifyFace(face, new Point2D(0.3, 0.2)));
            Line($"{f} ParameterClassifier", () => ParameterClassify(face, new Point2D(0.3, 0.2)));
        }

        List<Wire> allWires = [.. shape.SubShapes<Wire>()];
        for (int i = 0; i < Math.Min(3, allWires.Count); i++)
        {
            Wire wire = allWires[i];
            List<Edge> edges = [.. wire.SubShapes<Edge>()];
            Line($"{name} wire {i} OrderedEdges", () => OrderedEdges(wire, edges));
            Line($"{name} wire {i} ToCurve", () => WireCurveOf(wire));
            Line($"{name} wire {i} ParameterAtLength", () => ParameterAtLength(wire, -0.7));
        }

        List<Edge> allEdges = [.. shape.SubShapes<Edge>()];
        for (int i = 0; i < Math.Min(5, allEdges.Count); i++)
        {
            Edge edge = allEdges[i];
            string e = $"{name} edge {i}";
            Face? on = faces.FirstOrDefault(face => face.SubShapes<Edge>().Contains(edge));
            if (on is { } face)
            {
                Line($"{e} TryGetCurveOnFace", () => CurveOnFace(edge, face));
            }
            Line($"{e} TryGetCurveOnPlane", () => CurveOnPlane(edge, new Plane3D(new Point3D(0, 0, 1), new Direction3D(0.2, 0.1, 1))));
            Line($"{e} ParameterAtLength", () => ParameterAtLength(edge, -0.4));
        }

        List<Edge> some = [.. allEdges.Take(3)];
        Line($"{name} FilletRadiusBound", () => FilletRadiusBound(shape, some));
        Line($"{name} ChamferDistanceBound", () => ChamferDistanceBound(shape, some));
        Line($"{name} OpenBoundaries", () => OpenBoundaries(shape));
        Line($"{name} ConnectEdges", () => ConnectEdges(allEdges));
        Line($"{name} ModelNode.ToShape", () => NodeShape(shape));
    }

    private void Measures(string name, Shape shape)
    {
        Line($"{name} IntegrateVolume", () => IntegrateVolume(shape));
        Line($"{name} IntegrateArea", () => IntegrateArea(shape));
        Line($"{name} IntegrateLength", () => IntegrateLength(shape));
        Line($"{name} CenterOfArea", () => CenterOfArea(shape));
        foreach (Line3D line in new[] { new Line3D(new Point3D(1, 1, -50), Direction3D.UnitZ), new Line3D(new Point3D(-50, 2.5, 1.5), Direction3D.UnitX) })
        {
            Line($"{name} Intersect {P(line.Axis.Origin)}", () => Intersect(shape, line));
        }
        foreach (Point3D p in new[] { new Point3D(1, 1, 1), new Point3D(0, 0, 0), new Point3D(50, 50, 50) })
        {
            Line($"{name} ClassifyPoint {P(p)}", () => ClassifyPoint(shape, p));
            if (shape.TryAs(out Solid solid))
            {
                Line($"{name} Classify(Solid) {P(p)}", () => Classify(solid, p));
            }
        }
    }

    private void Checks(string name, Shape box, Shape cylinder, Shape cut, Shape grown)
    {
        Line($"BooleanVolumes.Check{name}", () => BooleanVolumes.Check(BooleanKind.Cut, [box], [cylinder], cut));
        Line($"CheckToleranceGrowth{name}", () => BooleanOperations.CheckToleranceGrowth([box], [cylinder], cut));
        Line($"OffsetVolumes.Check{name}", () => OffsetVolumes.Check(box, 1, JoinKind.Arc, grown, "the offset"));
        Line($"OffsetVolumes.CheckEdges{name}", () => OffsetVolumes.CheckEdges(box, 1, grown, "the offset"));
        Line($"OffsetVolumes.CheckFaces{name}", () => OffsetVolumes.CheckFaces(box, 1, JoinKind.Arc, grown, [], "the offset"));
    }

    // ---- the members, by their Result forms (decisions 3008, 3009): a failure is the result's error ----

    private static object IntegrateVolume(Shape s) => s.IntegrateVolume();

    private static object IntegrateArea(Shape s) => s.IntegrateArea();

    private static object IntegrateLength(Shape s) => s.IntegrateLength();

    private static object CenterOfArea(Shape s) => s.CenterOfArea();

    private static object Bounds(Shape s, bool optimal) => s.Bounds(optimal);

    private static object OrientedBounds(Shape s) => s.OrientedBounds();

    private static object CheckedBounds(Shape s) => s.CheckedBounds();

    private static object Intersect(Shape s, Line3D line) => s.Intersect(line).Map(Hits);

    private static object ClassifyPoint(Shape s, Point3D p) => s.ClassifyPoint(p);

    private static object Classify(Solid s, Point3D p) => s.Classify(p);

    private static object ClassifyFace(Face f, Point2D p) => f.Classify(p);

    private static object ParameterClassify(Face f, Point2D p) => f.ParameterClassifier().Classify(p);

    private static object OuterWire(Face f, List<Wire> wires) => f.OuterWire().Map(w => wires.IndexOf(w));

    private static object UVBounds(Face f) => f.UVBounds();

    private static object Surface(Face f) => f.ToSurface().Map(s =>
    {
        var (u, v) = s.Bounds;
        return $"{s.Kind} {I(u)} {I(v)} {P(s.Evaluate(u.At(0.3), v.At(0.6)))}";
    });

    private static object OrderedEdges(Wire w, List<Edge> edges) => w.OrderedEdges().Map(o => string.Join(" ", o.Select(e => edges.IndexOf(e))));

    private static object WireCurveOf(Wire w) => w.ToCurve().Map(c => $"{I(c.Range)} {D(c.Length)} {P(c.Evaluate(c.Range.At(0.3)))}");

    private static object ParameterAtLength(Curve3D c, double past)
    {
        double length = Kerf.Measurement.MeasureOperations.IntegrateLength(ShapeFactory.FromCurve(c).Value).Value;
        return c.ParameterAtLength(length + past, c.FirstParameter);
    }

    private static object ParameterAtLength(Edge e, double past)
    {
        EdgeCurve c = e.ToCurve();
        return c.ParameterAtLength(c.Length + past, c.Range.Minimum);
    }

    private static object ParameterAtLength(Wire w, double past)
    {
        WireCurve c = w.ToCurve().Value;
        return c.ParameterAtLength(c.Length + past, c.Range.Minimum);
    }

    private static object CurveOnFace(Edge e, Face f) =>
        e.CurveOnFace(f).Map(found => found is var (curve, range) ? $"{I(range)} {P(curve.Evaluate(range.At(0.3)))}" : "none");

    private static object CurveOnPlane(Edge e, Plane3D plane) =>
        e.CurveOnPlane(plane).Map(found => found is var (curve, range) ? $"{I(range)} {P(curve.Evaluate(range.At(0.3)))}" : "none");

    private static object FilletRadiusBound(Shape s, List<Edge> edges) => s.FilletRadiusBound(edges);

    private static object ChamferDistanceBound(Shape s, List<Edge> edges) => s.ChamferDistanceBound(edges);

    private static object OpenBoundaries(Shape s) => s.OpenBoundaries().Map(Wires);

    private static object ConnectEdges(List<Edge> edges) => HealingOperations.ConnectEdges(edges, 1e-6).Map(Wires);

    private static object NodeShape(Shape s) =>
        ModelNode.Part(s).ToShape().Map(made => $"{made.SubShapes<Face>().Count()} faces {made.SubShapes<Edge>().Count()} edges");

    // ---- writing ----

    private void Line(string name, Func<object?> call)
    {
        string outcome;
        using (InexactFits.CheckWatched(out InexactFits.Check check))
        {
            try
            {
                outcome = Outcome(call());
            }
            catch (Exception e)
            {
                outcome = $"threw {e.GetType().Name}: {FirstLine(e.Message)}";
            }
            _unwatched += check.Unwatched.Count;
            _watched += check.Watched;
        }
        _text.Append(name).Append(" | ").Append(outcome).Append('\n');
    }

    // A result as the throwing member's outcome was written: its value, or its error as the exception's diagnostic was; a
    // warning it carries is written after it, which no member gave before (it threw where it now warns)
    private static string Outcome(object? value)
    {
        if (value?.GetType() is { IsGenericType: true } type && type.GetGenericTypeDefinition() == typeof(Result<>))
        {
            var diagnostics = (System.Collections.Immutable.ImmutableArray<Diagnostic>)type.GetProperty(nameof(Result<int>.Diagnostics))!.GetValue(value)!;
            string warns = string.Concat(diagnostics.Where(d => !d.IsError).Select(d => " | warns " + Format(d)));
            return (bool)type.GetProperty(nameof(Result<int>.IsSuccess))!.GetValue(value)!
                ? "ok " + Format(type.GetProperty(nameof(Result<int>.Value))!.GetValue(value)) + warns
                : "failed " + Format(diagnostics.First(d => d.IsError)) + warns;
        }

        return "ok " + Format(value);
    }

    private static string FirstLine(string s) => s.Split('\n')[0].TrimEnd();

    private static string Format(object? value) => value switch
    {
        null => "null",
        double d => D(d),
        Point3D p => P(p),
        BoundingBox b => b.IsEmpty ? "empty" : $"{P(b.Minimum)} {P(b.Maximum)}",
        OrientedBox o => $"{P(o.Center)} {V(o.HalfSize)} {V(o.XDirection.ToVector())} {V(o.YDirection.ToVector())}",
        ShapeBox s => $"{s.Kind} {(s.TryGetBox(out BoundingBox b) ? Format(b) : "")} {(s.Reason is { } r ? Format(r) : "")}",
        (Interval u, Interval v) => $"{I(u)} {I(v)}",
        SizeBound s => $"{D(s.Value)} {D(s.Tolerance)}",
        Diagnostic d => $"{(d.IsError ? "error" : "warning")} {d.Code} | {FirstLine(d.Message)} | {string.Join(" ", d.Values.Select(v => v.Name + "=" + D(v.Value)))}",
        _ => Convert.ToString(value, CultureInfo.InvariantCulture) ?? "",
    };

    private static string Hits(System.Collections.Immutable.ImmutableArray<LineHit> hits) =>
        string.Join("; ", hits.Select(h => $"{P(h.Point)} {D(h.LineParameter)} {D(h.U)} {D(h.V)} {h.Containment}"));

    private static string Wires(System.Collections.Immutable.ImmutableArray<Wire> wires) =>
        $"{wires.Length}: {string.Join(" ", wires.Select(w => w.SubShapes<Edge>().Count()))}";

    private static string D(double d) => d.ToString("R", CultureInfo.InvariantCulture);

    private static string P(Point3D p) => $"({D(p.X)}, {D(p.Y)}, {D(p.Z)})";

    private static string P(Point2D p) => $"({D(p.X)}, {D(p.Y)})";

    private static string V(Vector3D v) => $"<{D(v.X)}, {D(v.Y)}, {D(v.Z)}>";

    private static string I(Interval i) => $"[{D(i.Minimum)}, {D(i.Maximum)}]";

    private static string Invariant(FormattableString s) => s.ToString(CultureInfo.InvariantCulture);

    private static Solid ShapeCasts(Shape s) => s.TryAs(out Solid solid) ? solid : s.SubShapes<Solid>().Single();

    private static void Unconfirmable(Action measure)
    {
        MeasureOperations.s_confirmNothing = true;
        try
        {
            measure();
        }
        finally
        {
            MeasureOperations.s_confirmNothing = false;
        }
    }

    // The K3d spike's bumped circle (decision 2700; InexactFitTests)
    private static BSplineCurve3D BumpedCircle(double r, int n, double bump)
    {
        var points = new List<Point3D>();
        for (int k = 0; k < n; k++)
        {
            double a = 2 * Math.PI * (k + 0.5) / n, rr = r + (k == 0 ? bump : 0);
            points.Add(new Point3D(rr * Math.Cos(a), rr * Math.Sin(a), 0));
        }
        var middle = new Point3D((points[0].X + points[^1].X) / 2, (points[0].Y + points[^1].Y) / 2, 0);
        List<Point3D> poles = [middle, .. points, middle];
        int spans = poles.Count - 3;
        double[] knots = [.. Enumerable.Range(0, spans + 1).Select(i => (double)i)];
        int[] mults = [.. knots.Select((_, i) => i == 0 || i == spans ? 4 : 1)];
        return new BSplineCurve3D([.. poles], knots, mults, 3);
    }

    // The quintic arch with a short span at its end (ShortSpanMeasureTests; decisions 2986, 2988)
    private static BSplineCurve3D ShortSpanArch(double span)
    {
        const int degree = 5;
        double[] knots = [0, 0.5, 1 - span, 1];
        int[] mults = [degree + 1, 1, 1, degree + 1];
        int count = mults.Sum() - degree - 1;
        Point3D[] poles = [.. Enumerable.Range(0, count).Select(i =>
        {
            double t = (double)i / (count - 1);
            return new Point3D(10 * t, i == 0 || i == count - 1 ? 0 : 10 * Math.Sin(Math.PI * t) + 1.5 * (i % 2), 0);
        })];
        return new BSplineCurve3D(poles, knots, mults, degree, false);
    }
}
