// The loft (decisions 2711 to 2717): the spike's fourteen cases and nine refusals (spike/loft-control), each
// built by Operations.Loft and measured by the spike's referee (LoftReferee.cs), which knows nothing of how the
// solid was made; the adversarial cases tried before hand-back; the record; and its cost against today's Solid.MakeLoft.
// The volumes are the loft's own at 1f2cd1ea2 plus this branch, kept to catch a change.
using Kerf.Construction;
using Kerf.Measurement;
using Kerf.Modeling.Tests.Referee;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class ControlledLoftTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Frame3D At(Point3D origin, Vector3D xDir, Vector3D zDir) => Frame3D.At(origin, xDir, zDir);

    // Wire.MakeRect, deleted (decision 3039): the closed polygon of the rectangle's corners on the plane
    private static Wire Rect(double width, double height, Frame3D plane) =>
        ShapeFactory.Polygon([plane.FromLocalCoordinates(new Point3D(width / 2.0, height / 2.0, 0)), plane.FromLocalCoordinates(new Point3D(width / 2.0, height / -2.0, 0)),
                              plane.FromLocalCoordinates(new Point3D(width / -2.0, height / -2.0, 0)), plane.FromLocalCoordinates(new Point3D(width / -2.0, height / 2.0, 0))], closed: true).Value;

    private static Point3D OnCircle(double r, double degrees, double z) =>
        P(r * Math.Cos(degrees * Math.PI / 180), r * Math.Sin(degrees * Math.PI / 180), z);

    private static Wire Circle(double r, double z) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(At(P(0, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), r)).Value]).Value;

    private static Wire Square(double side, double z, double turn = 0) =>
        ShapeFactory.Polygon([.. new[] { 45.0, 135, 225, 315 }.Select(a => OnCircle(side / Math.Sqrt(2), a + turn, z))], closed: true).Value;

    private static Wire Rect(double w, double h, double z, bool turned) => turned
        ? ShapeFactory.Polygon([P(-h / 2, w / 2, z), P(-h / 2, -w / 2, z), P(h / 2, -w / 2, z), P(h / 2, w / 2, z)], closed: true).Value
        : ShapeFactory.Polygon([P(w / 2, h / 2, z), P(-w / 2, h / 2, z), P(-w / 2, -h / 2, z), P(w / 2, -h / 2, z)], closed: true).Value;

    private static Wire Triangle(double r, double z) => ShapeFactory.Polygon([OnCircle(r, 90, z), OnCircle(r, 210, z), OnCircle(r, 330, z)], closed: true).Value;

    // The handle: four sections on an arch of radius 40 in the XZ plane, each square to it, with 15° cone bosses below
    // both ends, narrowing towards the handle
    private const double ArchRadius = 40;
    private static readonly double ConeTop = 5;
    private static readonly double ConeBottom = 5 + 10 * Math.Tan(15 * Math.PI / 180);

    private static Frame3D ArchPlane(double degrees)
    {
        var t = degrees * Math.PI / 180;
        return At(P(ArchRadius * Math.Cos(t), 0, ArchRadius * Math.Sin(t)), new Vector3D(0, 1, 0), new Vector3D(Math.Sin(t), 0, -Math.Cos(t)));
    }

    private static Face ConeFace(double x)
    {
        var cone = Primitives.Cone(ConeBottom, ConeTop, 10, At(P(x, 0, -10), new Vector3D(0, 1, 0), new Vector3D(0, 0, 1))).Value.Shape;
        return cone.Faces().First(f => f.ToSurface().Value.TryGetCone(out _));
    }

    private static List<Wire> Handle() =>
        [ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(ArchPlane(180), ConeTop)).Value]).Value, ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(ArchPlane(120), 4.5, 3))).Value]).Value, ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(ArchPlane(60), 4.5, 3))).Value]).Value, ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(ArchPlane(0), ConeTop)).Value]).Value];

    // Four sections about the Z axis at radius 30, each square to the circle round it
    private static Frame3D RingPlane(double degrees)
    {
        var t = degrees * Math.PI / 180;
        return At(P(30 * Math.Cos(t), 30 * Math.Sin(t), 0), new Vector3D(0, 0, 1), new Vector3D(-Math.Sin(t), Math.Cos(t), 0));
    }

    private static List<Wire> Ring() =>
        [ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(RingPlane(0), 5)).Value]).Value, Rect(9, 9, RingPlane(90)), ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(RingPlane(180), 6)).Value]).Value, Rect(8, 8, RingPlane(270))];

    private static List<Wire> RingOfThree() =>
        [Rect(9, 9, RingPlane(0)), Rect(9, 9, RingPlane(120)), Rect(9, 9, RingPlane(240))];

    private static SectionPoint Near(Point3D p) => new SectionPoint.Near(p);

    private static LoftConnector Join(int section, Point3D from, Point3D to) => new(section, Near(from), Near(to));

    private static readonly double Corner16 = 8 * Math.Sqrt(2);

    /// <summary>A case: its sections, options, the conditions and connectors for the referee to measure.</summary>
    private sealed record Case(List<Wire> Sections, ModelLoftOptions Options, Dictionary<int, EndCondition> Conditions, List<(int, Point3D, Point3D)> Connectors);

    private static Case Make(List<Wire> sections, ModelLoftOptions options, Dictionary<int, EndCondition>? conditions = null, List<(int, Point3D, Point3D)>? connectors = null) =>
        new(sections, options, conditions ?? [], connectors ?? []);

    private static Dictionary<int, EndCondition> NormalBoth(int last) => new() { [0] = new EndCondition.Normal(), [last] = new EndCondition.Normal() };

    private static Case Spike(string name)
    {
        var duct = new List<Wire> { Circle(10, 0), Square(16, 20) };
        var ductJoins = new[] { 45.0, 135, 225, 315 }.Select(a => (0, OnCircle(10, a, 0), OnCircle(Corner16, a, 20))).ToList();
        var ductOptions = new ModelLoftOptions
        {
            Seams = [Near(ductJoins[0].Item2), Near(ductJoins[0].Item3)],
            Connectors = [.. ductJoins.Skip(1).Select(c => Join(0, c.Item2, c.Item3))],
        };
        var quadrants = new[] { 0.0, 90, 180, 270 }.Select(a => (0, OnCircle(10, a, 0), OnCircle(Corner16, a + 45, 20))).ToList();
        (Point3D, Point3D)[] rectangles = [(P(10, 5, 0), P(-5, 10, 30)), (P(-10, 5, 0), P(-5, -10, 30)), (P(-10, -5, 0), P(5, -10, 30)), (P(10, -5, 0), P(5, 10, 30))];
        var rectangleSections = new List<Wire> { Rect(20, 10, 0, false), Rect(20, 10, 30, true) };
        var rectangleOptions = new ModelLoftOptions
        {
            Seams = [Near(rectangles[0].Item1), Near(rectangles[0].Item2)],
            Connectors = [.. rectangles.Skip(1).Select(p => Join(0, p.Item1, p.Item2))],
        };
        var rectangleJoins = rectangles.Select(p => (0, p.Item1, p.Item2)).ToList();
        var triangleJoins = new List<(int, Point3D, Point3D)>
        {
            (0, OnCircle(Corner16, 45, 0), OnCircle(10, 90, 20)), (0, OnCircle(Corner16, 225, 0), OnCircle(10, 210, 20)), (0, OnCircle(Corner16, 315, 0), OnCircle(10, 330, 20)),
        };
        return name switch
        {
            "duct, connectors" => Make(duct, ductOptions, connectors: ductJoins),
            "duct, automatic" => Make(duct, new ModelLoftOptions(), connectors: ductJoins),
            "duct, connectors, normal both ends" => Make(duct, ductOptions with { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() }, NormalBoth(1), ductJoins),
            "duct, connectors, by parameter" => Make(duct, ductOptions with { Pairing = LoftPairing.Parameter }, connectors: ductJoins),
            "duct, quadrants to corners" => Make(duct, new ModelLoftOptions
            {
                Seams = [Near(quadrants[0].Item2), Near(quadrants[0].Item3)],
                Connectors = [.. quadrants.Skip(1).Select(c => Join(0, c.Item2, c.Item3))],
            }, connectors: quadrants),
            "handle, tangent both ends" => Make(Handle(), new ModelLoftOptions { Start = new SectionCondition.Tangent([ConeFace(-ArchRadius)]), End = new SectionCondition.Tangent([ConeFace(ArchRadius)]) },
                new() { [0] = new EndCondition.TangentTo([ConeFace(-ArchRadius)]), [3] = new EndCondition.TangentTo([ConeFace(ArchRadius)]) }),
            "handle, free" => Make(Handle(), new ModelLoftOptions()),
            "twisted rectangles, connectors" => Make(rectangleSections, rectangleOptions, connectors: rectangleJoins),
            "twisted rectangles, automatic" => Make(rectangleSections, new ModelLoftOptions()),
            "twisted rectangles, connectors, normal both ends" => Make(rectangleSections, rectangleOptions with { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() }, NormalBoth(1), rectangleJoins),
            "square to triangle, automatic" => Make([Square(16, 0), Triangle(10, 20)], new ModelLoftOptions()),
            "square to triangle, connectors" => Make([Square(16, 0), Triangle(10, 20)], new ModelLoftOptions
            {
                Seams = [Near(triangleJoins[0].Item2), Near(triangleJoins[0].Item3)],
                Connectors = [.. triangleJoins.Skip(1).Select(c => Join(0, c.Item2, c.Item3))],
            }, connectors: triangleJoins),
            "ring, closed" => Make(Ring(), new ModelLoftOptions { Closed = true }),
            "ring of three squares, closed" => Make(RingOfThree(), new ModelLoftOptions { Closed = true }),
            _ => throw new ArgumentException(name),
        };
    }

    // By arc length throughout (decision 3050), the option that reparametrizes the sections' curves to pair evenly
    private static readonly ModelLoftOptions Throughout = new() { Pairing = LoftPairing.ArcLengthThroughout };

    private static Case AskedThroughout(Case c) => c with { Options = c.Options with { Pairing = LoftPairing.ArcLengthThroughout } };

    private static LoftedPart Built(Case c)
    {
        var result = Loft(c.Sections.Select(w => (Shape)w), c.Options);
        Assert.True(result.IsSuccess, result.Error?.Message);
        return result.Value;
    }

    // The largest distance from the lateral faces' ends to the sections they should lie on, 51 points along each: the faces
    // are exact, so this is roundoff (the referee's own figure includes its search's)
    private static double FacesOffEnds(Solid solid, List<Wire> sections)
    {
        double worst = 0;
        foreach (var face in solid.Faces())
        {
            var surface = face.ToSurface().Value;
            if (surface.TryGetPlane(out _))
                continue;
            var (u, v) = face.UVBounds().Value;
            foreach (var at in new[] { v.Minimum, v.Maximum })
                for (int i = 0; i <= 50; i++)
                {
                    var p = surface.Evaluate(u.Minimum + u.Length * i / 50, at);
                    worst = Math.Max(worst, sections.Min(w => ((Shape)w).DistanceTo(p)));
                }
        }
        return worst;
    }

    // ---- The spike's fourteen cases, through the referee ----

    [Theory]
    // name, volume, columns, mean twist per pair (degrees, the report's), whether its seams were chosen
    [InlineData("duct, connectors", 5721.736509054349, 5, 0.0, false)]
    [InlineData("duct, automatic", 5721.736509054349, 5, 0.0, true)]
    [InlineData("duct, connectors, normal both ends", 5715.922004705751, 5, 0.0, false)]
    [InlineData("duct, connectors, by parameter", 5721.736509054348, 5, 0.0, false)]
    [InlineData("duct, quadrants to corners", 5159.183886262558, 4, 45.0, false)]
    // The handle and the ring at the figures every precision gives since the integration breaks where a boundary crosses the
    // surface's knots: 4931.015011241718 and 15406.985779733835 before, the default's alone (decision 2978)
    [InlineData("handle, tangent both ends", 4931.0084026063305, 2, 0.0, true)]
    [InlineData("handle, free", 6434.393090935633, 2, 0.0, true)]
    [InlineData("twisted rectangles, connectors", 4000.0, 4, 90.0, false)]
    [InlineData("twisted rectangles, automatic", 6500.0, 4, 0.0, true)]
    [InlineData("twisted rectangles, connectors, normal both ends", 4493.496437401836, 4, 90.0, false)]
    [InlineData("square to triangle, automatic", 3750.0423396407314, 4, 15.0, true)] // the mirror tie, its other way (review 4: ties by the least twist and spread, then order), as the connectors case
    [InlineData("square to triangle, connectors", 3750.0423396407314, 4, 15.0, false)]
    [InlineData("ring, closed", 15406.98645937549, 5, 0.0, true)]
    [InlineData("ring of three squares, closed", 13257.98290653596, 4, 0.0, true)]
    public void The_spikes_cases_build_as_asked_and_the_referee_agrees(string name, double volume, int columns, double twist, bool chosen)
    {
        var c = Spike(name);
        var made = Built(c);
        var solid = made.Part.Solids().Single();
        Assert.True(solid.IsValid);
        Assert.Equal(volume, solid.Volume, Math.Abs(volume) * 1e-8);
        Assert.Equal(columns, made.Report.LateralFaceCount);
        Assert.All(made.Report.Twists, t => Assert.Equal(twist, t.Degrees, 1e-3));
        Assert.Equal(c.Options.Pairing, made.Report.Pairing);
        Assert.Equal(c.Sections.Count, made.Report.Seams.Length);
        Assert.NotNull(made.Part.History);

        // The sections are kept exactly: the faces' ends lie on them to roundoff
        Assert.InRange(FacesOffEnds(solid, c.Sections), 0, 1e-11);
        var figures = LoftMeasure.Measure(solid, c.Sections, c.Options.Closed, c.Conditions, c.Connectors);
        Assert.True(figures.Valid);
        Assert.Null(figures.SelfIntersection);
        // A chosen seam is placed by a search, so its pairing (and the referee's crossings by it) is within 1e-7 of exact
        Assert.InRange(figures.SectionDeviation.Max(), 0, chosen ? 1e-7 : 1e-10);
        if (!name.EndsWith("automatic", StringComparison.Ordinal))
            Assert.All(figures.ConnectorMiss, miss => Assert.InRange(miss, 0, 1e-10));
        foreach (var (section, _) in c.Conditions)
            Assert.InRange(figures.EndAngle[section], 0, 1e-9);
        // The referee's twist is a mean over its iso-lines spaced evenly in each face's u: on a face joined round its loop
        // (decision 94601) they are spaced by the joined u (reparametrized per column), which weighs the bent handle's
        // twist, zero on average, unevenly (0.33°); so it is read on the loft made split, its faces as the spike's
        var twistFigures = made.Report.LateralFaces == LoftLateralFaces.Split ? figures
            : LoftMeasure.Measure(LoftSplit.Made(() => Built(c)).Part.Solids().Single(), c.Sections, c.Options.Closed, c.Conditions, c.Connectors);
        foreach (var t in twistFigures.Twists)
            Assert.Equal(twist, t.Mean, 0.01);
    }

    [Fact]
    public void Ends_meet_their_conditions_as_the_report_says()
    {
        var duct = Built(Spike("duct, connectors, normal both ends")).Report;
        Assert.InRange(duct.Start!.AngleFromNormal!.Value.Degrees, 0, 1e-9);
        Assert.InRange(duct.Start.AngleFromRequested!.Value.Degrees, 0, 1e-9);
        Assert.InRange(duct.End!.AngleFromRequested!.Value.Degrees, 0, 1e-9);
        Assert.IsType<SectionCondition.Perpendicular>(duct.Start.Requested);

        // The handle meets its cone bosses tangent within 1e-9°, and arrives 15° off square, as the cones do
        var handle = Built(Spike("handle, tangent both ends")).Report;
        Assert.InRange(handle.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-9);
        Assert.InRange(handle.End!.AngleFromRequested!.Value.Degrees, 0, 1e-9);
        Assert.Equal(15, handle.Start.AngleFromNormal!.Value.Degrees, 1e-6);

        // A free end says how far off square it arrives, and nothing asked
        var free = Built(Spike("duct, connectors")).Report;
        Assert.Null(free.Start!.AngleFromRequested?.Degrees);
        Assert.Equal(5.71, free.Start.AngleFromNormal!.Value.Degrees, 0.01);
        Assert.Null(Built(Spike("ring, closed")).Report.Start);
    }

    [Fact]
    public void Todays_loft_misses_the_connectors_the_controlled_loft_lands_on()
    {
        var c = Spike("duct, quadrants to corners");
        var today = (Solid)Sweeps.Loft([.. c.Sections.Select(shape => ((IShape)shape).AsShape())]).Value.Shape;
        var figures = LoftMeasure.Measure(today, c.Sections, false, c.Conditions, c.Connectors);
        Assert.All(figures.ConnectorMiss, miss => Assert.InRange(miss, 7.9, 8.1));
        var controlled = LoftMeasure.Measure(Built(c).Part.Solids().Single(), c.Sections, false, c.Conditions, c.Connectors);
        Assert.All(controlled.ConnectorMiss, miss => Assert.InRange(miss, 0, 1e-10));
    }

    [Fact]
    public void The_report_names_every_connector_and_which_were_chosen()
    {
        var given = Built(Spike("duct, connectors")).Report;
        Assert.Equal(4, given.Connectors.Length);
        Assert.Single(given.Connectors, x => x.IsSeam);
        Assert.All(given.Connectors, x => Assert.False(x.IsChosen));
        Assert.Equal(0, given.Connectors[0].From.DistanceTo(OnCircle(10, 45, 0)), 1e-12);
        Assert.Equal(0, given.Connectors[0].To.DistanceTo(OnCircle(Corner16, 45, 20)), 1e-12);

        // A ring of three squares, chosen: each pair's seam and its three other corners, joined in order
        var ring = Built(Spike("ring of three squares, closed")).Report;
        Assert.Equal(12, ring.Connectors.Length);
        Assert.All(ring.Connectors, x => Assert.True(x.IsChosen));
        Assert.Equal(3, ring.Connectors.Count(x => x.IsSeam));
    }

    // ---- The spike's refusals ----

    public static TheoryData<string> Refusals => new()
    {
        "connectors that cross", "squares twisted 180°", "duct normal, weight 3", "duct normal, weight 4", "duct normal, weight 8",
        "tangent to a face the section isn't on", "normal to a section that isn't planar", "a vertex that isn't there",
        "a ring whose connectors don't come round",
    };

    private static (List<Wire> Sections, ModelLoftOptions Options, DiagnosticCode Code) Refusal(string name) => name switch
    {
        "connectors that cross" => ([Square(16, 0), Square(16, 20)], new ModelLoftOptions
        {
            Seams = [Near(OnCircle(Corner16, 45, 0)), Near(OnCircle(Corner16, 45, 20))],
            Connectors = [Join(0, OnCircle(Corner16, 135, 0), OnCircle(Corner16, 225, 20)), Join(0, OnCircle(Corner16, 225, 0), OnCircle(Corner16, 135, 20))],
        }, ModelingDiagnostics.LoftConnectorsCross),
        "squares twisted 180°" => ([Square(16, 0), Square(16, 20)], new ModelLoftOptions { Seams = [Near(OnCircle(Corner16, 45, 0)), Near(OnCircle(Corner16, 225, 20))] },
            ConstructionDiagnostics.LoftFolds),
        "duct normal, weight 3" => ([Circle(10, 0), Square(16, 20)], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(3), End = new SectionCondition.Perpendicular(3) }, ConstructionDiagnostics.LoftFolds),
        "duct normal, weight 4" => ([Circle(10, 0), Square(16, 20)], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(4), End = new SectionCondition.Perpendicular(4) }, ConstructionDiagnostics.LoftFolds),
        "duct normal, weight 8" => ([Circle(10, 0), Square(16, 20)], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(8), End = new SectionCondition.Perpendicular(8) }, ConstructionDiagnostics.LoftFolds),
        "tangent to a face the section isn't on" => (Handle(), new ModelLoftOptions { Start = new SectionCondition.Tangent([ConeFace(ArchRadius)]) }, ModelingDiagnostics.LoftFaceOffSection),
        "normal to a section that isn't planar" => ([ShapeFactory.Polygon([P(10, 10, 0), P(-10, 10, 1), P(-10, -10, 0), P(10, -10, 1)], closed: true).Value, Square(16, 20)],
            new ModelLoftOptions { Start = new SectionCondition.Perpendicular() }, ModelingDiagnostics.NotPlanar),
        "a vertex that isn't there" => ([Square(16, 0), Square(16, 20)], new ModelLoftOptions { Seams = [new SectionPoint.Vertex(7), new SectionPoint.Vertex(0)] },
            ModelingDiagnostics.LoftNoSuchVertex),
        "a ring whose connectors don't come round" => (RingOfThree(), new ModelLoftOptions
        {
            Closed = true,
            Seams = [new SectionPoint.Vertex(0), new SectionPoint.Vertex(0), new SectionPoint.Vertex(0)],
            Connectors = [new LoftConnector(2, new SectionPoint.Vertex(1), new SectionPoint.Vertex(2))],
        }, ModelingDiagnostics.LoftRingTwisted),
        _ => throw new ArgumentException(name),
    };

    [Theory]
    [MemberData(nameof(Refusals))]
    public void The_spikes_bad_requests_are_refused_with_their_codes(string name)
    {
        var (sections, options, code) = Refusal(name);
        var result = Loft(sections.Select(w => (Shape)w), options);
        Assert.True(result.IsFailure);
        if (code == ConstructionDiagnostics.LoftFolds && name.StartsWith("duct normal", StringComparison.Ordinal))
            Assert.True(Folding(result.Error!.Code), result.Error.Code.ToString());
        else
            Assert.Equal(code, result.Error!.Code);
    }

    // A weight that carries the loft too far is a fold the proof finds (construction.loft-folds) or one it can't rule out
    // (modeling.loft-not-proved): at a fold the surface's normal turns over, and only where it vanishes at a sample is the
    // fold shown
    private static bool Folding(DiagnosticCode code) => code == ConstructionDiagnostics.LoftFolds || code == ModelingDiagnostics.LoftNotProved;

    private static Result<LoftedPart> Duct(double start, double end) =>
        Loft([Circle(10, 0), Square(16, 20)], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(start), End = new SectionCondition.Perpendicular(end) });

    [Fact]
    public void A_weight_that_folds_the_loft_is_told_the_largest_that_builds()
    {
        // Both ends too heavy, and neither alone can be eased enough: both scaled alike
        var error = Duct(4, 4).Error!;
        Assert.True(Folding(error.Code));
        var start = error.Values.Single(x => x.Name == "largest-start-weight").Value;
        var end = error.Values.Single(x => x.Name == "largest-end-weight").Value;
        Assert.Equal(1, error.Values.Single(x => x.Name == "scaled-alike").Value);
        Assert.Equal(start, end);
        Assert.InRange(start, 2.9, 3);
        Assert.Contains("scaled alike", error.Message, StringComparison.Ordinal);
        // The weights said build, and a hundredth more fold: the weight only just folds there
        Assert.True(Duct(start, end).IsSuccess);
        Assert.True(Duct(start + 0.01, end + 0.01).IsFailure);
    }

    [Fact]
    public void Where_one_end_folds_the_loft_that_end_alone_is_eased()
    {
        // The start's 5 folds the loft; the end's 1 is kept as asked, and the start alone builds up to its limit (the review:
        // scaling both alike said 3.93 and 0.787, where 3.94 with the end at 1 builds)
        var error = Duct(5, 1).Error!;
        Assert.True(Folding(error.Code));
        var start = error.Values.Single(x => x.Name == "largest-start-weight").Value;
        Assert.DoesNotContain(error.Values, x => x.Name == "largest-end-weight");
        Assert.DoesNotContain(error.Values, x => x.Name == "scaled-alike");
        Assert.InRange(start, 3.9, 4.0);
        Assert.Contains("with the end's weight as asked, the start's builds up to", error.Message, StringComparison.Ordinal);
        Assert.True(Duct(start, 1).IsSuccess);
        Assert.True(Duct(start + 0.05, 1).IsFailure);
        // And the other way round
        var mirrored = Duct(1, 5).Error!;
        Assert.InRange(mirrored.Values.Single(x => x.Name == "largest-end-weight").Value, 3.9, 4.0);
        Assert.DoesNotContain(mirrored.Values, x => x.Name == "largest-start-weight");

        // One end's condition alone: only that end is said
        var one = Loft([Circle(10, 0), Square(16, 20)], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(5) }).Error!;
        Assert.True(Folding(one.Code));
        Assert.InRange(one.Values.Single(x => x.Name == "largest-start-weight").Value, 1.5, 2.5);
        Assert.DoesNotContain(one.Values, x => x.Name == "largest-end-weight");
    }

    [Fact]
    public void A_twist_short_of_half_a_turn_builds_and_half_a_turn_pinches()
    {
        foreach (var (turn, seam) in new[] { (-10.0, 215.0), (10.0, 235.0) })
        {
            var result = Loft([Square(16, 0), Square(16, 20, turn)], new ModelLoftOptions { Seams = [Near(OnCircle(Corner16, 45, 0)), Near(OnCircle(Corner16, seam, 20))] });
            Assert.True(result.IsSuccess, result.Error?.Message);
            Assert.Equal(1732.59, result.Value.Part.Solids().Single().Volume, 0.01);
            Assert.Equal(turn < 0 ? 170 : -170, result.Value.Report.Twists[0].Degrees, 1e-6);
        }
        // Squares turned 179° and circles 179.5° are valid, and are built (the review: they were refused as folds)
        var squares = Loft([Square(16, 0), Square(16, 20, -1)], new ModelLoftOptions { Seams = [Near(OnCircle(Corner16, 45, 0)), Near(OnCircle(Corner16, 224, 20))] });
        Assert.True(squares.IsSuccess, squares.Error?.Message);
        Assert.Equal(179, squares.Value.Report.Twists[0].Degrees, 1e-6);
        // Circles turned by their seams: a quarter, 179° and 179.5° build. At 179.9° the waist's two sides are nearer than
        // the crossing check can part, which is said as not shown, not as a fold; half a turn pinches at the middle
        Assert.Equal(90, Circles(90).Value.Report.Twists[0].Degrees, 1e-6);
        Assert.Equal(179, Circles(179).Value.Report.Twists[0].Degrees, 1e-6);
        Assert.Equal(179.5, Circles(179.5).Value.Report.Twists[0].Degrees, 1e-6);
        var close = Circles(179.9).Error!;
        Assert.Equal(ModelingDiagnostics.LoftNotProved, close.Code);
        Assert.Contains("couldn't be shown not to run into itself", close.Message, StringComparison.Ordinal);
        var half = Circles(180);
        Assert.Equal(ConstructionDiagnostics.LoftFolds, half.Error!.Code);
        Assert.Contains("pinches", half.Error.Message, StringComparison.Ordinal);
    }

    // Two 12 x 4 ellipses a quarter turn apart and an ellipse to a circle: their curves as made pair 28.7% and 7.2% of a face
    // from equal arc length (the review's figures, decision 2718); by arc length throughout, reparametrized, within the
    // tolerance (decisions 3075 and 3050)
    private static Wire E(double z, double degrees, double a = 12, double b = 4, double far = 0) =>
        ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(At(P(far, 2 * far, z), new Vector3D(Math.Cos(degrees * Math.PI / 180), Math.Sin(degrees * Math.PI / 180), 0), new Vector3D(0, 0, 1)), a, b))).Value]).Value;

    // The largest difference between the arc-length fractions along each lateral face's two end iso-curves, integrated from
    // the surface alone (Gauss-Legendre, 8 points on each of 400 cells): for a two-section loft, its pairing, measured
    // without the loft's own measure
    private static double SurfacePairing(Solid solid)
    {
        double[] x = [-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498, 0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
        double[] w = [0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620, 0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];
        double worst = 0;
        foreach (var face in solid.Faces())
        {
            var surface = face.ToSurface().Value;
            if (surface.TryGetPlane(out _))
                continue;
            var (u, v) = face.UVBounds().Value;
            const int cells = 400;
            var f = new double[2, cells + 1];
            for (int e = 0; e < 2; e++)
            {
                var at = e == 0 ? v.Minimum : v.Maximum;
                for (int c = 0; c < cells; c++)
                {
                    double a = u.Minimum + u.Length * c / cells, b = u.Minimum + u.Length * (c + 1) / cells, sum = 0;
                    for (int g = 0; g < 8; g++)
                        sum += w[g] * surface.Derivatives((a + b) / 2 + (b - a) / 2 * x[g], at, 1).DerivativeU.Magnitude;
                    f[e, c + 1] = f[e, c] + sum * (b - a) / 2;
                }
            }
            for (int c = 0; c <= cells; c++)
                worst = Math.Max(worst, Math.Abs(f[0, c] / f[0, cells] - f[1, c] / f[1, cells]));
        }
        return worst;
    }

    [Theory]
    // sections, before (the curves as made), the volume
    [InlineData("turned ellipses", 0.2869, 3334.0703183467913)]
    [InlineData("ellipse to circle", 0.0722, 3593.5797471301303)]
    [InlineData("ellipses turned 30", 0.1738, 3065.3668358037785)]
    [InlineData("slot to ellipse", 0.1017, 6648.064775617573)]
    [InlineData("blob to turned ellipse", 0.1781, 4980.940597730086)]
    [InlineData("turned ellipses, far from the origin", 0.2869, 3334.0703183687974)]
    public void By_arc_length_throughout_sections_that_don_t_run_evenly_are_reparametrized(string name, double before, double volume)
    {
        List<Wire> sections = name switch
        {
            "turned ellipses" => [E(0, 0), E(20, 90)],
            "ellipse to circle" => [E(0, 0), Circle(8, 20)],
            "ellipses turned 30" => [E(0, 0), E(20, 30)],
            "slot to ellipse" => [Slot(), E(25, 90, 12, 6)],
            "blob to turned ellipse" => [Blob(), E(25, 70, 11, 5)],
            "turned ellipses, far from the origin" => [E(0, 0, far: 1e5), E(20, 90, far: 1e5)],
            _ => throw new ArgumentException(name),
        };
        var result = Loft(sections.Select(w => (Shape)w), Throughout);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.DoesNotContain(result.Diagnostics, d => d.Code == ModelingDiagnostics.LoftPairingApproximate);
        var made = result.Value;
        Assert.Equal(LoftPairing.ArcLengthThroughout, made.Report.Pairing);
        var solid = made.Part.Solids().Single();
        Assert.True(solid.IsValid);
        Assert.Equal(volume, solid.Volume, volume * 1e-8);
        // Paired within the tolerance, by the loft's measure and by the surfaces' own arc length alike, where the curves as
        // made were paired 'before' apart (the same sections by parameter, whose curves are as made)
        Assert.InRange(made.Report.PairingDeviation.Value, 0, 1e-5);
        // On every span of the sections' curves across each face, every peak refined: measured (decision 98702)
        Assert.Equal(FigureBasis.Measured, made.Report.PairingDeviation.Basis);
        // (measured face by face on the loft made split, LoftSplit: a loop joined into one face round, decision 94601, is
        // the same surfaces, its pairing between joined points as theirs)
        Assert.InRange(SurfacePairing(LoftSplit.Made(() => Loft(sections.Select(w => (Shape)w), Throughout)).Value.Part.Solids().Single()), 0, 1e-5);
        Assert.Equal(before, SurfacePairing(LoftSplit.Made(() => Built(Make(sections, new ModelLoftOptions { Pairing = LoftPairing.Parameter }))).Part.Solids().Single()), 1e-3);
        // The sections are kept: the faces' ends lie within the fit's 1e-8 mm of them (decision 3308; the far pair, 2.2e5
        // from the origin, within its rounding floor, 1e-13 of that)
        Assert.InRange(FacesOffEnds(solid, sections), 0, name.EndsWith("origin", StringComparison.Ordinal) ? 3e-8 : 1e-8);
        var figures = LoftMeasure.Measure(solid, sections, false, new Dictionary<int, EndCondition>(), []);
        Assert.True(figures.Valid);
        Assert.Null(figures.SelfIntersection);
        Assert.InRange(figures.SectionDeviation.Max(), 0, 1e-7);
    }

    [Fact]
    public void A_pairing_that_strays_from_the_rule_is_measured_between_sections_and_warned_of()
    {
        // Two 12 x 4 ellipses a quarter turn apart: by arc length each strays from even, and against each other twice as
        // far, 28.7% of a face (the review's figure); an ellipse to a circle 7.2%
        Wire E(double z, Vector3D x) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(At(P(0, 0, z), x, new Vector3D(0, 0, 1)), 12, 4))).Value]).Value;
        foreach (var (sections, expected) in new[] { (new[] { E(0, new Vector3D(1, 0, 0)), E(20, new Vector3D(0, 1, 0)) }, 0.2869), (new[] { E(0, new Vector3D(1, 0, 0)), Circle(8, 20) }, 0.0722) })
        {
            var result = Loft(sections.Select(w => (Shape)w));
            Assert.True(result.IsSuccess, result.Error?.Message);
            Assert.Equal(expected, result.Value.Report.PairingDeviation.Value, 1e-3);
            var warning = Assert.Single(result.Diagnostics, d => d.Code == ModelingDiagnostics.LoftPairingApproximate);
            Assert.Equal(result.Value.Report.PairingDeviation.Value, warning.Values.Single(x => x.Name == "largest").Value);
            Assert.Equal(0, warning.Values.Single(x => x.Name == "section").Value);
            // The part between two joined points it is in, from the seam: a face where the loop is split; counted against
            // the faces made split
            Assert.InRange(warning.Values.Single(x => x.Name == "face").Value, 0, LoftSplit.Made(() => Loft(sections.Select(w => (Shape)w))).Value.Report.LateralFaceCount - 1);
            // Measured on every span, every peak refined (decision 98702): not below the faces' own arc length's departure,
            // taken densely on the loft made split (400 cells a face by Gauss), within that measure's integration (1e-9)
            var surface = SurfacePairing(LoftSplit.Made(() => Loft(sections.Select(w => (Shape)w))).Value.Part.Solids().Single());
            Console.WriteLine($"pairing: stated {result.Value.Report.PairingDeviation}, the surfaces' {surface:G9}");
            Assert.Equal(FigureBasis.Measured, result.Value.Report.PairingDeviation.Basis);
            Assert.True(result.Value.Report.PairingDeviation.Value >= surface - 1e-9, $"{result.Value.Report.PairingDeviation.Value:G17} below {surface:G17}");
        }
        // Lines, circles and a duct of both: within a thousandth, so no warning
        foreach (var name in new[] { "duct, connectors", "twisted rectangles, connectors", "ring, closed", "square to triangle, automatic" })
        {
            var c = Spike(name);
            var result = Loft(c.Sections.Select(w => (Shape)w), c.Options);
            Assert.InRange(result.Value.Report.PairingDeviation.Value, 0, 1e-6);
            Assert.DoesNotContain(result.Diagnostics, d => d.Code == ModelingDiagnostics.LoftPairingApproximate);
        }
    }

    [Fact]
    public void Several_sections_and_end_conditions_pair_by_arc_length_throughout_too()
    {
        // A vase of circles and turned ellipses, free and square to its ends; the handle's tangent ends (the spike's cases)
        List<Wire> vase = [Circle(10, 0), E(15, 45, 12, 7), Circle(6, 30), E(45, 0, 9, 6)];
        foreach (var (options, volume) in new[] { (Throughout, 9203.841692887394), (Throughout with { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() }, 9276.736517400896) })
        {
            var result = Loft(vase.Select(w => (Shape)w), options);
            Assert.True(result.IsSuccess, result.Error?.Message);
            Assert.DoesNotContain(result.Diagnostics, d => d.Code == ModelingDiagnostics.LoftPairingApproximate);
            var solid = result.Value.Part.Solids().Single();
            Assert.True(solid.IsValid);
            Assert.Equal(volume, solid.Volume, volume * 1e-8);
            Assert.InRange(result.Value.Report.PairingDeviation.Value, 0, 1e-5);
            Assert.InRange(FacesOffEnds(solid, vase), 0, 1e-8);
            if (options.Start is SectionCondition.Perpendicular)
                Assert.InRange(result.Value.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-9);
        }
        // The handle's ellipses pair with its circles by arc length throughout: 4931.0084026063305 and 6434.393090935633 by
        // arc length, 3.1% of a face from it
        foreach (var (name, volume) in new[] { ("handle, tangent both ends", 4967.9052729170126), ("handle, free", 6347.6090785291963) })
        {
            var c = AskedThroughout(Spike(name));
            var made = Built(c);
            var solid = made.Part.Solids().Single();
            Assert.True(solid.IsValid);
            Assert.Equal(volume, solid.Volume, volume * 1e-8);
            Assert.InRange(made.Report.PairingDeviation.Value, 0, 1e-5);
            Assert.InRange(FacesOffEnds(solid, c.Sections), 0, 1e-8);
            if (c.Options.Start is SectionCondition.Tangent)
                Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-9);
        }
    }

    [Fact]
    public void Where_the_tolerance_can_t_be_met_the_loft_is_built_as_its_curves_were_made_and_warned_of()
    {
        // Two closed Béziers of degree 9: composed exactly either was of degree 27, past the kernel's 25, and fell back
        // (0.035 of a face); fitted (decision 3308), they pair evenly at degree 9, within 1e-8 mm of the curves run evenly
        Wire Loop(double z, double turn)
        {
            var points = Enumerable.Range(0, 9).Select(i => OnCircle(8 + 3 * Math.Cos(3 * i * 40 * Math.PI / 180), i * 40 + turn, z)).Append(OnCircle(11, turn, z)).ToArray();
            return ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new BezierCurve3D(points)).Value]).Value;
        }
        List<Wire> loops = [Loop(0, 0), Loop(20, 25)];
        var result = Loft(loops.Select(w => (Shape)w), Throughout);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.DoesNotContain(result.Diagnostics, d => d.Code == ModelingDiagnostics.LoftPairingApproximate);
        Assert.InRange(result.Value.Report.PairingDeviation.Value, 0, 1e-5);
        Assert.InRange(SurfacePairing(result.Value.Part.Solids().Single()), 0, 1e-5);
        Assert.Equal(9, result.Value.Report.LargestDegree.U);
        Assert.InRange(FacesOffEnds(result.Value.Part.Solids().Single(), loops), 0, 1e-8);

        // A ring of ellipses whose reparametrized loft can't be shown not to run into itself: the loft as made, as before
        // this change (its volume then), warned of
        List<Wire> ring = [Ellipse(RingPlane(0), 6, 3), Ellipse(RingPlane(90), 5, 4), ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(RingPlane(180), 4)).Value]).Value, Ellipse(RingPlane(270), 7, 2.5)];
        var closed = Loft(ring.Select(w => (Shape)w), Throughout with { Closed = true });
        Assert.True(closed.IsSuccess, closed.Error?.Message);
        Assert.Single(closed.Diagnostics, d => d.Code == ModelingDiagnostics.LoftPairingApproximate);
        Assert.Equal(0.0691, closed.Value.Report.PairingDeviation.Value, 1e-3);
        Assert.Equal(10388.471867509124, closed.Value.Part.Solids().Single().Volume, 1e-4);

        // Lines, circles and a duct of both pair within the tolerance as made, so they are as they were, and unwarned
        foreach (var name in new[] { "duct, connectors", "twisted rectangles, connectors", "ring, closed", "square to triangle, automatic" })
        {
            var c = AskedThroughout(Spike(name));
            var made = Loft(c.Sections.Select(w => (Shape)w), c.Options);
            Assert.InRange(made.Value.Report.PairingDeviation.Value, 0, 1e-6);
            Assert.DoesNotContain(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftPairingApproximate);
        }
    }

    // Five ellipses turning a third of a turn (or, `turn` 1.5, half a turn); a line and a rational Bézier (a D, its end
    // weights 1 and 2 or 3) between ellipses: the D's curve is reparametrized by a Möbius map to unit end weights, so its
    // face can't be evened and warns in the first try too. Paired evenly, the half turn can't be proved free of folds and
    // crossings; the third of a turn, and the D among ellipses, are since decision 3422
    private static List<Wire> FiveEllipses(double turn = 1) => [E(0, 0, 12, 4), E(10, 30 * turn, 10, 5), E(20, 60 * turn, 9, 6), E(30, 90 * turn, 12, 4), E(40, 120 * turn, 8, 3)];

    private static Wire D(double z, double endWeight)
    {
        var arc = new Bezier([P(10, -4, z), P(14, 8, z), P(-14, 8, z), P(-10, -4, z)], [1, 1.5, 1, endWeight]).Edge;
        return ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(-10, -4, z), P(10, -4, z)).Value, arc]).Value;
    }

    [Theory]
    // sections, the volume by arc length (and so as built when the loft paired evenly is refused)
    [InlineData("five ellipses, half a turn", 6051.9529795459075)]
    public void Where_the_loft_paired_evenly_is_refused_the_loft_as_made_is_built_and_warned_of_once_with_why(string name, double volume)
    {
        Assert.Equal("five ellipses, half a turn", name);
        var sections = FiveEllipses(1.5);
        var byLength = Loft(sections.Select(w => (Shape)w));
        var result = Loft(sections.Select(w => (Shape)w), Throughout);
        Assert.True(result.IsSuccess, result.Error?.Message);
        // The pinned volume is the faces' made split (decision 2712); joined into one face round (decision 94601), the same
        // shape, its volume integrated over the one face reads 1.2e-11 of it away. Off Windows both differ by up to a few
        // parts in 1e10, the last bits of the platform's tangents magnified by OCCT's conversion of short arcs of a conic
        // (Linux gives 6051.9529774577195; decision 99702)
        var windows = OperatingSystem.IsWindows();
        Assert.Equal(volume, LoftSplit.Made(() => Loft(sections.Select(w => (Shape)w))).Value.Part.Solids().Single().Volume, volume * (windows ? 1e-12 : 1e-8));
        Assert.Equal(volume, byLength.Value.Part.Solids().Single().Volume, volume * (windows ? 1e-10 : 1e-8));
        // The loft as made, to the bit (decision 3051)
        Assert.Equal(byLength.Value.Part.Solids().Single().Volume, result.Value.Part.Solids().Single().Volume);
        Assert.Equal(PolesHash(byLength.Value.Part.Solids().Single()), PolesHash(result.Value.Part.Solids().Single()));
        Assert.Equal(LoftPairing.ArcLengthThroughout, result.Value.Report.Pairing);
        // Warned of once, the first try's warnings dropped: the figure the report's, and why it was built as made
        var warning = Assert.Single(result.Diagnostics, d => d.Code == ModelingDiagnostics.LoftPairingApproximate);
        Assert.Equal(result.Value.Report.PairingDeviation.Value, warning.Values.Single(x => x.Name == "largest").Value);
        Assert.Equal(1, warning.Values.Single(x => x.Name == "fell-back").Value);
        Assert.Contains("couldn't be proved free of folds and crossings, so it is built with its curves as made", warning.Message, StringComparison.Ordinal);
    }

    [Theory]
    // Refused paired evenly before decision 3422 (patches of a face that the crossing search couldn't part, which the face
    // is proved one-to-one across), so built as made by arc length (6,034.3163 and 5,741.7589); now built paired evenly.
    // Checked independently once (lane LNP's probe): cut square to the loft every 2 or 4 mm, no cut's outline (100 points
    // an edge) crosses itself
    [InlineData("five ellipses", 6017.19947329296)]
    [InlineData("D, ellipse, D, ellipses", 5761.614883838298)]
    public void Where_the_loft_paired_evenly_is_proved_it_is_built_so(string name, double volume)
    {
        List<Wire> sections = name == "five ellipses" ? FiveEllipses() : [D(0, 2), E(10, 30, 10, 5), D(20, 3), E(30, 90, 12, 4), E(40, 120, 8, 3)];
        var result = Loft(sections.Select(w => (Shape)w), Throughout);
        Assert.True(result.IsSuccess, result.Error?.Message);
        var solid = result.Value.Part.Solids().Single();
        Assert.True(solid.IsValid);
        Assert.Equal(volume, solid.Volume, volume * 1e-9);
        Assert.Equal(LoftPairing.ArcLengthThroughout, result.Value.Report.Pairing);
        Assert.DoesNotContain(result.Diagnostics, d => d.Values.Any(v => v.Name == "fell-back"));
    }

    [Fact]
    public void Where_the_loft_paired_evenly_builds_its_warnings_stand()
    {
        // The same five ellipses square to their ends build paired evenly, unwarned; a D among ellipses not refused
        // warns once, as its first try did, without fell-back
        var square = Loft(FiveEllipses().Select(w => (Shape)w), Throughout with { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() });
        Assert.True(square.IsSuccess, square.Error?.Message);
        Assert.InRange(square.Value.Report.PairingDeviation.Value, 0, 1e-5);
        Assert.DoesNotContain(square.Diagnostics, d => d.Code == ModelingDiagnostics.LoftPairingApproximate);
        var d = Loft([D(0, 2), E(20, 30, 10, 5)], Throughout);
        Assert.True(d.IsSuccess, d.Error?.Message);
        var warning = Assert.Single(d.Diagnostics, x => x.Code == ModelingDiagnostics.LoftPairingApproximate);
        Assert.Equal(d.Value.Report.PairingDeviation.Value, warning.Values.Single(x => x.Name == "largest").Value);
        Assert.DoesNotContain(warning.Values, x => x.Name == "fell-back");
    }

    // A hash of every B-spline face's poles, weights and knots, in the solid's face order: the faces to the bit; then, after a
    // slash, its plain faces' (LoftCatalogue.PolesHash)
    internal static string PolesHash(Solid solid) => LoftCatalogue.PolesHash(solid.Faces());

    [Theory]
    // The default, by arc length, to the bit as at 6f16d17d7 (decision 3050): its faces' poles, weights and knots, its
    // volume and its warning, as 6f16d17d7 built them (after the slash, its planar caps: review 1 of SW1, S2)
    [InlineData(false, "0609615DC29745F0/BFE0CB35EAE6ECD3", 3635.0311327227473)]
    [InlineData(true, "EDAC00082BB9B162/BFE0CB35EAE6ECD3", 3485.2424800473473)]
    public void By_arc_length_the_turned_ellipses_are_as_they_were_to_the_bit(bool normalEnds, string hash, double volume)
    {
        var options = normalEnds ? new ModelLoftOptions { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() } : new ModelLoftOptions();
        // Made split (LoftSplit): the hash pins the columns' poles, as before the joins of decision 94601
        var result = LoftSplit.Made(() => Loft([E(0, 0), E(20, 90)], options));
        Assert.True(result.IsSuccess, result.Error?.Message);
        var solid = result.Value.Part.Solids().Single();
        LoftValues.AssertHash(hash, PolesHash(solid));
        LoftValues.AssertValues(normalEnds ? "ellipses turned|square" : "ellipses turned|free", solid.Faces());
        // To the bit on Windows; off it, within what its last bits can do (LoftValues)
        Assert.Equal(volume, solid.Volume, OperatingSystem.IsWindows() ? 0 : volume * 1e-8);
        // The figure as before, raised by its rounding allowance (decision 98701) and what its peak could still rise in its
        // last bracket (decision 98704)
        var bits = OperatingSystem.IsWindows() ? 0 : 1e-7;
        Assert.InRange(result.Value.Report.PairingDeviation.Value, 0.2869258027382369 - bits, 0.2869258027382369 + 1e-10 + bits);
        var warning = Assert.Single(result.Diagnostics, d => d.Code == ModelingDiagnostics.LoftPairingApproximate);
        Assert.Equal("Between joined points 1 and 2, sections 1 and 2 are paired up to 28.7 % of the width between them from equal arc length: their exact curves don't run evenly together there. Connectors place points exactly where they matter.", warning.Message);
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e3)]
    public void Tiny_or_huge_turned_ellipses_pair_alike_by_arc_length_throughout(double scale)
    {
        Wire S(Wire w) => w.Scaled(scale);
        List<Wire> sections = [S(E(0, 0)), S(E(20, 90))];
        var result = Loft(sections.Select(w => (Shape)w), Throughout);
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.DoesNotContain(result.Diagnostics, d => d.Code == ModelingDiagnostics.LoftPairingApproximate);
        Assert.InRange(result.Value.Report.PairingDeviation.Value, 0, 1e-5);
        Assert.Equal(3334.0703183467913 * scale * scale * scale, result.Value.Part.Solids().Single().Volume, 1e-7 * scale * scale * scale * 3334);
    }

    private static Wire Ellipse(Frame3D frame, double a, double b) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(frame, a, b))).Value]).Value;

    private static Wire Blob() => ShapeFactory.FromEdgesInAnyOrder([new Spline([P(10, 0, 0), P(3, 6, 0), P(-8, 7, 0), P(-6, -2, 0), P(2, -9, 0)], periodic: true).Edge]).Value;

    private static Wire Slot() => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(-10, -5, 0), P(10, -5, 0)).Value, new ThreePointArc(P(10, -5, 0), P(15, 0, 0), P(10, 5, 0)).Edge,
                              ShapeFactory.Line(P(10, 5, 0), P(-10, 5, 0)).Value, new ThreePointArc(P(-10, 5, 0), P(-15, 0, 0), P(-10, -5, 0)).Edge]).Value;

    private static Result<LoftedPart> Circles(double turn) =>
        Loft([Circle(10, 0), Circle(10, 20)], new ModelLoftOptions { Seams = [Near(OnCircle(10, 0, 0)), Near(OnCircle(10, turn, 20))] });

    // ---- Adversarial cases (tried before hand-back) ----

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void A_tiny_or_huge_duct_is_built_alike(double scale)
    {
        Wire Scaled(Wire w) => Scale([(Shape)w], scale, P(0, 0, 0)).Wires()[0];
        var made = Built(Make([Scaled(Circle(10, 0)), Scaled(Square(16, 20))], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() }));
        var solid = made.Part.Solids().Single();
        Assert.Equal(5715.922004705751 * scale * scale * scale, solid.Volume, 1e-8 * 5715.9 * scale * scale * scale);
        Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-9);
        Assert.InRange(made.Report.End!.AngleFromRequested!.Value.Degrees, 0, 1e-9);
    }

    [Fact]
    public void Connectors_that_meet_or_cross_the_seams_are_refused()
    {
        ModelLoftOptions With(params LoftConnector[] connectors) => new() { Seams = [new SectionPoint.Vertex(0), new SectionPoint.Vertex(0)], Connectors = [.. connectors] };
        var sections = new Shape[] { Square(16, 0), Square(16, 20) };
        // Two connectors from one vertex of the first section: the face between their ends on the second closes to it
        // there (decision 3286), a triangle, where they were refused before
        var meet = Loft(sections, With(new LoftConnector(0, new SectionPoint.Vertex(1), new SectionPoint.Vertex(1)), new LoftConnector(0, new SectionPoint.Vertex(1), new SectionPoint.Vertex(2))));
        Assert.True(meet.IsSuccess, meet.Error?.Message);
        Assert.True(((Shape)meet.Value.Part.Solids().Single()).IsValid);
        // One that ends on the other section's seam, from elsewhere
        var seam = Loft(sections, With(new LoftConnector(0, new SectionPoint.Vertex(2), new SectionPoint.Vertex(0))));
        Assert.Equal(ModelingDiagnostics.LoftConnectorsCross, seam.Error!.Code);
        Assert.Equal(0, seam.Error.Values.Single(x => x.Name == "section").Value);
        // The seams given again as a connector are the seams
        Assert.True(Loft(sections, With(new LoftConnector(0, new SectionPoint.Vertex(0), new SectionPoint.Vertex(0)))).IsSuccess);
    }

    [Fact]
    public void Vertices_name_connectors_and_connectors_alone_place_the_seams()
    {
        // Each corner joined to the next one round: a quarter turn, by vertices
        var byVertex = Built(Make([Square(16, 0), Square(16, 20)], new ModelLoftOptions
        {
            Seams = [new SectionPoint.Vertex(0), new SectionPoint.Vertex(1)],
            Connectors = [new LoftConnector(0, new SectionPoint.Vertex(1), new SectionPoint.Vertex(2)), new LoftConnector(0, new SectionPoint.Vertex(2), new SectionPoint.Vertex(3))],
        }));
        Assert.Equal(90, byVertex.Report.Twists[0].Degrees, 1e-6);
        Assert.Equal(3413.333333333333, byVertex.Part.Solids().Single().Volume, 1e-6);
        // With no seams the first connector is the seam, and the rest follow it
        var alone = Built(Make([Square(16, 0), Square(16, 20)], new ModelLoftOptions
        {
            Connectors = [new LoftConnector(0, new SectionPoint.Vertex(0), new SectionPoint.Vertex(1)), new LoftConnector(0, new SectionPoint.Vertex(2), new SectionPoint.Vertex(3))],
        }));
        Assert.Equal(90, alone.Report.Twists[0].Degrees, 1e-6);
        Assert.Equal(0, alone.Report.Seams[1].DistanceTo(Square(16, 20).Vertices()[1].Point), 1e-12);
    }

    [Fact]
    public void A_connector_beside_a_vertex_leaves_a_sliver_of_a_face_that_builds()
    {
        // The circle's 45.0001° point joined to the square's corner: a face a ten-thousandth of a degree wide
        var made = Built(Make([Square(16, 0), Circle(10, 20)], new ModelLoftOptions { Connectors = [Join(0, OnCircle(Corner16, 45, 0), OnCircle(10, 45.0001, 20))] }));
        Assert.Equal(5, made.Report.LateralFaceCount);
        Assert.True(made.Part.Solids().Single().IsValid);
        Assert.InRange(FacesOffEnds(made.Part.Solids().Single(), [Square(16, 0), Circle(10, 20)]), 0, 1e-11);
    }

    [Fact]
    public void A_tangent_end_at_a_sections_corners_follows_both_faces()
    {
        // A box's top, carried on up its sides: at every corner along the box's own edge
        var box = Primitives.Box(20, 20, 10, At(P(-10, -10, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))).Value.Shape;
        var sides = box.Faces().Where(f => Math.Abs(f.NormalAt().Z) < 1e-9).ToList();
        var top = ShapeFactory.Polygon([P(10, 10, 10), P(-10, 10, 10), P(-10, -10, 10), P(10, -10, 10)], closed: true).Value;
        var c = Make([top, Square(10, 30)], new ModelLoftOptions { Start = new SectionCondition.Tangent(sides) }, new() { [0] = new EndCondition.TangentTo(sides) });
        var made = Built(c);
        Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-9);
        Assert.InRange(made.Report.Start.AngleFromNormal!.Value.Degrees, 0, 1e-9);
        Assert.InRange(LoftMeasure.Measure(made.Part.Solids().Single(), c.Sections, false, c.Conditions, []).EndAngle[0], 0, 1e-9);

        // A frustum's slanted sides, and every face of it given (its caps hold the section too, and are passed over)
        var frustum = (Solid)Sweeps.Loft([.. ((IEnumerable<Wire>)[Square(30, -10), Square(20, 0)]).Select(shape => ((IShape)shape).AsShape())], new LoftOptions { Ruled = true }).Value.Shape;
        var slants = frustum.Faces().Where(f => Math.Abs(f.NormalAt().Z) < 0.99).ToList();
        foreach (var faces in new[] { slants, [.. frustum.Faces()] })
        {
            var d = Make([Square(20, 0), Square(10, 20)], new ModelLoftOptions { Start = new SectionCondition.Tangent(faces), End = new SectionCondition.Perpendicular() },
                         new() { [0] = new EndCondition.TangentTo(slants), [1] = new EndCondition.Normal() });
            var tapered = Built(d);
            Assert.InRange(tapered.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-9);
            Assert.Equal(26.57, tapered.Report.Start.AngleFromNormal!.Value.Degrees, 0.01);
            Assert.All(LoftMeasure.Measure(tapered.Part.Solids().Single(), d.Sections, false, d.Conditions, []).EndAngle.Where(double.IsFinite), a => Assert.InRange(a, 0, 1e-9));
        }
    }

    [Fact]
    public void A_cap_face_alone_is_refused_as_carrying_on_within_the_section()
    {
        var box = Primitives.Box(20, 20, 10, At(P(-10, -10, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))).Value.Shape;
        var cap = box.Faces().Where(f => f.NormalAt().Z > 0.5).ToList();
        var top = ShapeFactory.Polygon([P(10, 10, 10), P(-10, 10, 10), P(-10, -10, 10), P(10, -10, 10)], closed: true).Value;
        var result = Loft([top, Square(10, 30)], new ModelLoftOptions { Start = new SectionCondition.Tangent(cap) });
        Assert.Equal(ModelingDiagnostics.LoftFaceInSection, result.Error!.Code);
    }

    [Fact]
    public void A_spline_section_pairs_by_arc_length_or_parameter_and_says_how_far_off()
    {
        var blob = ShapeFactory.FromEdgesInAnyOrder([new Spline([P(10, 0, 0), P(3, 6, 0), P(-8, 7, 0), P(-6, -2, 0), P(2, -9, 0)], periodic: true).Edge]).Value;
        var byLength = Built(Make([blob, Circle(8, 25)], new ModelLoftOptions()));
        var byParameter = Built(Make([blob, Circle(8, 25)], new ModelLoftOptions { Pairing = LoftPairing.Parameter }));
        var throughout = Built(Make([blob, Circle(8, 25)], Throughout));
        // A B-spline's parameter isn't its arc length: within each face the exact curve is paired by its parameter, which
        // strays from equal arc length by about 5% of the face here, and is said; by parameter it is exact; by arc length
        // throughout it is reparametrized to pair within the tolerance (decisions 3075 and 3050)
        Assert.Equal(0.0509, byLength.Report.PairingDeviation.Value, 1e-3);
        Assert.InRange(byParameter.Report.PairingDeviation.Value, 0, 1e-4);
        Assert.InRange(throughout.Report.PairingDeviation.Value, 0, 1e-5);
        Assert.Equal(5272.159975168117, byLength.Part.Solids().Single().Volume, 1e-6);
        Assert.Equal(5273.816744994884, byParameter.Part.Solids().Single().Volume, 1e-6);
        Assert.Equal(5249.05566807618, throughout.Part.Solids().Single().Volume, 1e-6);
        foreach (var made in new[] { byLength, byParameter })
            Assert.InRange(FacesOffEnds(made.Part.Solids().Single(), [blob, Circle(8, 25)]), 0, 1e-11);
        // Reparametrized, the section's curve is a fit within 1e-8 mm (decision 3308)
        Assert.InRange(FacesOffEnds(throughout.Part.Solids().Single(), [blob, Circle(8, 25)]), 0, 1e-8);
    }

    [Fact]
    public void Lines_and_arcs_together_stay_exact()
    {
        var slot = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(-10, -5, 0), P(10, -5, 0)).Value, new ThreePointArc(P(10, -5, 0), P(15, 0, 0), P(10, 5, 0)).Edge,
                              ShapeFactory.Line(P(10, 5, 0), P(-10, 5, 0)).Value, new ThreePointArc(P(-10, 5, 0), P(-15, 0, 0), P(-10, -5, 0)).Edge]).Value;
        var made = Built(Make([slot, Circle(8, 25)], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular() }));
        Assert.Equal(6052.805775535298, made.Part.Solids().Single().Volume, 1e-6);
        Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Degrees, 0, 1e-9);
        Assert.InRange(FacesOffEnds(made.Part.Solids().Single(), [slot, Circle(8, 25)]), 0, 1e-11);
        // A dodecagon to a triangle: every vertex of each splits the other, but the triangle's corners are joined to three
        // of the dodecagon's (decision 3284), so 12 faces round, not 15
        var dodecagon = ShapeFactory.Polygon([.. Enumerable.Range(0, 12).Select(i => OnCircle(10, 30 * i + 15, 0))], closed: true).Value;
        Assert.Equal(12, Built(Make([dodecagon, Triangle(8, 20)], new ModelLoftOptions())).Report.LateralFaceCount);
    }

    [Fact]
    public void A_middle_section_needn_t_be_planar_and_is_passed_through()
    {
        var saddle = ShapeFactory.Polygon([P(8, 8, 9), P(-8, 8, 11), P(-8, -8, 9), P(8, -8, 11)], closed: true).Value;
        var solid = Built(Make([Square(16, 0), saddle, Square(16, 20)], new ModelLoftOptions())).Part.Solids().Single();
        Assert.Equal(5120, solid.Volume, 1e-6);
        foreach (var edge in saddle.Edges())
            for (int i = 0; i <= 10; i++)
                Assert.InRange(solid.DistanceTo(edge.PositionAt(i / 10.0)), 0, 1e-9);
    }

    [Fact]
    public void A_loft_that_runs_into_itself_is_refused_and_one_clear_of_itself_builds()
    {
        Wire C(Point3D at, Vector3D x, Vector3D z) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(At(at, x, z), 3)).Value]).Value;
        var start = new[] { C(P(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), C(P(20, 0, 20), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1)), C(P(0, 0, 40), new Vector3D(0, 1, 0), new Vector3D(-1, 0, 0)) };
        // Its last section inside the tube's first part
        var through = Loft([.. start.Select(w => (Shape)w), C(P(5, 0, 2), new Vector3D(1, 0, 0), new Vector3D(0, 0, -1))]);
        Assert.Equal(ConstructionDiagnostics.LoftFolds, through.Error!.Code);
        Assert.Contains("runs into itself", through.Error.Message, StringComparison.Ordinal);
        var clear = Loft([.. start.Select(w => (Shape)w), C(P(-15, 0, 25), new Vector3D(1, 0, 0), new Vector3D(0, 0, -1))]);
        Assert.True(clear.IsSuccess, clear.Error?.Message);
    }

    [Fact]
    public void A_ring_takes_its_seams_as_given()
    {
        var ring = Ring();
        var made = Built(Make(ring, new ModelLoftOptions
        {
            Closed = true,
            Seams = [Near(ring[0].Edges()[0].PositionAt(0)), new SectionPoint.Vertex(0), Near(ring[2].Edges()[0].PositionAt(0)), new SectionPoint.Vertex(0)],
        }));
        Assert.Equal(new double[] { 45, -45, 45, -45 }, made.Report.Twists.Select(t => Math.Round(t.Degrees, 6)));
        // 14238.214818869064 before decision 2978, the default's alone: every precision gives this now
        Assert.Equal(14238.215445182888, made.Part.Solids().Single().Volume, 1e-6);
    }

    // ---- Failures a caller should expect, and misuse ----

    [Fact]
    public void Other_bad_sections_fail_with_their_codes()
    {
        // A connector from the last section of an open loft, which joins none
        var noNext = Loft([Square(16, 0), Square(16, 20)], new ModelLoftOptions { Connectors = [new LoftConnector(1, new SectionPoint.Vertex(0), new SectionPoint.Vertex(0))] });
        Assert.Equal(ModelingDiagnostics.LoftNoSuchSection, noNext.Error!.Code);
        // A point off its section
        var off = Loft([Square(16, 0), Square(16, 20)], new ModelLoftOptions { Seams = [Near(P(0, 0, 0)), new SectionPoint.Vertex(0)] });
        Assert.Equal(ModelingDiagnostics.LoftPointOffSection, off.Error!.Code);
        Assert.Equal(8, off.Error.Values.Single(x => x.Name == "distance").Value, 1e-9);
        // An open wire
        var open = Loft([ShapeFactory.Polygon([P(0, 0, 0), P(10, 0, 0), P(10, 10, 0)], closed: false).Value, Square(16, 20)]);
        Assert.Equal(ModelingDiagnostics.LoopNotClosed, open.Error!.Code);
        // A section edge on to the loft's way
        var sideOn = Loft([Square(16, 0), Rect(10, 10, At(P(0, 0, 20), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0)))]);
        Assert.Equal(ModelingDiagnostics.LoftSectionEdgeOn, sideOn.Error!.Code);
        // An end that isn't planar can't be capped
        var bent = Loft([ShapeFactory.Polygon([P(10, 10, 0), P(-10, 10, 1), P(-10, -10, 0), P(10, -10, 1)], closed: true).Value, Square(16, 20)]);
        Assert.Equal(ModelingDiagnostics.NotPlanar, bent.Error!.Code);
    }

    [Fact]
    public void Misuse_throws_before_anything_is_built()
    {
        KerfAssert.Throws<ArgumentException>(() => Loft([Square(16, 0)]));
        KerfAssert.Throws<ArgumentException>(() => Loft([Square(16, 0), Square(16, 20)], new ModelLoftOptions { Closed = true }));
        KerfAssert.Throws<ArgumentException>(() => Loft([Square(16, 0), Square(16, 20)], new ModelLoftOptions { Seams = [new SectionPoint.Vertex(0)] }));
        KerfAssert.Throws<ArgumentException>(() => Loft([Square(16, 0), ShapeFactory.Line(P(0, 0, 20), P(1, 0, 20)).Value]));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new SectionCondition.Perpendicular(0));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new SectionCondition.Perpendicular(double.NaN));
        KerfAssert.Throws<ArgumentException>(() => new SectionCondition.Tangent([]));
        KerfAssert.Throws<ArgumentNullException>(() => new ModelLoftOptions { Start = null! });
    }

    // ---- The record ----

    [Fact]
    public void The_record_says_what_each_piece_was_made_from()
    {
        var c = Spike("duct, connectors");
        var made = Built(c);
        var history = made.Part.History!;
        var solid = made.Part.Solids().Single();
        var lateral = solid.Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).ToList();
        Assert.Equal(5, lateral.Count);
        // The circle (one edge) generated every face, each of the square's edges the face or two on it
        var circle = c.Sections[0].Edges().Single();
        Assert.Equal(5, history.Generated(circle).Count(g => g.IsFace() && lateral.Any(f => f.IsSame(g))));
        foreach (var edge in c.Sections[1].Edges())
            Assert.InRange(history.Generated(edge).Count(g => g.IsFace() && lateral.Any(f => f.IsSame(g))), 1, 2);
        // The end sections' edges became the solid's, in pieces where the other section's vertices split them
        Assert.Equal(5, history.Modified(circle).Length);
        Assert.Equal(5, c.Sections[1].Edges().Sum(e => history.Modified(e).Length));
        // Each of the square's corners became a vertex and generated the edge along the loft from it
        foreach (var vertex in c.Sections[1].Vertices())
        {
            Assert.Single(history.Modified(vertex));
            Assert.Single(history.Generated(vertex), g => g.IsEdge());
        }
        // A face given as a section became its cap
        var faces = new Shape[] { ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value, ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(At(P(0, 0, 10), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1))))), (new Interval(-6 * 0.5, 6 * 0.5), new Interval(-6 * 0.5, 6 * 0.5)), checkResult: true).Value };
        var lofted = Loft(faces).Value.Part;
        Assert.All(faces, f => Assert.Single(lofted.History!.Modified(f), m => m.IsFace()));
    }

    // ---- Cost (the owner's target: twice today's loft) ----

    [Theory]
    [InlineData("duct, connectors")]
    [InlineData("duct, connectors, normal both ends")]
    [InlineData("handle, tangent both ends")]
    [InlineData("twisted rectangles, connectors")]
    [InlineData("square to triangle, connectors")]
    [InlineData("ring, closed")]
    public void A_controlled_loft_allocates_within_twice_todays(string name)
    {
        // Counted, not timed, against today's loft of the same sections in the same process. On this branch the ratios were
        // 0.67, 0.73, 1.46, 0.64, 0.33 and 0.70
        var c = Spike(name);
        Shape Today() => c.Options.Closed ? ((Solid)Sweeps.Loft([.. ((IEnumerable<Wire>)[.. c.Sections, c.Sections[0]]).Select(shape => ((IShape)shape).AsShape())]).Value.Shape) : ((Solid)Sweeps.Loft([.. c.Sections.Select(shape => ((IShape)shape).AsShape())]).Value.Shape);
        _ = Today();
        _ = Built(c);
        long before = GC.GetAllocatedBytesForCurrentThread();
        _ = Today();
        long today = GC.GetAllocatedBytesForCurrentThread() - before;
        before = GC.GetAllocatedBytesForCurrentThread();
        _ = Built(c);
        long controlled = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.InRange(controlled, 0, 2 * today);
    }

    [Fact]
    public void A_handle_by_arc_length_throughout_costs_what_was_measured()
    {
        // The handle's ellipses reparametrized to pair with its circles (decision 3075) raise its faces from degree 6 and 7
        // poles across to degree 12 and 263: 63 times today's loft's bytes with the fold proof as it was (88 MB against
        // 1.4 MB), 25 times once the proof keeps its patches' boxes and halves (decision 3048), past the owner's bar of
        // twice, so it is asked for (decisions 3079, 3049 and 3050). Held here so a change to it is seen
        var c = AskedThroughout(Spike("handle, tangent both ends"));
        Shape Today() => (Solid)Sweeps.Loft([.. c.Sections.Select(shape => ((IShape)shape).AsShape())]).Value.Shape;
        _ = Today();
        _ = Built(c);
        long before = GC.GetAllocatedBytesForCurrentThread();
        _ = Today();
        long today = GC.GetAllocatedBytesForCurrentThread() - before;
        before = GC.GetAllocatedBytesForCurrentThread();
        _ = Built(c);
        long controlled = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.InRange(controlled, 0, 35 * today);
    }
}
