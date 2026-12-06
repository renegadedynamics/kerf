// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using System.Text;
using System.Text.RegularExpressions;
using Kerf.Construction;
using Kerf.Engine.Exchange.Step.Data;
using Kerf.Engine.Exchange.Step.Geometry;
using Kerf.Exchange;
using Kerf.Measurement;
using Kerf.Topology;
using StepToGeom = Kerf.Engine.Exchange.Step.Import.Geometry.StepToGeom;

namespace Kerf.Kernel.DataExchange.Tests.STEPControl;

/// <summary>
/// The checks of a B-spline's data as STEP is read (lane U2, decision 5701: upstream 573b4be651's for curves, Kerf's
/// for surfaces), and the refusals the read names (decisions 5701 and 5702). OCCT 8.0.1 merged knots that go down, so
/// that a part read as another valid solid (120.21 mm³ for 124.79), ignored knots past the multiplicities, and gave free
/// curves of infinite data a length of NaN; a free curve that couldn't be made went missing without a word.
/// </summary>
public class StepSplineChecksTests
{
    private static TCollection_HAsciiString Name() => new("curve");

    private static NCollection_HArray1<StepCartesianPoint> Poles(int count)
    {
        var poles = new NCollection_HArray1<StepCartesianPoint>(1, count);
        for (int i = 1; i <= count; i++)
        {
            var point = new StepCartesianPoint();
            point.Init3D(Name(), i, 0, 0);
            poles.SetValue(i, point);
        }
        return poles;
    }

    private static NCollection_HArray1<T> Array<T>(params T[] values)
    {
        var array = new NCollection_HArray1<T>(1, values.Length);
        for (int i = 0; i < values.Length; i++)
        {
            array.SetValue(i + 1, values[i]);
        }
        return array;
    }

    private static StepBSplineCurveWithKnots Curve(int degree, int poles, int[] multiplicities, double[] knots)
    {
        var curve = new StepBSplineCurveWithKnots();
        curve.Init(Name(), degree, Poles(poles), StepBSplineCurveForm.BscfUnspecified, Logical.LFalse, Logical.LFalse,
                   Array(multiplicities), Array(knots), StepKnotType.KtUnspecified);
        return curve;
    }

    // upstream's createLinearCurve: degree 1, two poles, (2, 2) at (first, 1)
    private static StepBSplineCurveWithKnots Linear(double firstKnot) => Curve(1, 2, [2, 2], [firstKnot, 1.0]);

    private static StepBSplineCurveWithKnotsAndRationalBSplineCurve RationalLinear(double first, double second)
    {
        StepBSplineCurveWithKnots curve = Linear(0.0);
        var rational = new StepBSplineCurveWithKnotsAndRationalBSplineCurve();
        rational.Init(curve.Name(), curve.Degree(), curve.ControlPointsList(), curve.CurveForm(), curve.ClosedCurve(),
                      curve.SelfIntersect(), curve.KnotMultiplicities(), curve.Knots(), StepKnotType.KtUnspecified, Array(first, second));
        return rational;
    }

    // ---- upstream's GTests (StepToGeom_Test.cxx), ported

    [Fact]
    public void Knots_and_multiplicities_of_different_counts_are_refused()
    {
        Assert.Null(StepToGeom.MakeBSplineCurve(Curve(1, 3, [2, 2], [0.0])));
    }

    [Fact]
    public void A_curve_without_its_data_is_refused()
    {
        Assert.Null(StepToGeom.MakeBSplineCurve(new StepBSplineCurveWithKnots()));
    }

    [Theory]
    [InlineData(2e100)]
    [InlineData(-2e100)]
    [InlineData(double.NaN)]
    [InlineData(double.PositiveInfinity)]
    public void A_knot_that_is_not_finite_is_refused(double knot)
    {
        Assert.Null(StepToGeom.MakeBSplineCurve(Linear(knot)));
    }

    [Fact]
    public void Merged_multiplicities_past_what_an_int_holds_are_refused()
    {
        Assert.Null(StepToGeom.MakeBSplineCurve(Curve(1, 2, [2000000000, 2000000000, 2], [0.0, 0.0, 1.0])));
    }

    [Fact]
    public void An_interior_multiplicity_past_the_degree_is_refused_without_a_throw()
    {
        Assert.Null(StepToGeom.MakeBSplineCurve(Curve(1, 4, [2, 2, 2], [0.0, 1.0, 2.0])));
    }

    [Fact]
    public void Multiplicities_past_the_poles_are_refused()
    {
        Assert.Null(StepToGeom.MakeBSplineCurve(Curve(1, 2, [1, 1, 1, 1, 1], [0.0, 1.0, 2.0, 3.0, 4.0])));
    }

    [Fact]
    public void Weights_are_positive_and_finite()
    {
        Assert.NotNull(StepToGeom.MakeBSplineCurve(RationalLinear(1.0, 2.0)));
        Assert.Null(StepToGeom.MakeBSplineCurve(RationalLinear(1.0, double.NaN)));
        Assert.Null(StepToGeom.MakeBSplineCurve(RationalLinear(1.0, 0.0)));
        Assert.Null(StepToGeom.MakeBSplineCurve(RationalLinear(1.0, double.PositiveInfinity)));
    }

    [Fact]
    public void A_sound_curve_is_made()
    {
        Assert.NotNull(StepToGeom.MakeBSplineCurve(Linear(0.0)));
        StepBSplineCurveWithKnots flat = Curve(1, 2, [2, 2], [0.0, 1.0]);
        flat.ControlPointsList().Value(1).Init2D(Name(), 0, 0);
        flat.ControlPointsList().Value(2).Init2D(Name(), 1, 0);
        Assert.NotNull(StepToGeom.MakeBSplineCurve2d(flat));
        flat.ControlPointsList().Value(2).Init2D(Name(), double.NaN, 0);
        Assert.Null(StepToGeom.MakeBSplineCurve2d(flat));
    }

    // ---- Kerf's

    [Fact]
    public void Knots_that_go_down_are_refused_where_OCCT_merged_them()
    {
        Assert.NotNull(StepToGeom.MakeBSplineCurve(Curve(3, 6, [4, 1, 1, 4], [0, 5, 9.47, 13.08])));
        Assert.Null(StepToGeom.MakeBSplineCurve(Curve(3, 6, [4, 1, 1, 4], [0, 9.47, 5, 13.08])));
        // a knot below the one before by no more than the merge's tolerance is that knot, as OCCT merges it
        double below = BitConverter.Int64BitsToDouble(BitConverter.DoubleToInt64Bits(5.0) - 1);
        Assert.NotNull(StepToGeom.MakeBSplineCurve(Curve(3, 6, [4, 1, 1, 4], [0, 5, below, 13.08])));
    }

    [Fact]
    public void Knots_past_the_multiplicities_are_refused_where_OCCT_ignored_them()
    {
        Assert.Null(StepToGeom.MakeBSplineCurve(Curve(3, 6, [4, 1, 1, 4], [0, 5, 9.47, 13.08, 20])));
    }

    [Fact]
    public void A_pole_that_is_not_finite_is_refused()
    {
        StepBSplineCurveWithKnots curve = Curve(1, 2, [2, 2], [0.0, 1.0]);
        curve.ControlPointsList().Value(2).Init3D(Name(), double.PositiveInfinity, 0, 0);
        Assert.Null(StepToGeom.MakeBSplineCurve(curve));
    }

    private static StepBSplineSurfaceWithKnots Surface(double[] uKnots, int[] uMults)
    {
        var poles = new NCollection_HArray2<StepCartesianPoint>(1, 4, 1, 2);
        for (int i = 1; i <= 4; i++)
        {
            for (int j = 1; j <= 2; j++)
            {
                var point = new StepCartesianPoint();
                point.Init3D(Name(), i, j, 0);
                poles.SetValue(i, j, point);
            }
        }
        var surface = new StepBSplineSurfaceWithKnots();
        surface.Init(Name(), 3, 1, poles, StepBSplineSurfaceForm.BssfUnspecified, Logical.LFalse, Logical.LFalse, Logical.LFalse,
                     Array(uMults), Array(2, 2), Array(uKnots), Array(0.0, 1.0), StepKnotType.KtUnspecified);
        return surface;
    }

    [Fact]
    public void A_surface_is_checked_as_a_curve_in_each_direction()
    {
        Assert.NotNull(StepToGeom.MakeBSplineSurface(Surface([0.0, 1.0], [4, 4])));
        Assert.Null(StepToGeom.MakeBSplineSurface(Surface([1.0, 0.0], [4, 4])));
        Assert.Null(StepToGeom.MakeBSplineSurface(Surface([0.0, double.PositiveInfinity], [4, 4])));
        Assert.Null(StepToGeom.MakeBSplineSurface(Surface([0.0, 1.0, 2.0], [4, 4])));
        Assert.Null(StepToGeom.MakeBSplineSurface(Surface([0.0, 1.0], [0, 4])));
    }

    // ---- the read: a part written by Kerf.Modeling (a spline profile extruded 5 mm, 124.787 mm³), its five B-spline
    // curves (#33, #65, #86, #120, #141) each with knots (0., 5., 9.472135955, 13.077687230464)

    private static string Input(string name) => File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "STEPControl", "Inputs", name));

    private static Result<ModelNode> Read(string text) => Step.Read(new MemoryStream(Encoding.ASCII.GetBytes(text)));

    private static double Volume(ModelNode model) => model.ToShape().AllSolids().Sum(s => s.IntegrateVolume());

    private const string Knots = "(0.,5.,9.472135955,13.077687230464)";

    [Fact]
    public void The_sound_prism_reads_without_a_word()
    {
        Result<ModelNode> read = Read(Input("spline-prism.stp"));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Empty(read.Diagnostics);
        Assert.Equal(124.787, Volume(read.Value), 3);
    }

    [Theory]
    [InlineData("(0.,9.472135955,5.,13.077687230464)", "The knots of a B-spline curve go down (9.472135955 then 5)")]
    [InlineData("(0.,5.,9.472135955,13.077687230464,20.)", "The knots of a B-spline curve number 5 for 4 multiplicities")]
    [InlineData("(0.,5.,9.472135955,1.E400)", "A knot of a B-spline curve is infinite")]
    public void A_prism_of_damaged_knots_is_not_read_as_another_solid_and_its_curve_is_named(string knots, string why)
    {
        string text = Input("spline-prism.stp");
        Assert.Contains(Knots, text, StringComparison.Ordinal);
        Result<ModelNode> read = Read(text.Replace(Knots, knots, StringComparison.Ordinal));

        Assert.True(read.IsSuccess, read.Error?.Message);
        // OCCT merged the knots that go down into a valid solid of 120.21 mm³, and ignored the extra knot
        Assert.Empty(read.Value.ToShape().AllSolids());
        string skipped = Assert.Single(read.Diagnostics, d => d.Code.Value == "exchange.entity-skipped").Message;
        Assert.Contains("#33", skipped, StringComparison.Ordinal);
        Assert.Contains($"The first says: {why}.", skipped, StringComparison.Ordinal);
    }

    [Fact]
    public void A_loft_of_knots_that_go_down_in_a_surface_is_not_read_as_another_solid_and_its_surface_is_named()
    {
        string text = Input("spline-loft.stp");
        Result<ModelNode> sound = Read(text);
        Assert.Empty(sound.Diagnostics);
        Assert.Equal(344.191, Volume(sound.Value), 3);

        const string UKnots = "(0.,0.382330599584,0.724297483804,1.)";
        Assert.Contains(UKnots, text, StringComparison.Ordinal);
        Result<ModelNode> read = Read(text.Replace(UKnots, "(0.,0.724297483804,0.382330599584,1.)", StringComparison.Ordinal));

        // OCCT merged them into a valid solid of 333.26 mm³
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Empty(read.Value.ToShape().AllSolids());
        string skipped = Assert.Single(read.Diagnostics, d => d.Code.Value == "exchange.entity-skipped").Message;
        Assert.Contains("#35", skipped, StringComparison.Ordinal);
        Assert.Contains("The first says: The knots of a B-spline surface in U go down (0.724297483804 then 0.382330599584).", skipped, StringComparison.Ordinal);
    }

    // ---- the read: free curves and points, in a geometric set

    private static string FreeStep(string curve, string extra = "", string members = "#20") => $$"""
        ISO-10303-21;
        HEADER;
        FILE_DESCRIPTION((''),'2;1');
        FILE_NAME('free','',(''),(''),'','','');
        FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));
        ENDSEC;
        DATA;
        #1=APPLICATION_CONTEXT('automotive design');
        #2=APPLICATION_PROTOCOL_DEFINITION('international standard','automotive_design',2000,#1);
        #3=PRODUCT_CONTEXT('',#1,'mechanical');
        #4=PRODUCT('free','free','',(#3));
        #5=PRODUCT_DEFINITION_FORMATION('','',#4);
        #6=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');
        #7=PRODUCT_DEFINITION('design','',#5,#6);
        #8=PRODUCT_DEFINITION_SHAPE('','',#7);
        #9=SHAPE_DEFINITION_REPRESENTATION(#8,#10);
        #10=GEOMETRICALLY_BOUNDED_SURFACE_SHAPE_REPRESENTATION('',(#11),#30);
        #11=GEOMETRIC_SET('',({{members}}));
        {{curve}}
        #21=CARTESIAN_POINT('',(0.,0.,0.));
        #22=CARTESIAN_POINT('',(10.,10.,0.));
        #23=CARTESIAN_POINT('',(20.,-10.,0.));
        #24=CARTESIAN_POINT('',(30.,0.,0.));
        {{extra}}
        #30=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#34))GLOBAL_UNIT_ASSIGNED_CONTEXT((#31,#32,#33))REPRESENTATION_CONTEXT('',''));
        #31=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));
        #32=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));
        #33=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());
        #34=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(0.001),#31,'distance_accuracy_value','');
        ENDSEC;
        END-ISO-10303-21;
        """;

    private static string Spline(string mults, string knots, int degree = 2) =>
        $"#20=B_SPLINE_CURVE_WITH_KNOTS('',{degree},(#21,#22,#23,#24),.UNSPECIFIED.,.F.,.F.,{mults},{knots},.UNSPECIFIED.);";

    private static string Weighted(string weights) =>
        $"#20=(BOUNDED_CURVE() B_SPLINE_CURVE(2,(#21,#22,#23,#24),.UNSPECIFIED.,.F.,.F.) B_SPLINE_CURVE_WITH_KNOTS((3,1,3),(0.,1.,2.),.UNSPECIFIED.) CURVE() GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE({weights}) REPRESENTATION_ITEM(''));";

    private static IEnumerable<Edge> Edges(ModelNode model) => model.ToShape().AllEdges();

    [Fact]
    public void A_sound_free_curve_is_an_edge_and_nothing_is_said()
    {
        Result<ModelNode> read = Read(FreeStep(Spline("(3,1,3)", "(0.,1.,2.)")));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Empty(read.Diagnostics);
        Edge edge = Assert.Single(Edges(read.Value));
        Assert.True(double.IsFinite(edge.IntegrateLength()));
    }

    [Theory]
    [InlineData("knots down", "The knots of a B-spline curve go down (1.5 then 1)")]
    [InlineData("infinite knot", "A knot of a B-spline curve is infinite")]
    [InlineData("infinite pole", "A pole of a B-spline curve is at (infinite, 0, 0)")]
    [InlineData("infinite weight", "A weight of a B-spline curve is infinite")]
    [InlineData("zero weight", "A weight of a B-spline curve is 0")]
    [InlineData("weights past the poles", "A B-spline curve has 5 weights for 4 poles")]
    [InlineData("degree 0", "The degree of a B-spline curve is 0, outside 1 to 25")]
    [InlineData("interior multiplicity past the degree", "The multiplicities of a B-spline curve don't make a spline of degree 2 from its 4 poles")]
    [InlineData("free point at infinity", "A point of a geometric set isn't finite")]
    [InlineData("free polyline through infinity", "A point of a polyline is at (infinite, 0, 0)")]
    [InlineData("free line of no direction", "An element of a geometric set made nothing: its curve, point or surface couldn't be made")]
    public void A_free_curve_or_point_that_cannot_be_made_is_named_where_it_went_missing_or_had_a_length_of_NaN(string damage, string why)
    {
        string text = damage switch
        {
            "knots down" => FreeStep(Spline("(3,1,1,2)", "(0.,1.5,1.,2.)")),
            "infinite knot" => FreeStep(Spline("(3,1,3)", "(0.,1.,1.E400)")),
            "infinite pole" => FreeStep(Spline("(3,1,3)", "(0.,1.,2.)"), "#25=CARTESIAN_POINT('',(1.E400,0.,0.));").Replace("(#21,#22,#23,#24)", "(#21,#22,#23,#25)", StringComparison.Ordinal),
            "infinite weight" => FreeStep(Weighted("(1.,1.E400,1.,1.)")),
            "zero weight" => FreeStep(Weighted("(1.,0.,1.,1.)")),
            "weights past the poles" => FreeStep(Weighted("(1.,1.,1.,1.,1.)")),
            "degree 0" => FreeStep(Spline("(3,1,3)", "(0.,1.,2.)", 0)),
            "interior multiplicity past the degree" => FreeStep(Spline("(3,3,3)", "(0.,1.,2.)")),
            "free point at infinity" => FreeStep(Spline("(3,1,3)", "(0.,1.,2.)"), "#25=CARTESIAN_POINT('',(1.E400,0.,0.));", "#20,#25"),
            "free polyline through infinity" => FreeStep(Spline("(3,1,3)", "(0.,1.,2.)"),
                "#25=POLYLINE('',(#21,#26));\n#26=CARTESIAN_POINT('',(1.E400,0.,0.));", "#20,#25"),
            "free line of no direction" => FreeStep(Spline("(3,1,3)", "(0.,1.,2.)"),
                "#25=LINE('',#21,#26);\n#26=VECTOR('',#27,1.);\n#27=DIRECTION('',(0.,0.,0.));", "#20,#25"),
            _ => throw new ArgumentOutOfRangeException(nameof(damage)),
        };
        Result<ModelNode> read = Read(text);

        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.All(Edges(read.Value), edge => Assert.True(double.IsFinite(edge.IntegrateLength())));
        string skipped = Assert.Single(read.Diagnostics, d => d.Code.Value == "exchange.entity-skipped").Message;
        string named = damage.StartsWith("free", StringComparison.Ordinal) ? "#25" : "#20";
        Assert.StartsWith(string.Create(CultureInfo.InvariantCulture, $"1 entities of the STEP data couldn't be read, and what refers to them is missing from the model: {named}."), skipped, StringComparison.Ordinal);
        Assert.Contains($"The first says: {why}.", skipped, StringComparison.Ordinal);
    }

    // ---- external references by format (upstream 8f95c78c7c; decision 5703): an assembly of two boxes in external files,
    // as Kerf's writer writes it (the format 'STEP AP214' in a plain REPRESENTATION), its format and representation changed

    [Theory]
    [InlineData("'STEP AP214'", false, 2)]
    [InlineData("'STEP AP242'", false, 2)]
    [InlineData("'STEP AP242'", true, 2)]
    [InlineData("'step ap242'", true, 2)]
    [InlineData("'STEP AP203'", true, 2)]
    [InlineData("'IGES'", true, 0)]
    [InlineData("'IGES'", false, 0)]
    public void An_external_reference_is_read_by_its_format_or_passed_over_with_a_warning(string format, bool shapeRepresentation, int solids)
    {
        string folder = Path.Combine(Path.GetTempPath(), "kerf-u2-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(folder);
        try
        {
            var document = new Kerf.Engine.Exchange.Documents.ExchangeDocument();
            var assembly = document.NewShape();
            document.SetName(assembly, "asm");
            var partA = document.AddShape(Solid.Box(10, 10, 10).Value.Shape, false);
            document.SetName(partA, "partA");
            var partB = document.AddShape(Solid.Box(20, 20, 20).Value.Shape, false);
            document.SetName(partB, "partB");
            document.AddComponent(assembly, partA, new Placement());
            document.AddComponent(assembly, partB, new Placement());
            var writer = new Kerf.Engine.Exchange.Step.Caf.CafWriter();
            Assert.True(writer.Transfer(document, Kerf.Engine.Exchange.Step.ModelType.AsIs, ""));
            string main = Path.Combine(folder, "main.stp");
            Assert.Equal(Kerf.Engine.Exchange.Framework.Selection.ReturnStatus.RetDone, writer.Write(main));
            string text = File.ReadAllText(main);
            Assert.Contains("'STEP AP214'", text, StringComparison.Ordinal);
            text = text.Replace("'STEP AP214'", format, StringComparison.Ordinal);
            if (shapeRepresentation)
            {
                Assert.Contains("= REPRESENTATION('document format'", text, StringComparison.Ordinal);
                text = text.Replace("= REPRESENTATION('document format'", "= SHAPE_REPRESENTATION('document format'", StringComparison.Ordinal);
            }
            File.WriteAllText(main, text);

            Result<ModelNode> read = Step.Read(main, new StepReadOptions { ExternalReferences = true });

            Assert.True(read.IsSuccess, read.Error?.Message);
            Assert.Equal(solids, read.Value.ToShape().AllSolids().Length);
            if (solids == 2)
            {
                Assert.Empty(read.Diagnostics);
                Assert.Equal(9000, Volume(read.Value), 6);
            }
            else
            {
                // OCCT passed both over without a word, the parts empty (with the format in a SHAPE_REPRESENTATION;
                // OCCT 8.0.1 read them where it was in a plain REPRESENTATION, where it didn't look)
                Diagnostic warning = Assert.Single(read.Diagnostics);
                Assert.Equal("exchange.external-references", warning.Code.Value);
                Assert.Equal(Severity.Warning, warning.Severity);
                Assert.Equal("2 external references of the STEP data name files of a format other than STEP AP203, AP214 or AP242, which weren't read, and the parts they hold are empty in the model: partA.stp ('IGES'), partB.stp ('IGES').", warning.Message);
            }
        }
        finally
        {
            Directory.Delete(folder, true);
        }
    }

    // ---- BREP: a real longer than OCCT's 30 characters (upstream d9518ceb77; decision 5704)

    private static string BoxBrep()
    {
        var stream = new MemoryStream();
        Assert.True(Brep.Write(Solid.Box(10, 20, 30).Value.Shape, stream).IsSuccess);
        return Encoding.ASCII.GetString(stream.ToArray());
    }

    // The box's first curve, a line "1 0 0 0 0 0 1", its fields replaced
    private static string FirstLine(string text, Func<string[], string[]> change)
    {
        Match curves = Regex.Match(text, @"Curves \d+\r?\n([^\r\n]+)");
        string line = curves.Groups[1].Value;
        string[] fields = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
        Group at = curves.Groups[1];
        return text[..at.Index] + string.Join(' ', change(fields)) + " " + text[(at.Index + at.Length)..];
    }

    [Theory]
    [InlineData(41)]
    [InlineData(600)]
    [InlineData(100_000)]
    public void A_long_real_is_one_number(int length)
    {
        string text = BoxBrep();
        string longOne = "1." + new string('0', length - 2);
        string changed = FirstLine(text, f => { f[6] = longOne; f[1] = "0." + new string('0', length - 2); return f; });

        Result<Shape> read = Brep.Read(new MemoryStream(Encoding.ASCII.GetBytes(changed)));

        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(6000, read.Value.IntegrateVolume(), 6);
        var sound = new MemoryStream();
        Assert.True(Brep.Write(Brep.Read(new MemoryStream(Encoding.ASCII.GetBytes(text))).Value, sound).IsSuccess);
        var again = new MemoryStream();
        Assert.True(Brep.Write(read.Value, again).IsSuccess);
        Assert.Equal(sound.ToArray(), again.ToArray());
    }

    [Theory]
    [InlineData("1.5abc")]
    [InlineData("one")]
    [InlineData("1--------------------------------------------------")]
    public void A_word_that_is_not_wholly_a_number_is_refused(string word)
    {
        string changed = FirstLine(BoxBrep(), f => { f[6] = word; return f; });

        Result<Shape> read = Brep.Read(new MemoryStream(Encoding.ASCII.GetBytes(changed)));

        Assert.False(read.IsSuccess);
        Assert.Equal("exchange.malformed", read.Error!.Code.Value);
    }
}
