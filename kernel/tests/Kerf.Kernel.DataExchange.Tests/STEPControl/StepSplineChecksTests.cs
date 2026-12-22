// Port of: src/DataExchange/TKDESTEP/GTests/StepToGeom_Test.cxx (upstream 573b4be651, after V8_0_1), with Kerf's own tests
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2026 OPEN CASCADE SAS.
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
/// The checks of a B-spline's data as STEP is read (lane U2, decision 2956: upstream 573b4be651's for curves, Kerf's
/// for surfaces), and the refusals the read names (decisions 2956 and 2957). OCCT 8.0.1 merged knots that go down, so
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
        // multiplicities that don't make the spline from its poles: refused saying so, where the constructor threw
        Assert.Null(StepToGeom.MakeBSplineSurface(Surface([0.0, 1.0], [4, 3])));
    }

    // ---- the read: a part written by Kerf.Modeling (a spline profile extruded 5 mm, 124.787 mm³), its five B-spline
    // curves (#33, #65, #86, #120, #141) each with knots (0., 5., 9.472135955, 13.077687230464)

    private static string Input(string name) => File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "STEPControl", "Inputs", name));

    private static Result<ModelNode> Read(string text) => Step.Read(new MemoryStream(Encoding.ASCII.GetBytes(text)));

    private static double Volume(ModelNode model) => model.ToShape().Value.AllSolids().Sum(s => s.IntegrateVolume().Value);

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
        Assert.Empty(read.Value.ToShape().Value.AllSolids());
        string skipped = Assert.Single(read.Diagnostics, d => d.Code.Value == "exchange.entity-skipped").Message;
        Assert.Contains("#33", skipped, StringComparison.Ordinal);
        Assert.Contains($"The first (#33) says: {why}.", skipped, StringComparison.Ordinal);
    }

    [Fact]
    public void A_face_whose_loop_is_lost_is_left_out_and_named_never_made_of_its_surface_whole()
    {
        // #65's knots all equal (review 1's R6): the curve is refused, and so is the loop of the plane it bounds. OCCT
        // made that plane's face without its outer loop, its whole extent, of area 4E+100 (before and after the checks)
        string text = Input("spline-prism.stp");
        Match curve = Regex.Match(text, @"#65 = B_SPLINE_CURVE_WITH_KNOTS\([^;]*;");
        Assert.True(curve.Success);
        Result<ModelNode> read = Read(text.Replace(curve.Value, curve.Value.Replace(Knots, "(5.,5.,5.,5.)", StringComparison.Ordinal), StringComparison.Ordinal));

        Assert.True(read.IsSuccess, read.Error?.Message);
        Shape shape = read.Value.ToShape().Value;
        Assert.Empty(shape.AllSolids());
        Assert.NotEmpty(shape.AllFaces());
        Assert.All(shape.AllFaces(), face => Assert.True(face.IntegrateArea().Value < 1000, $"a face of area {face.IntegrateArea().Value}"));
        string skipped = Assert.Single(read.Diagnostics, d => d.Code.Value == "exchange.entity-skipped").Message;
        Assert.Contains("#65", skipped, StringComparison.Ordinal);
        Assert.Contains("The first (#65) says: The knots of a B-spline curve span nothing.", skipped, StringComparison.Ordinal);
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
        Assert.Empty(read.Value.ToShape().Value.AllSolids());
        string skipped = Assert.Single(read.Diagnostics, d => d.Code.Value == "exchange.entity-skipped").Message;
        Assert.Contains("#35", skipped, StringComparison.Ordinal);
        Assert.Contains("The first (#35) says: The knots of a B-spline surface in U go down (0.724297483804 then 0.382330599584).", skipped, StringComparison.Ordinal);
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

    private static IEnumerable<Edge> Edges(ModelNode model) => model.ToShape().Value.AllEdges();

    [Fact]
    public void A_sound_free_curve_is_an_edge_and_nothing_is_said()
    {
        Result<ModelNode> read = Read(FreeStep(Spline("(3,1,3)", "(0.,1.,2.)")));
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Empty(read.Diagnostics);
        Edge edge = Assert.Single(Edges(read.Value));
        Assert.True(double.IsFinite(edge.IntegrateLength().Value));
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

        string named = damage.StartsWith("free", StringComparison.Ordinal) ? "#25" : "#20";
        if (named == "#20")
        {
            // The damaged curve is the set's only element: nothing is left, so the read fails, with the warning (decision
            // 3001)
            Assert.False(read.IsSuccess);
            Assert.Equal(ExchangeDiagnostics.NothingDone, read.Error!.Code);
            Assert.Equal("Nothing was read: its root for transfer in the STEP data (1 PRODUCT_DEFINITION) gave no shape.", read.Error.Message);
            Assert.True(read.Error.TryGetValue("roots", out double roots));
            Assert.Equal(1, roots);
            Assert.True(read.Error.TryGetValue("entities", out double entities));
            Assert.Equal(Regex.Count(text, @"^\s*#\d+\s*=", RegexOptions.Multiline), entities);
        }
        else
        {
            Assert.True(read.IsSuccess, read.Error?.Message);
            Assert.All(Edges(read.Value), edge => Assert.True(double.IsFinite(edge.IntegrateLength().Value)));
        }
        string skipped = Assert.Single(read.Diagnostics, d => d.Code.Value == "exchange.entity-skipped").Message;
        Assert.StartsWith(string.Create(CultureInfo.InvariantCulture, $"1 entities of the STEP data couldn't be read, and what refers to them is missing from the model or, where it could be, was made without them: {named}."), skipped, StringComparison.Ordinal);
        Assert.Contains($"The first ({named}) says: {why}.", skipped, StringComparison.Ordinal);
        Assert.True(read.Diagnostics.Single(d => d.Code.Value == "exchange.entity-skipped").TryGetValue("count", out double count));
        Assert.Equal(1, count);
    }

    // ---- external references (upstream 8f95c78c7c; decisions 2958 and 2960, the owner's ruling E1): an assembly of two
    // boxes in external files, as Kerf's writer writes it (DRI 'data format' = 'STEP AP214' in a plain REPRESENTATION),
    // its format, representation, other properties and files changed

    private static string WriteAssembly(string folder)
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
        return main;
    }

    private static Result<ModelNode> ReadAssembly(Func<string, string> change, Action<string>? files = null)
    {
        string folder = Path.Combine(Path.GetTempPath(), "kerf-u2-" + Guid.NewGuid().ToString("N"));
        Directory.CreateDirectory(folder);
        try
        {
            string main = WriteAssembly(folder);
            string text = File.ReadAllText(main);
            Assert.Contains("DESCRIPTIVE_REPRESENTATION_ITEM('data format','STEP AP214')", text, StringComparison.Ordinal);
            File.WriteAllText(main, change(text));
            files?.Invoke(folder);
            return Step.Read(main, new StepReadOptions { ReadExternalReferences = true });
        }
        finally
        {
            Directory.Delete(folder, true);
        }
    }

    private const string Plain = "= REPRESENTATION('document format'";
    private const string Shaped = "= SHAPE_REPRESENTATION('document format'";

    [Theory]
    [InlineData("'STEP AP214'", false)]
    [InlineData("'STEP AP242'", false)]
    [InlineData("'STEP AP242'", true)]
    [InlineData("'step ap242'", true)]
    [InlineData("'STEP AP203'", true)]
    public void A_reference_of_a_STEP_format_is_read_without_a_word(string format, bool shapeRepresentation)
    {
        Result<ModelNode> read = ReadAssembly(text =>
        {
            text = text.Replace("'STEP AP214'", format, StringComparison.Ordinal);
            return shapeRepresentation ? text.Replace(Plain, Shaped, StringComparison.Ordinal) : text;
        });

        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Empty(read.Diagnostics);
        Assert.Equal(2, read.Value.ToShape().Value.AllSolids().Length);
        Assert.Equal(9000, Volume(read.Value), 6);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_reference_of_another_format_is_read_as_its_content_decides_and_its_format_said(bool shapeRepresentation)
    {
        // OCCT passed both over without a word, the parts empty (with the format in a SHAPE_REPRESENTATION)
        Result<ModelNode> read = ReadAssembly(text =>
        {
            text = text.Replace("'STEP AP214'", "'IGES'", StringComparison.Ordinal);
            return shapeRepresentation ? text.Replace(Plain, Shaped, StringComparison.Ordinal) : text;
        });

        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(2, read.Value.ToShape().Value.AllSolids().Length);
        Diagnostic warning = Assert.Single(read.Diagnostics);
        Assert.Equal("exchange.external-references-not-read", warning.Code.Value);
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.Equal("2 external references of the STEP data give their file's format as other than STEP AP203, AP214 or AP242, and were read as STEP all the same, as the file's content decides: partA.stp ('IGES'), partB.stp ('IGES').", warning.Message);
        Assert.True(warning.TryGetValue("count", out double count));
        Assert.Equal(2, count);
    }

    [Theory]
    [InlineData("creating system")]   // review 1's X1: another property of the document
    [InlineData("character code")]    // review 1's X2: another item before the data format
    [InlineData("document format")]   // trj4_xr1-pe-214.stp: the authoring system as 'document format'
    public void Only_the_item_named_data_format_is_the_format(string other)
    {
        Result<ModelNode> read = ReadAssembly(text => other switch
        {
            "creating system" => CreatingSystem(text),
            "character code" => Regex.Replace(text, @"REPRESENTATION\('document format',\((#\d+)\)", "REPRESENTATION('document format',(#990,$1)")
                .Replace("DATA;", "DATA;\n#990 = DESCRIPTIVE_REPRESENTATION_ITEM('character code','ISO 646');", StringComparison.Ordinal),
            _ => text.Replace("DESCRIPTIVE_REPRESENTATION_ITEM('data format','STEP AP214')",
                              "DESCRIPTIVE_REPRESENTATION_ITEM('document format','Pro/E')", StringComparison.Ordinal),
        });

        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Empty(read.Diagnostics);
        Assert.Equal(2, read.Value.ToShape().Value.AllSolids().Length);
    }

    // review 1's X1: a 'document creation' property of each document beside its format, as CAx-IF files give
    private static string CreatingSystem(string text)
    {
        int next = 990;
        var extra = new StringBuilder();
        string context = Regex.Match(text, @"REPRESENTATION\('document format',\(#\d+\),(#\d+)\)").Groups[1].Value;
        foreach (Match file in Regex.Matches(text, @"(#\d+) = DOCUMENT_FILE\("))
        {
            extra.Append(CultureInfo.InvariantCulture, $"#{next} = PROPERTY_DEFINITION_REPRESENTATION(#{next + 1},#{next + 2});\n");
            extra.Append(CultureInfo.InvariantCulture, $"#{next + 1} = PROPERTY_DEFINITION('document creation','',{file.Groups[1].Value});\n");
            extra.Append(CultureInfo.InvariantCulture, $"#{next + 2} = REPRESENTATION('document creation',(#{next + 3}),{context});\n");
            extra.Append(CultureInfo.InvariantCulture, $"#{next + 3} = DESCRIPTIVE_REPRESENTATION_ITEM('creating system','Kerf');\n");
            next += 4;
        }
        Assert.Equal(990 + 8, next);
        return text.Replace("DATA;", "DATA;\n" + extra, StringComparison.Ordinal);
    }

    [Theory]
    [InlineData("IGES")]
    [InlineData("empty")]
    public void A_referenced_file_that_is_not_STEP_is_named_where_its_part_was_empty_without_a_word(string content)
    {
        // review 1's X4: a file named as STEP AP214 that holds IGES text gave 1 solid of 2, and nothing was said
        Result<ModelNode> read = ReadAssembly(text => text, folder => File.WriteAllText(Path.Combine(folder, "partA.stp"), content == "IGES"
            ? "                                                                        S      1\n1H,,1H;,4HSLOT,37H$1$DUA2:[IGESLIB.BDRAFT.B2I]SLOT.IGS;,     G      1\n"
            : ""));

        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Single(read.Value.ToShape().Value.AllSolids());
        Diagnostic warning = Assert.Single(read.Diagnostics, d => d.Code.Value == "exchange.external-references-not-read");
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.StartsWith("1 external reference of the STEP data gave no shape, and the part it holds is empty in the model: partA.stp: ", warning.Message, StringComparison.Ordinal);
        Assert.True(warning.TryGetValue("count", out double count));
        Assert.Equal(1, count);
    }

    [Fact]
    public void A_reference_that_names_no_file_is_said()
    {
        // OCCT passed it over without a word ("not a valid extern ref")
        // partA's document file, its identification and its source all left without a name
        Result<ModelNode> read = ReadAssembly(text => Regex.Replace(text, @"DOCUMENT_FILE\('partA\.stp','',\$,(#\d+),'',\$\)", "DOCUMENT_FILE('','',$,$1,'',$)")
            .Replace("APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT('partA.stp'", "APPLIED_EXTERNAL_IDENTIFICATION_ASSIGNMENT(''", StringComparison.Ordinal)
            .Replace("IDENTIFIER('partA.stp')", "IDENTIFIER('')", StringComparison.Ordinal));

        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Single(read.Value.ToShape().Value.AllSolids());
        Diagnostic warning = Assert.Single(read.Diagnostics, d => d.Code.Value == "exchange.external-references-not-read");
        Assert.Contains("it names no file", warning.Message, StringComparison.Ordinal);
    }

    // ---- BREP: a real longer than OCCT's 30 characters (upstream d9518ceb77; decision 2959)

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
    [InlineData(4096)]
    public void A_long_real_is_one_number(int length)
    {
        string text = BoxBrep();
        string longOne = "1." + new string('0', length - 2);
        string changed = FirstLine(text, f => { f[6] = longOne; f[1] = "0." + new string('0', length - 2); return f; });

        Result<Shape> read = Brep.Read(new MemoryStream(Encoding.ASCII.GetBytes(changed)));

        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Equal(6000, read.Value.IntegrateVolume().Value, 6);
        var sound = new MemoryStream();
        Assert.True(Brep.Write(Brep.Read(new MemoryStream(Encoding.ASCII.GetBytes(text))).Value, sound).IsSuccess);
        var again = new MemoryStream();
        Assert.True(Brep.Write(read.Value, again).IsSuccess);
        Assert.Equal(sound.ToArray(), again.ToArray());
    }

    [Theory]
    [InlineData(4097)]
    [InlineData(10_000_000)]
    public void A_real_longer_than_4096_characters_is_refused(int length)
    {
        string changed = FirstLine(BoxBrep(), f => { f[6] = "1." + new string('0', length - 2); return f; });

        Result<Shape> read = Brep.Read(new MemoryStream(Encoding.ASCII.GetBytes(changed)));

        Assert.False(read.IsSuccess);
        Assert.Equal("exchange.malformed", read.Error!.Code.Value);
        Assert.Contains("longer than 4096 characters", read.Error.Message, StringComparison.Ordinal);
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
