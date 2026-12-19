// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text;
using System.Text.RegularExpressions;
using Kerf.Exchange;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A STEP face whose bound couldn't be read or made is left out and named (decision 3135), and a curve, point or surface
/// placed straight among a shape representation's items is named as not read (decision 3136). Before, a face whose only
/// bound referred to an entity that isn't in the file was read as its surface's whole extent (a plane face of area 2E+100
/// and no edges) while <c>exchange.entity-skipped</c> said it was left out, and the loose items went missing without a word.
/// </summary>
public class StepFaceBoundsTests
{
    // A square 0..10 on z = 0 (edges #40 to #43, oriented #50 to #53) and a hole 4..6 in it (#44 to #47, #54 to #57)
    private const string Geometry = """
        #1=CARTESIAN_POINT('',(0.,0.,0.));
        #2=CARTESIAN_POINT('',(10.,0.,0.));
        #3=CARTESIAN_POINT('',(10.,10.,0.));
        #4=CARTESIAN_POINT('',(0.,10.,0.));
        #5=CARTESIAN_POINT('',(4.,4.,0.));
        #6=CARTESIAN_POINT('',(6.,4.,0.));
        #7=CARTESIAN_POINT('',(6.,6.,0.));
        #8=CARTESIAN_POINT('',(4.,6.,0.));
        #11=VERTEX_POINT('',#1);
        #12=VERTEX_POINT('',#2);
        #13=VERTEX_POINT('',#3);
        #14=VERTEX_POINT('',#4);
        #15=VERTEX_POINT('',#5);
        #16=VERTEX_POINT('',#6);
        #17=VERTEX_POINT('',#7);
        #18=VERTEX_POINT('',#8);
        #20=DIRECTION('',(0.,0.,1.));
        #21=DIRECTION('',(1.,0.,0.));
        #22=DIRECTION('',(0.,1.,0.));
        #23=DIRECTION('',(-1.,0.,0.));
        #24=DIRECTION('',(0.,-1.,0.));
        #25=AXIS2_PLACEMENT_3D('',#1,#20,#21);
        #26=VECTOR('',#21,1.);
        #27=VECTOR('',#22,1.);
        #28=VECTOR('',#23,1.);
        #29=VECTOR('',#24,1.);
        #30=LINE('',#1,#26);
        #31=LINE('',#2,#27);
        #32=LINE('',#3,#28);
        #33=LINE('',#4,#29);
        #34=LINE('',#5,#26);
        #35=LINE('',#6,#27);
        #36=LINE('',#7,#28);
        #37=LINE('',#8,#29);
        #40=EDGE_CURVE('',#11,#12,#30,.T.);
        #41=EDGE_CURVE('',#12,#13,#31,.T.);
        #42=EDGE_CURVE('',#13,#14,#32,.T.);
        #43=EDGE_CURVE('',#14,#11,#33,.T.);
        #44=EDGE_CURVE('',#15,#16,#34,.T.);
        #45=EDGE_CURVE('',#16,#17,#35,.T.);
        #46=EDGE_CURVE('',#17,#18,#36,.T.);
        #47=EDGE_CURVE('',#18,#15,#37,.T.);
        #50=ORIENTED_EDGE('',*,*,#40,.T.);
        #51=ORIENTED_EDGE('',*,*,#41,.T.);
        #52=ORIENTED_EDGE('',*,*,#42,.T.);
        #53=ORIENTED_EDGE('',*,*,#43,.T.);
        #54=ORIENTED_EDGE('',*,*,#44,.F.);
        #55=ORIENTED_EDGE('',*,*,#45,.F.);
        #56=ORIENTED_EDGE('',*,*,#46,.F.);
        #57=ORIENTED_EDGE('',*,*,#47,.F.);
        """;

    private const string Plane = "#60=PLANE('',#25);";
    private const string Outer = "#70=EDGE_LOOP('',(#50,#51,#52,#53));";
    private const string Inner = "#71=EDGE_LOOP('',(#54,#57,#56,#55));";
    private const string Shell = "#81=OPEN_SHELL('',(#80));\n#82=SHELL_BASED_SURFACE_MODEL('',(#81));";
    private const string Line = "#90=TRIMMED_CURVE('',#30,(#1,PARAMETER_VALUE(0.)),(#2,PARAMETER_VALUE(10.)),.T.,.CARTESIAN.);";

    private static readonly Dictionary<string, string> Surfaces = new()
    {
        ["plane"] = Plane,
        ["cylinder"] = "#60=CYLINDRICAL_SURFACE('',#25,5.);",
        ["cone"] = "#60=CONICAL_SURFACE('',#25,5.,0.5);",
        ["sphere"] = "#60=SPHERICAL_SURFACE('',#25,5.);",
        ["torus"] = "#60=TOROIDAL_SURFACE('',#25,5.,1.);",
        ["bspline"] = "#61=CARTESIAN_POINT('',(0.,0.,0.));\n#62=CARTESIAN_POINT('',(0.,10.,0.));\n#63=CARTESIAN_POINT('',(10.,0.,0.));\n#64=CARTESIAN_POINT('',(10.,10.,1.));\n"
                      + "#60=B_SPLINE_SURFACE_WITH_KNOTS('',1,1,((#61,#62),(#63,#64)),.UNSPECIFIED.,.F.,.F.,.F.,(2,2),(2,2),(0.,1.),(0.,1.),.UNSPECIFIED.);",
    };

    /// <summary>STEP data of one product whose representation (of the type given) holds the items given.</summary>
    private static string StepOf(string body, string representation = "MANIFOLD_SURFACE_SHAPE_REPRESENTATION", string items = "#82") => string.Join('\n',
        "ISO-10303-21;", "HEADER;", "FILE_DESCRIPTION((''),'2;1');", "FILE_NAME('','',(''),(''),'','','');",
        "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 1 }'));", "ENDSEC;", "DATA;", Geometry.ReplaceLineEndings("\n"), body,
        "#900=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));", "#901=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));",
        "#902=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());",
        "#903=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#900,'distance_accuracy_value','');",
        "#904=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#903))GLOBAL_UNIT_ASSIGNED_CONTEXT((#900,#901,#902))REPRESENTATION_CONTEXT('',''));",
        $"#905={representation}('',({items}),#904);",
        "#910=APPLICATION_CONTEXT('automotive design');", "#911=PRODUCT_CONTEXT('',#910,'mechanical');", "#912=PRODUCT('p','p','',(#911));",
        "#913=PRODUCT_DEFINITION_FORMATION('','',#912);", "#914=PRODUCT_DEFINITION_CONTEXT('part definition',#910,'design');",
        "#915=PRODUCT_DEFINITION('','',#913,#914);", "#916=PRODUCT_DEFINITION_SHAPE('','',#915);", "#917=SHAPE_DEFINITION_REPRESENTATION(#916,#905);",
        "ENDSEC;", "END-ISO-10303-21;", "");

    private static Result<ModelNode> Read(string step) => Step.Read(new MemoryStream(Encoding.ASCII.GetBytes(step)));

    private static int EntityCount(string step) => Regex.Count(step, @"^#\d+=", RegexOptions.Multiline);

    /// <summary>Asserts the read failed as nothing was left (decision 3001), naming the entities given, the first reason given.</summary>
    private static void AssertNothingLeftNaming(Result<ModelNode> read, string step, string named, string why)
    {
        Assert.False(read.IsSuccess);
        Assert.Equal(ExchangeDiagnostics.NothingDone, read.Error!.Code);
        Assert.Equal("Nothing was read: its root for transfer in the STEP data (1 PRODUCT_DEFINITION) gave no shape.", read.Error.Message);
        Assert.True(read.Error.TryGetValue("roots", out double roots));
        Assert.Equal(1, roots);
        Assert.True(read.Error.TryGetValue("entities", out double entities));
        Assert.Equal(EntityCount(step), entities);
        Diagnostic skipped = Assert.Single(read.Diagnostics, d => !d.IsError);
        Assert.Equal(ExchangeDiagnostics.EntitySkipped, skipped.Code);
        // The entities the translation refused come first, the first of them giving the reason
        Assert.Contains($": {named}. The first ({named.Split(',')[0]}) says: {why}. Nothing else was read: the model is empty.", skipped.Message, StringComparison.Ordinal);
    }

    private const string BoundUnread = "A face one of whose bounds couldn't be read is left out";
    private const string LoopUnmade = "A face whose loop couldn't be made is left out";
    private const string NoBound = "A face with no bound on a surface of infinite extent is left out";
    private const string Loose = "A curve, point or surface that is an item of a shape representation, not in a geometric set, isn't read";

    /// <summary>
    /// The silent wrong: a face whose only bound's loop isn't in the file (#99) was its surface's whole extent, on every
    /// kind of surface (a plane, a cylinder and a cone of area 2E+100 and no edges; a sphere, a torus and a B-spline patch
    /// whole), as was one whose bound itself isn't there, or is of the wrong type.
    /// </summary>
    [Theory]
    [InlineData("plane")]
    [InlineData("cylinder")]
    [InlineData("cone")]
    [InlineData("sphere")]
    [InlineData("torus")]
    [InlineData("bspline")]
    public void STEP_face_whose_only_bound_isnt_there_is_left_out_and_named_not_made_its_whole_surface(string surface)
    {
        string loopMissing = StepOf(Surfaces[surface] + "\n#72=FACE_OUTER_BOUND('',#99,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);\n" + Shell);
        AssertNothingLeftNaming(Read(loopMissing), loopMissing, "#80, #72", BoundUnread);

        string boundMissing = StepOf(Surfaces[surface] + "\n#80=ADVANCED_FACE('',(#99),#60,.T.);\n" + Shell);
        AssertNothingLeftNaming(Read(boundMissing), boundMissing, "#80", BoundUnread);

        string wrongType = StepOf(Surfaces[surface] + "\n#72=FACE_OUTER_BOUND('',#1,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);\n" + Shell);
        AssertNothingLeftNaming(Read(wrongType), wrongType, "#80, #72", BoundUnread);
    }

    /// <summary>
    /// The same face's other ways of losing a bound: a plain bound's loop missing; the outer bound missing, which left
    /// the hole as the face (area 4); a hole's bound or loop missing, which left the face whole (100, not 96); a loop
    /// one of whose oriented edges, or an oriented edge's edge, is missing, which left an open loop of 3 edges; an empty
    /// loop (decision 2961); a side whose curve is missing (refused at the base already, decision 2961); a subedge,
    /// which neither OCCT nor Kerf reads, refused loudly where the base made an invalid face of three edges without a
    /// word (a known limitation, decision 3135).
    /// </summary>
    [Theory]
    [InlineData("#72=FACE_BOUND('',#99,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);", "#80, #72", BoundUnread)]
    [InlineData(Inner + "\n#72=FACE_OUTER_BOUND('',#99,.T.);\n#73=FACE_BOUND('',#71,.T.);\n#80=ADVANCED_FACE('',(#72,#73),#60,.T.);", "#80, #72", BoundUnread)]
    [InlineData(Outer + "\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#73=FACE_BOUND('',#99,.T.);\n#80=ADVANCED_FACE('',(#72,#73),#60,.T.);", "#80, #73", BoundUnread)]
    [InlineData(Outer + "\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#80=ADVANCED_FACE('',(#72,#99),#60,.T.);", "#80", BoundUnread)]
    [InlineData("#70=EDGE_LOOP('',(#50,#51,#99,#53));\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);", "#80, #70", LoopUnmade)]
    [InlineData("#70=EDGE_LOOP('',(#50,#51,#58,#53));\n#58=ORIENTED_EDGE('',*,*,#99,.T.);\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);", "#80, #58, #70", LoopUnmade)]
    [InlineData("SUBEDGE", "#80, #70", LoopUnmade)]
    [InlineData("OPEN CURVE", "#80, #40, #70", LoopUnmade)]
    [InlineData("#70=EDGE_LOOP('',());\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);", "#80, #70", LoopUnmade)]
    public void STEP_face_that_loses_any_bound_is_left_out_and_named(string face, string named, string why)
    {
        string step = face switch
        {
            "SUBEDGE" => StepOf(Plane + "\n#59=SUBEDGE('',#11,#12,#40);\n#58=ORIENTED_EDGE('',*,*,#59,.T.);\n#70=EDGE_LOOP('',(#58,#51,#52,#53));\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);\n" + Shell),
            // a side's EDGE_CURVE whose LINE isn't there
            "OPEN CURVE" => StepOf(Plane + "\n" + Outer + "\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);\n" + Shell)
                .Replace("#40=EDGE_CURVE('',#11,#12,#30,.T.);", "#40=EDGE_CURVE('',#11,#12,#99,.T.);", StringComparison.Ordinal),
            _ => StepOf(Plane + "\n" + face + "\n" + Shell),
        };
        AssertNothingLeftNaming(Read(step), step, named, why);

        // The sound face, with and without its hole, is read as before
        Shape square = Read(StepOf(Plane + "\n" + Outer + "\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);\n" + Shell)).Value.ToShape().Value;
        Assert.Equal(100, square.IntegrateArea().Value, 1e-9);
        Result<ModelNode> holed = Read(StepOf(Plane + "\n" + Outer + "\n" + Inner + "\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#73=FACE_BOUND('',#71,.T.);\n#80=ADVANCED_FACE('',(#72,#73),#60,.T.);\n" + Shell));
        Assert.True(holed.IsSuccess, holed.Error?.Message);
        Assert.Empty(holed.Diagnostics);
        Assert.Equal(96, holed.Value.ToShape().Value.IntegrateArea().Value, 1e-9);
    }

    // A circle of radius 2 about (5, 5) on z = 0, one closed edge (#105) whose curve is the one given; and a circle of
    // radius 4 at z = 3 (on the sphere of radius 5), and the cone's rim of radius 5 at z = 0
    private static string Circle(string curve) => "#100=CARTESIAN_POINT('',(5.,5.,0.));\n#101=AXIS2_PLACEMENT_3D('',#100,#20,#21);\n"
        + "#102=CARTESIAN_POINT('',(7.,5.,0.));\n#103=VERTEX_POINT('',#102);\n#104=CIRCLE('',#101,2.);\n" + $"#105=EDGE_CURVE('',#103,#103,{curve},.T.);\n";
    private static string Cap(string curve) => "#100=CARTESIAN_POINT('',(0.,0.,3.));\n#101=AXIS2_PLACEMENT_3D('',#100,#20,#21);\n"
        + "#102=CARTESIAN_POINT('',(4.,0.,3.));\n#103=VERTEX_POINT('',#102);\n#104=CIRCLE('',#101,4.);\n" + $"#105=EDGE_CURVE('',#103,#103,{curve},.T.);\n";
    private static string Rim(string curve) => "#102=CARTESIAN_POINT('',(5.,0.,0.));\n#103=VERTEX_POINT('',#102);\n#104=CIRCLE('',#25,5.);\n"
        + $"#105=EDGE_CURVE('',#103,#103,{curve},.T.);\n";
    private const string Hole = "#106=ORIENTED_EDGE('',*,*,#105,.F.);\n#107=EDGE_LOOP('',(#106));\n#108=FACE_BOUND('',#107,.T.);\n"
                                + Outer + "\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#80=ADVANCED_FACE('',(#72,#108),#60,.T.);\n";
    private const string Disc = "#106=ORIENTED_EDGE('',*,*,#105,.T.);\n#107=EDGE_LOOP('',(#106));\n#108=FACE_OUTER_BOUND('',#107,.T.);\n"
                                + "#80=ADVANCED_FACE('',(#108),#60,.T.);\n";

    /// <summary>
    /// Review 1's F1: a loop of one closed edge (a round hole, a disc, a cap) whose curve isn't in the file (#99) or is
    /// of the wrong type (a direction). OCCT passes over a closed edge that fails as degenerate, so the loop was a wire of
    /// no edges: the square with a round hole was 100 where 87.43 is right, the disc a plane face of 2E+100, the sphere's
    /// cap the whole sphere, the cone's rim face the whole cone, each a success. Only an edge whose curve was read is
    /// passed over now; the face is left out and named. The sound files read as before.
    /// </summary>
    [Theory]
    [InlineData("hole", "#99")]
    [InlineData("hole", "#20")]
    [InlineData("disc", "#99")]
    [InlineData("disc", "#20")]
    [InlineData("sphere", "#99")]
    [InlineData("cone", "#99")]
    public void STEP_face_whose_closed_edge_has_no_curve_is_left_out_and_named(string kind, string curve)
    {
        string Body(string c) => kind switch
        {
            "hole" => Plane + "\n" + Circle(c) + Hole,
            "disc" => Plane + "\n" + Circle(c) + Disc,
            "sphere" => Surfaces["sphere"] + "\n" + Cap(c) + Disc,
            _ => Surfaces["cone"] + "\n" + Rim(c) + Disc,
        };
        string step = StepOf(Body(curve) + Shell);
        AssertNothingLeftNaming(Read(step), step, "#80, #105, #107", LoopUnmade);

        Result<ModelNode> sound = Read(StepOf(Body("#104") + Shell));
        Assert.True(sound.IsSuccess, sound.Error?.Message);
        Assert.Empty(sound.Diagnostics);
        double area = kind switch
        {
            "hole" => 100 - 4 * Math.PI,
            "disc" => 4 * Math.PI,
            "sphere" => 2 * Math.PI * 5 * 2, // a cap of height 2 on a sphere of radius 5
            _ => 163.821, // the cone below its rim, as read at the base
        };
        Assert.Equal(area, Assert.Single(sound.Value.ToShape().Value.AllFaces()).IntegrateArea().Value, kind == "cone" ? 1e-3 : 1e-6);
    }

    /// <summary>
    /// A disc whose circle has a radius of 0, a curve of bad data that is read: the healing removes its one edge as too
    /// small, leaving the plane's whole extent (2E+100), which the check of validity passes. That is a face with no bound
    /// on a surface of infinite extent, left out and named as one is (decision 3135), alone, beside a sound face in its
    /// shell, and as a loose face. A sphere's cap so left keeps the sphere's natural extent (100π), as a sphere's face
    /// with no bound does (OCCT's issue 24283).
    /// </summary>
    [Fact]
    public void STEP_disc_whose_circle_has_no_radius_is_left_out_and_named()
    {
        const string Healed = "A face whose edges the healing removed, on a surface of infinite extent, is left out";
        static string NoRadius(string circle) => circle.Replace("CIRCLE('',#101,2.)", "CIRCLE('',#101,0.)", StringComparison.Ordinal)
                                                       .Replace("CIRCLE('',#101,4.)", "CIRCLE('',#101,0.)", StringComparison.Ordinal);

        string alone = StepOf(Plane + "\n" + NoRadius(Circle("#104")) + Disc + Shell);
        AssertNothingLeftNaming(Read(alone), alone, "#80", Healed);
        string loose = StepOf(Plane + "\n" + NoRadius(Circle("#104")) + Disc, "SHAPE_REPRESENTATION", "#80");
        AssertNothingLeftNaming(Read(loose), loose, "#80", Healed);

        Result<ModelNode> beside = Read(StepOf(Plane + "\n" + NoRadius(Circle("#104")) + Disc + Outer + "\n#72=FACE_OUTER_BOUND('',#70,.T.);\n"
                                               + "#83=ADVANCED_FACE('',(#72),#60,.T.);\n#81=OPEN_SHELL('',(#80,#83));\n#82=SHELL_BASED_SURFACE_MODEL('',(#81));"));
        Assert.True(beside.IsSuccess, beside.Error?.Message);
        Assert.Equal(100, Assert.Single(beside.Value.ToShape().Value.AllFaces()).IntegrateArea().Value, 1e-9);
        Diagnostic skipped = Assert.Single(beside.Diagnostics);
        Assert.Equal(ExchangeDiagnostics.EntitySkipped, skipped.Code);
        Assert.EndsWith($": #80. The first (#80) says: {Healed}.", skipped.Message, StringComparison.Ordinal);

        // Review 2's G1: the face referred to again stays out. N8: the shell, then the disc again as its own item; N3: the
        // disc and the square as items, and the disc again in a related representation; N9: the disc first, then the
        // shell. The disc's entity was still bound to its healed face, its whole plane, which the second reference put back
        string square = Outer + "\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#83=ADVANCED_FACE('',(#72),#60,.T.);\n";
        string disc = Plane + "\n" + NoRadius(Circle("#104")) + Disc + square;
        foreach (string again in new[]
                 {
                     StepOf(disc + "#81=OPEN_SHELL('',(#80,#83));\n#82=SHELL_BASED_SURFACE_MODEL('',(#81));", "SHAPE_REPRESENTATION", "#82,#80"),
                     StepOf(disc + "#81=OPEN_SHELL('',(#80,#83));\n#82=SHELL_BASED_SURFACE_MODEL('',(#81));", "SHAPE_REPRESENTATION", "#80,#82"),
                     StepOf(disc + "#930=SHAPE_REPRESENTATION('',(#80),#904);\n#931=SHAPE_REPRESENTATION_RELATIONSHIP('','',#905,#930);", "SHAPE_REPRESENTATION", "#80,#83"),
                 })
        {
            Result<ModelNode> read = Read(again);
            Assert.True(read.IsSuccess, read.Error?.Message);
            Assert.All(read.Value.ToShape().Value.AllFaces(), f => Assert.Equal(100, f.IntegrateArea().Value, 1e-9));
            Assert.NotEmpty(read.Value.ToShape().Value.AllFaces());
            Assert.EndsWith($": #80. The first (#80) says: {Healed}.", Assert.Single(read.Diagnostics).Message, StringComparison.Ordinal);
        }

        Result<ModelNode> sphere = Read(StepOf(Surfaces["sphere"] + "\n" + NoRadius(Cap("#104")) + Disc + Shell));
        Assert.True(sphere.IsSuccess, sphere.Error?.Message);
        Assert.Equal(100 * Math.PI, Assert.Single(sphere.Value.ToShape().Value.AllFaces()).IntegrateArea().Value, 1e-6);
    }

    /// <summary>
    /// A face with no bounds is its surface's natural extent, as OCCT's issue 24283 reads a sphere's (kept: a sphere of
    /// radius 5, 100π); on a plane that extent is infinite, as it is for a face whose only bound is a vertex loop on a
    /// plane, which OCCT passes over: left out and named.
    /// </summary>
    [Fact]
    public void STEP_face_with_no_bound_is_its_natural_extent_only_where_that_is_finite()
    {
        Result<ModelNode> sphere = Read(StepOf(Surfaces["sphere"] + "\n#80=ADVANCED_FACE('',(),#60,.T.);\n" + Shell));
        Assert.True(sphere.IsSuccess, sphere.Error?.Message);
        Assert.Equal(100 * Math.PI, Assert.Single(sphere.Value.ToShape().Value.AllFaces()).IntegrateArea().Value, 1e-6);

        string plane = StepOf(Plane + "\n#80=ADVANCED_FACE('',(),#60,.T.);\n" + Shell);
        AssertNothingLeftNaming(Read(plane), plane, "#80", NoBound);

        string vertexLoop = StepOf(Plane + "\n#70=VERTEX_LOOP('',#11);\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);\n" + Shell);
        AssertNothingLeftNaming(Read(vertexLoop), vertexLoop, "#80", NoBound);
    }

    /// <summary>
    /// Beside a sound face in its shell, the face whose bound isn't there is left out and named, and the read keeps the
    /// sound one, a success (decision 3001's partial read): before, the shell held a second face of area 2E+100.
    /// </summary>
    [Fact]
    public void STEP_face_whose_bound_isnt_there_is_left_out_of_its_shell_beside_a_sound_face()
    {
        string step = StepOf(Plane + "\n" + Outer + "\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);\n"
                             + "#74=FACE_OUTER_BOUND('',#99,.T.);\n#83=ADVANCED_FACE('',(#74),#60,.T.);\n#81=OPEN_SHELL('',(#80,#83));\n#82=SHELL_BASED_SURFACE_MODEL('',(#81));");

        Result<ModelNode> read = Read(step);

        Assert.True(read.IsSuccess, read.Error?.Message);
        Face face = Assert.Single(read.Value.ToShape().Value.AllFaces());
        Assert.Equal(100, face.IntegrateArea().Value, 1e-9);
        Diagnostic skipped = Assert.Single(read.Diagnostics);
        Assert.Equal(ExchangeDiagnostics.EntitySkipped, skipped.Code);
        Assert.Equal($"2 entities of the STEP data couldn't be read, and what refers to them is missing from the model or, where it could be, was made without them: #83, #74. The first (#83) says: {BoundUnread}.", skipped.Message);
    }

    /// <summary>
    /// A face that isn't in a shell (an item of a shape representation) is left out the same way; so is the face of a
    /// solid's closed shell, and a box one of whose six faces' bound isn't there reads as the other five, named.
    /// </summary>
    [Fact]
    public void STEP_loose_face_and_a_solids_face_whose_bound_isnt_there_are_left_out_and_named()
    {
        string loose = StepOf(Plane + "\n#72=FACE_OUTER_BOUND('',#99,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);", "SHAPE_REPRESENTATION", "#80");
        AssertNothingLeftNaming(Read(loose), loose, "#80, #72", BoundUnread);

        string solid = StepOf(Plane + "\n#72=FACE_OUTER_BOUND('',#99,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);\n#81=CLOSED_SHELL('',(#80));\n#82=MANIFOLD_SOLID_BREP('',#81);",
                              "ADVANCED_BREP_SHAPE_REPRESENTATION");
        AssertNothingLeftNaming(Read(solid), solid, "#80, #72", BoundUnread);

        var written = new MemoryStream();
        Assert.True(Step.Write(Fixtures.Box(), written).IsSuccess);
        string box = Encoding.ASCII.GetString(written.ToArray());
        Match bound = Regex.Match(box, @"^(#\d+) = FACE_BOUND\('',(#\d+),", RegexOptions.Multiline);
        Assert.True(bound.Success);
        Match face = Regex.Match(box, $@"^(#\d+) = ADVANCED_FACE\('',\({bound.Groups[1].Value}\),", RegexOptions.Multiline);
        Assert.True(face.Success);
        string broken = box.Remove(bound.Groups[2].Index, bound.Groups[2].Length).Insert(bound.Groups[2].Index, "#99999");

        Result<ModelNode> read = Read(broken);

        Assert.True(read.IsSuccess, read.Error?.Message);
        Shape shape = read.Value.ToShape().Value;
        Assert.Equal(5, shape.AllFaces().Length);
        Assert.All(shape.AllFaces(), f => Assert.True(f.IntegrateArea().Value < 1000));
        Assert.Equal(2, read.Diagnostics.Count());
        Diagnostic skipped = Assert.Single(read.Diagnostics, d => d.Code == ExchangeDiagnostics.EntitySkipped);
        Assert.Contains($"{face.Groups[1].Value}, {bound.Groups[1].Value}. The first ({face.Groups[1].Value}) says: {BoundUnread}.", skipped.Message, StringComparison.Ordinal);
        // the five faces left bound no volume: the solid is said to read back open, by its entity (decision 96802)
        Match solidEntity = Regex.Match(box, @"^(#\d+) = MANIFOLD_SOLID_BREP\(", RegexOptions.Multiline);
        Assert.True(solidEntity.Success);
        Diagnostic open = Assert.Single(read.Diagnostics, d => d.Code == ExchangeDiagnostics.SolidNotClosed);
        Assert.Contains($"(from {solidEntity.Groups[1].Value})", open.Message, StringComparison.Ordinal);
    }

    /// <summary>
    /// The read that leaves out faces of two products, each its only face: "all 2 of its roots" (decision 3001's wording
    /// for more than one root, with the value <c>roots</c> 2).
    /// </summary>
    [Fact]
    public void STEP_read_whose_two_roots_give_nothing_says_all_of_them()
    {
        string one = StepOf(Plane + "\n#72=FACE_OUTER_BOUND('',#99,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);\n" + Shell);
        string data = one[(one.IndexOf("DATA;\n", StringComparison.Ordinal) + 6)..one.IndexOf("ENDSEC;\nEND-ISO", StringComparison.Ordinal)];
        string two = one.Replace("ENDSEC;\nEND-ISO", Regex.Replace(data, @"#(\d+)", m => "#" + (int.Parse(m.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture) + 1000).ToString(System.Globalization.CultureInfo.InvariantCulture)) + "ENDSEC;\nEND-ISO", StringComparison.Ordinal);

        Result<ModelNode> read = Read(two);

        Assert.False(read.IsSuccess);
        Assert.Equal(ExchangeDiagnostics.NothingDone, read.Error!.Code);
        Assert.Equal("Nothing was read: all 2 of its roots for transfer in the STEP data (2 PRODUCT_DEFINITION) gave no shape.", read.Error.Message);
        Assert.True(read.Error.TryGetValue("roots", out double roots));
        Assert.Equal(2, roots);
        Assert.True(read.Error.TryGetValue("entities", out double entities));
        Assert.Equal(EntityCount(two), entities);
        Assert.Contains(": #80, #1080, #72, #1072.", Assert.Single(read.Diagnostics, d => !d.IsError).Message, StringComparison.Ordinal);
    }

    /// <summary>
    /// A curve, point or surface placed straight among a shape representation's items, not in a geometric set, isn't
    /// read, as in OCCT, and is now named: alone the read fails (decision 3001) with the warning, where it said only that
    /// the root gave no shape; beside a face the read succeeds with it, where the curve went missing without a word. A
    /// placement there is a frame, not geometry left out, and isn't named; a curve in a geometric curve set is read.
    /// </summary>
    [Fact]
    public void STEP_curve_point_or_surface_placed_straight_in_a_shape_representation_is_named_as_not_read()
    {
        string line = StepOf(Line, "SHAPE_REPRESENTATION", "#90");
        AssertNothingLeftNaming(Read(line), line, "#90", Loose);
        string points = StepOf("", "SHAPE_REPRESENTATION", "#1,#2");
        AssertNothingLeftNaming(Read(points), points, "#1, #2", Loose);

        string square = Plane + "\n" + Outer + "\n#72=FACE_OUTER_BOUND('',#70,.T.);\n#80=ADVANCED_FACE('',(#72),#60,.T.);\n" + Shell;
        foreach ((string body, string items, string named) in new[] { (square + "\n" + Line, "#82,#90", "#90"),
                                                                      (square.Replace(Plane, Surfaces["bspline"] + "\n#59=PLANE('',#25);", StringComparison.Ordinal).Replace("),#60,", "),#59,", StringComparison.Ordinal), "#82,#60", "#60") })
        {
            Result<ModelNode> beside = Read(StepOf(body, "SHAPE_REPRESENTATION", items));
            Assert.True(beside.IsSuccess, beside.Error?.Message);
            Assert.Equal(100, Assert.Single(beside.Value.ToShape().Value.AllFaces()).IntegrateArea().Value, 1e-9);
            Diagnostic skipped = Assert.Single(beside.Diagnostics);
            Assert.Equal(ExchangeDiagnostics.EntitySkipped, skipped.Code);
            Assert.Equal($"1 entities of the STEP data couldn't be read, and what refers to them is missing from the model or, where it could be, was made without them: {named}. The first ({named}) says: {Loose}.", skipped.Message);
        }

        Result<ModelNode> placed = Read(StepOf(square, items: "#82,#25"));
        Assert.True(placed.IsSuccess, placed.Error?.Message);
        Assert.Empty(placed.Diagnostics);

        // Nor the items of a property's representation: a validation property's centroid, a shape aspect's curve and
        // surface, as CAx-IF's files write them (OCCT's trj2_as1-ec-214.stp, trj7_c2-sd-214.stp, trj12_gd1-id-214.stp)
        string properties = square + "\n#930=PROPERTY_DEFINITION('geometric_validation_property','centroid',#916);"
                            + "\n#931=SHAPE_REPRESENTATION('centroid',(#1),#904);\n#932=SHAPE_DEFINITION_REPRESENTATION(#930,#931);"
                            + "\n#933=SHAPE_ASPECT('','',#916,.F.);\n#934=PROPERTY_DEFINITION('','',#933);"
                            + "\n#935=SHAPE_REPRESENTATION('',(#30,#60),#904);\n#936=SHAPE_DEFINITION_REPRESENTATION(#934,#935);";
        Result<ModelNode> ofProperties = Read(StepOf(properties));
        Assert.True(ofProperties.IsSuccess, ofProperties.Error?.Message);
        Assert.Empty(ofProperties.Diagnostics);
        Assert.Equal(100, ofProperties.Value.ToShape().Value.IntegrateArea().Value, 1e-9);

        Result<ModelNode> set = Read(StepOf(Line + "\n#91=GEOMETRIC_CURVE_SET('',(#90));", "GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION", "#91"));
        Assert.True(set.IsSuccess, set.Error?.Message);
        Assert.Empty(set.Diagnostics);
        Assert.Equal(10, Assert.Single(set.Value.ToShape().Value.AllEdges()).IntegrateLength().Value, 1e-9);
    }
}
