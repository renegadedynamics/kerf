// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text;
using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.DataExchange.Tests.STEPControl;

/// <summary>
/// A STEP edge on a periodic curve too short for the kernel to resolve (decision 2859): the edge builder refuses it, and
/// the reader, which then makes the edge from the file's vertices itself, says so with a warning,
/// <c>construction.piece-too-short</c>, naming the edge.
/// </summary>
public class StepShortPieceTests(ITestOutputHelper output)
{
    [Fact]
    public void An_edge_too_short_to_resolve_is_read_with_a_warning_naming_it()
    {
        // A sliver of a plane between an arc of a circle of radius 1e5, 5e-10 radians long (5e-5 in length), and its chord
        var read = Step.Read(new MemoryStream(Encoding.ASCII.GetBytes(SliverStep(1e5, 5e-10))));
        Assert.True(read.IsSuccess, read.Error?.Message);
        var warning = Assert.Single(read.Diagnostics, d => d.Code == ConstructionDiagnostics.PieceTooShort);
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.StartsWith("1 edge of the STEP data (#40) spans less", warning.Message);
        foreach (var edge in read.Value.ToShape().Value.AllEdges())
            if (edge.TryGetCurve(out var curve, out var range))
                output.WriteLine(FormattableString.Invariant($"{curve!.GetType().Name}: range {range.Minimum:R} to {range.Maximum:R}"));

        // Longer than the limit, nothing to say
        var longer = Step.Read(new MemoryStream(Encoding.ASCII.GetBytes(SliverStep(1e5, 5e-9))));
        Assert.True(longer.IsSuccess, longer.Error?.Message);
        Assert.DoesNotContain(longer.Diagnostics, d => d.Code == ConstructionDiagnostics.PieceTooShort);
    }

    private static string SliverStep(double radius, double angle)
    {
        // STEP's reals have a point
        static string R(double v) { string t = v.ToString("R", System.Globalization.CultureInfo.InvariantCulture); return t.Contains('.') ? t : t.Contains('E') ? t.Replace("E", ".E") : t + "."; }
        string P(double x, double y) => $"({R(x)},{R(y)},0.)";
        return string.Join('\n',
            "ISO-10303-21;", "HEADER;", "FILE_DESCRIPTION((''),'2;1');", "FILE_NAME('','',(''),(''),'','','');",
            "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 3 1 1 1 }'));", "ENDSEC;", "DATA;",
            $"#1=CARTESIAN_POINT('',{P(radius, 0)});", $"#2=CARTESIAN_POINT('',{P(radius * Math.Cos(angle), radius * Math.Sin(angle))});",
            "#11=VERTEX_POINT('',#1);", "#12=VERTEX_POINT('',#2);",
            "#20=DIRECTION('',(0.,0.,1.));", "#21=DIRECTION('',(1.,0.,0.));", "#19=DIRECTION('',(0.,-1.,0.));",
            "#22=CARTESIAN_POINT('',(0.,0.,0.));", "#25=AXIS2_PLACEMENT_3D('',#22,#20,#21);",
            $"#30=CIRCLE('',#25,{R(radius)});",
            "#33=VECTOR('',#19,1.);", "#34=LINE('',#2,#33);", "#36=PLANE('',#25);",
            "#40=EDGE_CURVE('',#11,#12,#30,.T.);", "#41=EDGE_CURVE('',#12,#11,#34,.T.);",
            "#50=ORIENTED_EDGE('',*,*,#40,.T.);", "#51=ORIENTED_EDGE('',*,*,#41,.T.);",
            "#60=EDGE_LOOP('',(#50,#51));", "#62=FACE_OUTER_BOUND('',#60,.T.);",
            "#64=ADVANCED_FACE('',(#62),#36,.T.);", "#65=OPEN_SHELL('',(#64));", "#66=SHELL_BASED_SURFACE_MODEL('',(#65));",
            "#70=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));", "#71=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));",
            "#72=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());",
            "#73=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#70,'distance_accuracy_value','');",
            "#74=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#73))GLOBAL_UNIT_ASSIGNED_CONTEXT((#70,#71,#72))REPRESENTATION_CONTEXT('',''));",
            "#75=MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',(#66),#74);",
            "#80=APPLICATION_CONTEXT('automotive design');", "#81=PRODUCT_CONTEXT('',#80,'mechanical');", "#82=PRODUCT('sliver','sliver','',(#81));",
            "#83=PRODUCT_DEFINITION_FORMATION('','',#82);", "#84=PRODUCT_DEFINITION_CONTEXT('part definition',#80,'design');",
            "#85=PRODUCT_DEFINITION('','',#83,#84);", "#86=PRODUCT_DEFINITION_SHAPE('','',#85);", "#87=SHAPE_DEFINITION_REPRESENTATION(#86,#75);",
            "ENDSEC;", "END-ISO-10303-21;", "");
    }
}
