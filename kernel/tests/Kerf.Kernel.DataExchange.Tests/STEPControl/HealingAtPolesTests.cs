// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Exchange.Framework.Selection;
using Kerf.Engine.Exchange.Step;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Kernel.DataExchange.Tests.StepGen;
using Kerf.Topology;

namespace Kerf.Kernel.DataExchange.Tests.STEPControl;

/// <summary>
/// The healing at a sphere's pole on a file of OCCT's corpus (decision 2425): <c>trj3_s1-db-214.stp</c> has two faces
/// on spheres of radius 6, mirror images of each other across y = 0. OCCT 8.0.1's line through the pole gave the second
/// a pcurve that went round the other way, so the face was the rest of the sphere: 344.5015, which with its twin's
/// 107.888 is the whole sphere, 4 pi 36 = 452.389. Now it is its twin's mirror image.
/// </summary>
public class HealingAtPolesTests
{
    private static (double Area, Point3D Centre) Measure(in Shape theFace)
    {
        var aProps = new Properties();
        MassPropertiesBuilder.SurfaceProperties(theFace, aProps);
        return (aProps.Mass(), aProps.CentreOfMass());
    }

    [Fact]
    public void A_face_on_a_sphere_through_its_pole_is_its_twins_mirror_image_not_the_rest_of_the_sphere()
    {
        string? aPath = StepRoundTripTests.CorpusFiles().SingleOrDefault(f => Path.GetFileName(f) == "trj3_s1-db-214.stp");
        if (aPath is null)
        {
            return; // OCCT's dataset not fetched
        }
        var aReader = new StepReader();
        Assert.Equal(ReturnStatus.RetDone, aReader.ReadFile(aPath));
        aReader.TransferRoots();
        var aOnSpheres = new List<(double Area, Point3D Centre)>();
        for (Explorer aFaces = new(aReader.OneShape(), ShapeKind.Face); aFaces.More(); aFaces.Next())
        {
            Face aFace = ShapeCasts.Face(aFaces.Current());
            // the faces on spheres of radius 6 about (15, 0, 0): the twins and, in 8.0.1, the rest of the second's sphere
            if (Tool.Surface(aFace) is SphericalSurface { Radius: 6.0 } && Measure(aFace) is var aMeasure
                && Math.Abs(aMeasure.Centre.X - 16.0) < 4.0 && Math.Abs(aMeasure.Centre.Y) < 4.0 && Math.Abs(aMeasure.Centre.Z) < 1.0)
            {
                aOnSpheres.Add(aMeasure);
            }
        }

        Assert.DoesNotContain(aOnSpheres, f => f.Area > 2.0 * Math.PI * 36.0); // more than half the sphere
        (double Area, Point3D Centre) anUpper = Assert.Single(aOnSpheres, f => Math.Abs(f.Centre.X - 15.04) < 0.5 && Math.Abs(f.Centre.Y - 3.11) < 0.5);
        (double Area, Point3D Centre) aLower = Assert.Single(aOnSpheres, f => Math.Abs(f.Centre.X - 15.04) < 0.5 && Math.Abs(f.Centre.Y + 3.11) < 0.5);
        Assert.Equal(107.888, anUpper.Area, 1e-3);
        Assert.Equal(anUpper.Area, aLower.Area, 2e-3);
        Assert.True(aLower.Centre.IsEqual(new Point3D(anUpper.Centre.X, -anUpper.Centre.Y, anUpper.Centre.Z), 1e-4),
                    $"{anUpper.Centre} and {aLower.Centre}");
    }

    /// <summary>
    /// A hollow half ball of radii 60 and 59 with a tube on it, in three files of the corpus (decision 78001): one of the two
    /// quarters of the outer sphere was read as the rest of it, 34,450 for 10,789, and the part as 881,147, valid, with no
    /// diagnostic. The two add up to the whole ball of radius 60, 904,778.684: the wrong one was the ball less the part.
    /// </summary>
    [Theory]
    [InlineData("trj3_s1-ct-203.stp")]
    [InlineData("trj3_s1-ct-214.stp")]
    [InlineData("trj5_s1-in-214.stp")]
    public void A_hollow_half_ball_with_a_tube_is_not_the_rest_of_the_ball(string theFile)
    {
        string? aPath = StepRoundTripTests.CorpusFiles().SingleOrDefault(f => Path.GetFileName(f) == theFile);
        if (aPath is null)
        {
            return; // OCCT's dataset not fetched
        }
        var aReader = new StepReader();
        Assert.Equal(ReturnStatus.RetDone, aReader.ReadFile(aPath));
        aReader.TransferRoots();
        var aVolumes = new List<double>();
        for (Explorer aSolids = new(aReader.OneShape(), ShapeKind.Solid); aSolids.More(); aSolids.Next())
        {
            var aProps = new Properties();
            MassPropertiesBuilder.VolumeProperties(aSolids.Current(), aProps);
            aVolumes.Add(aProps.Mass());
        }

        Assert.DoesNotContain(aVolumes, v => v > 800000.0 && v < 904778.684);
        Assert.Single(aVolumes, v => Math.Abs(v - 23631.227) < 10.0); // integrated without a tolerance: 23,634.2 in two of them
    }

    /// <summary>
    /// Slivers of a sphere from pole to pole, and spheres less one, whose sides swing east and west and are drawn faster at one
    /// end than at the other (decision 78001). The area that places the runs was first read from a polygon of 32 steps an edge,
    /// which on these was off by more than the sliver, so faces that read right became the rest of the sphere.
    /// </summary>
    [Fact]
    public void A_sliver_from_pole_to_pole_with_uneven_wavy_sides_is_not_the_rest_of_the_sphere()
    {
        var random = new Random(78001);
        double In(double low, double high) => low + ((high - low) * random.NextDouble());
        for (int i = 0; i < 60; i++)
        {
            double share = Math.Pow(10, In(-2.7, -1.7)), from = In(0, 2 * Math.PI), swing = In(0.6, 1.2), phase = In(0, 6), pace = In(3, 5) * (i % 2 == 0 ? 1 : -1);
            share = i % 4 == 3 ? 1 - share : share;
            var reader = new StepReader();
            using var stream = new MemoryStream(System.Text.Encoding.Latin1.GetBytes(Sliver(share * 2 * Math.PI, from, swing, 1 + (i % 5), phase, pace)));
            Assert.Equal(ReturnStatus.RetDone, reader.ReadStream("sliver", stream));
            reader.TransferRoots();
            double read = Measure(reader.OneShape()).Area / (4 * Math.PI);
            Assert.True(Math.Abs(read - share) < 5e-4, $"face {i}: {read:G6} of the sphere for {share:G6}");
        }
    }

    // A face on the unit sphere between two sides from pole to pole, `width` apart: cubic splines through
    // u = from + swing sin(2 waves t + phase) at latitude t, whose parameter runs exp(sidePace) times as fast at one end as at the other, the other way round on the second side
    private static string Sliver(double width, double from, double swing, int waves, double phase, double sidePace)
    {
        var text = new System.Text.StringBuilder();
        int last = 100;
        string Real(double d) => d.ToString("E15", System.Globalization.CultureInfo.InvariantCulture);
        int Entity(string entity)
        {
            text.Append($"#{++last}={entity};\n");
            return last;
        }

        int Point(in Vector3D p) => Entity($"CARTESIAN_POINT('',({Real(p.X)},{Real(p.Y)},{Real(p.Z)}))");
        int Side(double at, double pace)
        {
            const int spans = 300;
            (Vector3D P, Vector3D D) On(double q)
            {
                double e = Math.Exp(pace) - 1, t = (-Math.PI / 2) + (Math.PI * (Math.Exp(pace * q) - 1) / e), dt = Math.PI * pace * Math.Exp(pace * q) / e;
                double u = at + (swing * Math.Sin((2 * waves * t) + phase)), du = 2 * waves * swing * Math.Cos((2 * waves * t) + phase);
                (double su, double cu) = Math.SinCos(u);
                (double st, double ct) = Math.SinCos(t);
                return (new Vector3D(ct * cu, ct * su, st), new Vector3D((-st * cu) - (ct * su * du), (-st * su) + (ct * cu * du), ct) * dt);
            }

            var poles = new List<int>();
            for (int k = 0; k <= spans; k++)
            {
                (Vector3D p, Vector3D d) = On((double)k / spans);
                if (k > 0)
                {
                    poles.Add(Point(p - (d * (1.0 / (3 * spans)))));
                }

                if (k is 0 or spans)
                {
                    poles.Add(Point(p));
                }

                if (k < spans)
                {
                    poles.Add(Point(p + (d * (1.0 / (3 * spans)))));
                }
            }

            string Each(Func<int, string> of) => string.Join(",", Enumerable.Range(0, spans + 1).Select(of));
            return Entity($"B_SPLINE_CURVE_WITH_KNOTS('',3,({string.Join(",", poles.Select(p => "#" + p))}),.UNSPECIFIED.,.F.,.F.,"
                          + $"({Each(k => k is 0 or spans ? "4" : "2")}),({Each(k => Real((double)k / spans))}),.UNSPECIFIED.)");
        }

        int south = Entity($"VERTEX_POINT('',#{Point(new Vector3D(0, 0, -1))})"), north = Entity($"VERTEX_POINT('',#{Point(new Vector3D(0, 0, 1))})");
        int up = Entity($"EDGE_CURVE('',#{south},#{north},#{Side(from + width, sidePace)},.T.)"), down = Entity($"EDGE_CURVE('',#{south},#{north},#{Side(from, -sidePace)},.T.)");
        int loop = Entity($"EDGE_LOOP('',(#{Entity($"ORIENTED_EDGE('',*,*,#{up},.T.)")},#{Entity($"ORIENTED_EDGE('',*,*,#{down},.F.)")}))");
        int bound = Entity($"FACE_OUTER_BOUND('',#{loop},.T.)");
        int frame = Entity($"AXIS2_PLACEMENT_3D('',#{Point(new Vector3D(0, 0, 0))},#{Entity("DIRECTION('',(0.,0.,1.))")},#{Entity("DIRECTION('',(1.,0.,0.))")})");
        int face = Entity($"ADVANCED_FACE('',(#{bound}),#{Entity($"SPHERICAL_SURFACE('',#{frame},1.)")},.T.)");
        int model = Entity($"SHELL_BASED_SURFACE_MODEL('',(#{Entity($"OPEN_SHELL('',(#{face}))")}))");
        return "ISO-10303-21;\nHEADER;\nFILE_DESCRIPTION((''),'2;1');\nFILE_NAME('','',(''),(''),'','','');\n"
               + "FILE_SCHEMA(('AUTOMOTIVE_DESIGN { 1 0 10303 214 1 1 1 1 }'));\nENDSEC;\nDATA;\n"
               + "#1=APPLICATION_CONTEXT('');\n#3=PRODUCT_CONTEXT('',#1,'mechanical');\n#4=PRODUCT('a','a','',(#3));\n"
               + "#5=PRODUCT_DEFINITION_FORMATION('','',#4);\n#6=PRODUCT_DEFINITION_CONTEXT('part definition',#1,'design');\n"
               + "#7=PRODUCT_DEFINITION('design','',#5,#6);\n#8=PRODUCT_DEFINITION_SHAPE('','',#7);\n"
               + "#10=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));\n#11=(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.));\n"
               + "#12=(NAMED_UNIT(*)SI_UNIT($,.STERADIAN.)SOLID_ANGLE_UNIT());\n"
               + "#13=UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-07),#10,'distance_accuracy_value','');\n"
               + "#14=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#13))GLOBAL_UNIT_ASSIGNED_CONTEXT((#10,#11,#12))"
               + "REPRESENTATION_CONTEXT('',''));\n"
               + $"#15=MANIFOLD_SURFACE_SHAPE_REPRESENTATION('',(#{model}),#14);\n#16=SHAPE_DEFINITION_REPRESENTATION(#8,#15);\n{text}ENDSEC;\nEND-ISO-10303-21;\n";
    }
}
