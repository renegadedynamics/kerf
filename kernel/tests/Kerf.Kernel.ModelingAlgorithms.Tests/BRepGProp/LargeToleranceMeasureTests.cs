// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Decision 61006 (review 1 of perf/meas, R1-4; the owner's ruling of 9 December 2026): from a tolerance of 1e-3 up OCCT's
/// integration isn't adaptive, and a plane, cylinder, cone, sphere or torus wasn't confirmed, so a torus's volume at 0.1 came
/// back 12.7% out and a plane bounded by a Bézier's area at 0.1 came back nought, both silently. Every measure at every
/// tolerance now meets it, against the figure at 1e-10, or says it can't. Review 2 (R2-1): from 0.01 up the finer pass
/// that confirms a face isn't adaptive either, and two of OCCT's fixed passes can agree far from the integral, so a measure
/// there carries <see cref="MeasurementDiagnostics.AccuracyUnchecked"/> unless every face is a plane bounded by lines.
/// </summary>
public class LargeToleranceMeasureTests
{
    private static MassOptions At(double tolerance) => new() { Tolerance = tolerance, ParallelVolumes = false };

    private static Shape Ring(double r, double z) =>
        ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(0, 0, z), new Direction3D(0, 0, 1)), r)).Value]).Value.AsShape();

    private static Face Planar(params Edge[] edges) => ShapeFactory.FromWire(ShapeFactory.FromEdges(edges).Value, planarOnly: true).Value;

    // The reviewer's plane: a quadratic Bézier closed by a line, whose y' is nought at its middle, where one Gauss point falls
    private static Shape BezierPlane() =>
        Planar(ShapeFactory.FromCurve(new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(3, 8, 0), new Point3D(10, 0, 0)])).Value,
            ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(0, 0, 0)).Value).AsShape();

    private static Shape Torus() => Solid.Torus(6, 2).Value.Shape;

    private static IEnumerable<(string Name, Shape Shape)> Kinds()
    {
        yield return ("box", Solid.Box(10, 20, 30).Value.Shape.Moved(Placement.Translation(100, 50, -70)));
        yield return ("cylinder", Solid.Cylinder(3, 7).Value.Shape);
        yield return ("cone", Solid.Cone(3, 1, 7).Value.Shape);
        yield return ("sphere", Solid.Sphere(4).Value.Shape);
        yield return ("torus", Torus());
        yield return ("thin torus", Solid.Torus(20, 0.5).Value.Shape);
        yield return ("plane bounded by an ellipse", Planar(ShapeFactory.FromCurve(new EllipseCurve3D(Frame3D.XY, 5, 2)).Value).AsShape());
        yield return ("plane bounded by a Bézier", BezierPlane());
        yield return ("plane bounded by a Bézier, moved", BezierPlane().Moved(Placement.Translation(20, -5, 3)));
        yield return ("cylinder cut by a sphere", Solid.Cylinder(3, 10).Value.Shape.Cut(Solid.Sphere(4).Value.Shape.Moved(Placement.Translation(3, 0, 5))).Value.Shape);
        yield return ("torus cut by a cylinder", Torus().Cut(Solid.Cylinder(1.5, 10).Value.Shape.Moved(Placement.Translation(6, 0, -5))).Value.Shape);
        Shape loft = Sweeps.Loft([Ring(8, 0), Ring(9, 6), Ring(11, 12)], LoftOptions.Default with { MakeSolid = true }).Value.Shape;
        yield return ("loft", loft);
        // A B-spline face whose weight passes through nought: its fixed points' area is 32,600 times its own
        using Stream stream = typeof(LargeToleranceMeasureTests).Assembly.GetManifestResourceStream("BRepGProp.Issues.past-a-zero-weight.brep")!;
        Kerf.Engine.Topology.Tools.BrepTools.Read(out Shape zeroWeight, new StreamReader(stream));
        yield return ("face whose weight passes through nought", zeroWeight);
    }

    // The shape's size, a centre's error is judged against: its box's diagonal, or its enclosure's where only that is known;
    // where no finite box is known (decision 3036: the zero-weight face, continued past its knots through the zero), the
    // square root of its area at 1e-10, as review 2 judged centres, which is no larger than a diagonal
    private static double Size(Shape shape)
    {
        ShapeBox box = shape.CheckedBounds();
        if (box.TryGetBox(out BoundingBox known) || box.TryGetEnclosure(out known))
        {
            return known.Size.Magnitude;
        }

        return Math.Sqrt(Math.Abs(shape.Measure(Dimension.Area, At(1e-10)).Value.Mass));
    }

    // Within the tolerance of the figure at 1e-10 (a centre against its distance from the origin and the shape's size), or
    // said: failed, or warned of
    private static void MeetsOrSays(string name, Shape shape, Dimension dimension, double tolerance)
    {
        MassProperties fine = shape.Measure(dimension, At(1e-10)).Value;
        Result<MassProperties> measured = shape.Measure(dimension, At(tolerance));
        if (!measured.TryGetValue(out MassProperties? m) || measured.Diagnostics.Any(d => d.Code.ToString().StartsWith("measurement.", StringComparison.Ordinal)))
        {
            return;
        }

        double error = Math.Abs(m.Mass - fine.Mass) / Math.Abs(fine.Mass);
        double reach = fine.CenterOfMass.DistanceTo(new Point3D(0, 0, 0)) + Size(shape);
        double centre = m.CenterOfMass.DistanceTo(fine.CenterOfMass) / reach;
        Assert.True(error <= tolerance && centre <= tolerance,
            $"{name}'s {dimension} at {tolerance:G}: {m.Mass:R} against {fine.Mass:R} ({error:G3}), its centre {centre:G3} out, silently");
    }

    [Theory]
    [InlineData(0.1)]
    [InlineData(0.5)]
    [InlineData(1.0)]
    public void The_reviewers_torus_and_Bezier_plane_meet_a_large_tolerance(double tolerance)
    {
        MeetsOrSays("torus", Torus(), Dimension.Volume, tolerance);
        MeetsOrSays("plane bounded by a Bézier", BezierPlane(), Dimension.Area, tolerance);
        // The plane's area isn't nought any more, nor the torus's volume 12.7% out (base: 0 and 533.79 for 26.67 and 473.74)
        Assert.True(BezierPlane().IntegrateArea(At(tolerance)).Value > 0);
    }

    private static bool Warned<T>(Result<T> result) => result.Diagnostics.Any(d => d.Code == MeasurementDiagnostics.AccuracyUnchecked);

    private static Shape Issue(string file)
    {
        using Stream stream = typeof(LargeToleranceMeasureTests).Assembly.GetManifestResourceStream($"BRepGProp.Issues.{file}.brep")!;
        Kerf.Engine.Topology.Tools.BrepTools.Read(out Shape shape, new StreamReader(stream));
        return shape;
    }

    // Review 2's R2-1: OCC2755's face 0, an extruded ellipse, whose area OCCT's fixed points put at 53614.06 at 0.05 and at
    // 0.005 alike, 20.6% under its 67525.19, so a confirmation by the finer fixed pass agreed with it: from 0.01 up it's warned
    // of, below it confirmed adaptively
    [Theory]
    [InlineData(0.005)]
    [InlineData(0.01)]
    [InlineData(0.05)]
    [InlineData(0.1)]
    [InlineData(0.2)]
    [InlineData(0.5)]
    [InlineData(0.9)]
    [InlineData(0.999)]
    public void An_extruded_ellipse_meets_a_large_tolerance(double tolerance)
    {
        Shape face = Issue("OCC2755").AllFaces()[0].AsShape();
        Assert.Equal(67525.19, face.Measure(Dimension.Area, At(1e-10)).Value.Mass, 0.01);
        MeetsOrSays("OCC2755's face 0", face, Dimension.Area, tolerance);
        Assert.Equal(tolerance >= 0.01, Warned(face.Measure(Dimension.Area, At(tolerance))));
        Assert.Equal(tolerance >= 0.01, Warned(face.IntegrateArea(At(tolerance))));
    }

    // Review 2's R2-1: three centres 5.4% to 7.3% out at 0.05, judged as the reviewer judged them: against the distance of
    // the centre at 1e-9 from the origin and the square root of the area; from 0.01 up they're warned of
    [Theory]
    [InlineData("OCC26387-Paraboloid", 0.005)]
    [InlineData("bug25044_face55", 0.005)]
    [InlineData("bug26264_shroud", 0.005)]
    [InlineData("OCC26387-Paraboloid", 0.01)]
    [InlineData("OCC26387-Paraboloid", 0.05)]
    [InlineData("OCC26387-Paraboloid", 0.2)]
    [InlineData("bug25044_face55", 0.01)]
    [InlineData("bug25044_face55", 0.05)]
    [InlineData("bug25044_face55", 0.2)]
    [InlineData("bug26264_shroud", 0.01)]
    [InlineData("bug26264_shroud", 0.05)]
    [InlineData("bug26264_shroud", 0.2)]
    public void The_reviewers_centres_meet_a_large_tolerance(string file, double tolerance)
    {
        Shape shape = Issue(file);
        MassProperties fine = shape.Measure(Dimension.Volume, At(1e-9)).Value;
        double area = shape.Measure(Dimension.Area, At(1e-9)).Value.Mass;
        Result<MassProperties> measured = shape.Measure(Dimension.Volume, At(tolerance));
        // Said from 0.01 up: warned, or refused where a face can't be confirmed at all (bug25044_face55 at 0.005 and 0.01);
        // below it not warned
        Assert.True(tolerance >= 0.01 ? Warned(measured) || !measured.IsSuccess : !Warned(measured));
        if (!measured.TryGetValue(out MassProperties? m) || measured.Diagnostics.Any(d => d.Code.ToString().StartsWith("measurement.", StringComparison.Ordinal)))
        {
            return;
        }

        double scale = fine.CenterOfMass.DistanceTo(new Point3D(0, 0, 0)) + Math.Sqrt(Math.Abs(area));
        double centre = m.CenterOfMass.DistanceTo(fine.CenterOfMass) / scale;
        Assert.True(centre <= tolerance, $"{file}'s centre at {tolerance:G}: {centre:G3} out, silently");
        MeetsOrSays(file, shape, Dimension.Volume, tolerance);
    }

    [Fact]
    public void Every_kind_of_face_meets_every_tolerance_from_1e_3_to_1_or_says_it_cannot()
    {
        double[] tolerances = [1e-3, 2e-3, 5e-3, 0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 0.9, 1.0];
        foreach ((string name, Shape shape) in Kinds())
        {
            foreach (Dimension dimension in new[] { Dimension.Volume, Dimension.Area })
            {
                if (dimension == Dimension.Volume && shape.AllSolids().Length == 0)
                {
                    continue;
                }

                foreach (double tolerance in tolerances)
                {
                    MeetsOrSays(name, shape, dimension, tolerance);
                }
            }
        }
    }

    [Fact]
    public void Only_the_zero_weight_face_has_no_known_box()
    {
        // Every other kind is bounded, so its centre is judged against its box's diagonal; the zero-weight face's surface is
        // continued past its knots through the zero of its weight, where no finite box is known (decision 3036)
        string[] unknown = Kinds().Where(k => k.Shape.CheckedBounds().Kind == ShapeBoxKind.Unknown).Select(k => k.Name).ToArray();
        Assert.Equal(["face whose weight passes through nought"], unknown);
    }
}
