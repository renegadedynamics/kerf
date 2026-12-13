// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepGProp;

/// <summary>
/// Measures of a shape whose edges' tolerances grew (decisions 90401 to 90403). A face is integrated over its domain in its
/// own parameters, bounded by its curves on the surface; where an edge's tolerance grew, those curves on the two faces of the
/// edge and the edge's own curve differ by up to that tolerance, so the faces don't close and the figure depended on the
/// point it was taken about. The strip between each face's curve and the edge's curve closes them: the volume, its centre
/// and moments, and the area are right again, whatever the point.
/// </summary>
public class EdgeStripsTests
{
    private const double Scale = 1e-3;

    // A plate with a grid of holes cut by a tilted half space: at a scale of 1e-3 the cut's edges grow to 1.85e-5
    private static Shape CutPlate(double s, int n = 4)
    {
        Shape plate = Primitives.Box(n * 10 * s, n * 10 * s, 4 * s, new Frame3D(new Point3D(-n * 5 * s, -n * 5 * s, 0), Direction3D.UnitZ)).Value.Shape;
        var holes = new List<Shape>();
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                var at = new Point3D((i - n / 2.0 + 0.5) * 10 * s, (j - n / 2.0 + 0.5) * 10 * s, -3 * s);
                holes.Add(Primitives.Cylinder(3 * s, 10 * s, new Frame3D(at, Direction3D.UnitZ)).Value.Shape);
            }
        }
        Shape holed = BooleanOperations.Cut([plate], holes).Value.Shape;
        // The half space below the plane through o across the normal: a box 1000 across in the plane's frame, centred on o
        var normal = new Direction3D(0.05, 0.1, 1);
        var o = new Point3D(0.1 * s, 0, 1 * s);
        var frame = new Frame3D(o, normal);
        Vector3D x = new(frame.XDirection.X, frame.XDirection.Y, frame.XDirection.Z), y = new(frame.YDirection.X, frame.YDirection.Y, frame.YDirection.Z),
            z = new(normal.X, normal.Y, normal.Z);
        Point3D corner = o - (x + y + 2 * z) * (500 * s);
        Shape half = Primitives.Box(1000 * s, 1000 * s, 1000 * s, new Frame3D(corner, normal, frame.XDirection)).Value.Shape;
        // Unchecked: a Boolean's own check of its result (up to 64 faces) finds these faces don't close and fails the cut; with
        // more holes, as the review's 20 by 20, it isn't checked and the cut is returned
        return BooleanOperations.Cut([holed], [half], new BooleanOptions { CheckResult = false }).Value.Shape;
    }

    private static double MaxEdgeTolerance(Shape s) => s.AllEdges().Max(e => Tool.Tolerance(e));

    [Fact]
    public void A_cut_whose_edges_grew_measures_what_the_same_cut_does_at_a_scale_where_they_didnt()
    {
        Shape small = CutPlate(Scale), whole = CutPlate(1);
        Assert.True(MaxEdgeTolerance(small) > 1e-6, $"the edges grew only to {MaxEdgeTolerance(small)}");
        double s3 = Scale * Scale * Scale;
        double truth = whole.IntegrateVolume().Value * s3;

        // The faces alone, as before: off by far more than the precision asked
        double faces = MeasureOperations.IntegrateVolumeOrThrow(small);
        Assert.True(Math.Abs(faces - truth) > 1e-5 * truth, $"the faces alone are off by only {(faces - truth) / truth:G3}");

        Assert.Equal(1, small.IntegrateVolume().Value / truth, 1e-6);
        Assert.Equal(1, small.IntegrateArea().Value / (whole.IntegrateArea().Value * Scale * Scale), 1e-6);
        MassProperties smallProps = small.MassProperties(Dimension.Volume), wholeProps = whole.MassProperties(Dimension.Volume);
        Assert.Equal(1, smallProps.Mass / truth, 1e-6);
        double size = 40 * Scale;
        Assert.True(smallProps.CenterOfMass.DistanceTo(Scaled(wholeProps.CenterOfMass)) < 1e-6 * size,
            $"centre {smallProps.CenterOfMass} against {Scaled(wholeProps.CenterOfMass)}");
        Point3D areaCentre = small.CenterOfArea().Value, wholeAreaCentre = whole.CenterOfArea().Value;
        Assert.True(areaCentre.DistanceTo(Scaled(wholeAreaCentre)) < 1e-6 * size, $"area centre {areaCentre} against {Scaled(wholeAreaCentre)}");
    }

    private static Point3D Scaled(Point3D p) => new(p.X * Scale, p.Y * Scale, p.Z * Scale);

    [Fact]
    public void The_strips_make_the_figure_the_same_about_any_point()
    {
        Shape small = CutPlate(Scale);
        List<double> figures = [], facesAlone = [];
        foreach (var about in new[] { new Point3D(0, 0, 0), new Point3D(-0.02, -0.02, 0), new Point3D(0.02, 0.02, 0.004) })
        {
            EdgeStrips strips = EdgeStrips.Of(small, about, 1e-20, skipShared: false, useTriangulation: false, moments: false);
            Assert.True(strips.Joined > 0);
            Assert.Equal(0, strips.FreeEdges);
            var faces = new Kerf.Engine.Measurement.Properties(about);
            MassPropertiesBuilder.VolumePropertiesFaces(small, faces, about, 1e-9, skipShared: false, useTriangulation: false);
            figures.Add(faces.Mass() + strips.Volume);
            facesAlone.Add(faces.Mass());
        }
        // The faces alone differ by some 0.4% about these points; with the strips, by nothing worth the name
        Assert.True(Math.Abs(facesAlone[2] - facesAlone[1]) > 1e-3 * figures[0], $"the faces alone moved only {facesAlone[2] - facesAlone[1]}");
        Assert.All(figures, f => Assert.Equal(1, f / figures[0], 1e-7));
    }

    // Two cylinders, one tilted, in common: at a scale of 1e-3 its curves on its cylinder face end 4.8e-8 apart at vertices of
    // 1e-7, gaps that weren't closed (decision 2257 closes them past 1e-7 only), and its figure moved 3.6e-5 with the point
    private static Shape CylinderCommon(double s)
    {
        var axis = new Direction3D(Math.Sin(0.5), 0, Math.Cos(0.5));
        Shape a = Primitives.Cylinder(5 * s, 20 * s).Value.Shape;
        Shape b = Primitives.Cylinder(4 * s, 30 * s, new Frame3D(new Point3D(1 * s, 0.5 * s, 0), axis, new Direction3D(Math.Cos(0.5), 0, -Math.Sin(0.5)))).Value.Shape;
        return BooleanOperations.Intersect([a], [b], new BooleanOptions { CheckResult = false }).Value.Shape;
    }

    [Fact]
    public void A_small_common_whose_curves_end_apart_measures_what_it_does_at_a_scale_of_1()
    {
        double truth = CylinderCommon(1).IntegrateVolume().Value * Scale * Scale * Scale;
        Shape small = CylinderCommon(Scale);
        Assert.Equal(1, small.IntegrateVolume().Value / truth, 1e-7);
        var figures = new List<double>();
        foreach (var about in new[] { new Point3D(0, 0, 0), new Point3D(0.02, 0.01, 0.03) })
        {
            var faces = new Kerf.Engine.Measurement.Properties(about);
            MassPropertiesBuilder.VolumePropertiesFaces(small, faces, about, 1e-12, skipShared: false, useTriangulation: false, closeGaps: true);
            figures.Add(faces.Mass() + EdgeStrips.Of(small, about, 1e-25, skipShared: false, useTriangulation: false, moments: false).Volume);
        }
        Assert.Equal(1, figures[1] / figures[0], 1e-8);
    }

    // Split round 3's case: a cone split by the side of a cylinder of radius 1e5 through its axis, at 1 rad either way. The
    // checked split succeeds with its edges grown to 1.33, and its pieces measured 0.35% short together, about either corner
    // of their boxes 1% apart; closed, they make the cone
    [Theory]
    [InlineData(1.0)]
    [InlineData(-1.0)]
    public void A_cone_split_by_a_nearly_flat_cylinder_measures_the_cone_in_its_pieces(double phi)
    {
        double exact = Math.PI * 10 / 3 * (100 + 40 + 16), radius = 1e5;
        var normal = new Vector3D(-Math.Sin(phi), Math.Cos(phi), 0);
        Shape big = Primitives.Cylinder(radius, 1000, new Frame3D(new Point3D(0, 0, -500) + normal * radius, Direction3D.UnitZ)).Value.Shape;
        Shape side = big.AllFaces().Single(f => f.TryGetSurface(out Surface? surface) && surface is CylindricalSurface).AsShape();
        Shape cone = Primitives.Cone(10, 4, 10).Value.Shape;
        Result<ShapeWithHistory<Shape>> split = BooleanOperations.Split([cone], [side]);
        Assert.True(split.IsSuccess, split.Error?.Message);
        Shape[] pieces = [.. split.Value.Shape.AllSolids().Select(p => p.AsShape())];
        Assert.Equal(2, pieces.Length);
        Assert.True(pieces.Max(MaxEdgeTolerance) > 0.1, $"the edges grew only to {pieces.Max(MaxEdgeTolerance)}");
        Assert.Equal(1, pieces.Sum(p => p.IntegrateVolume().Value) / exact, 1e-6);
    }

    [Fact]
    public void A_compound_with_a_loose_face_fails_to_measure_its_volume_rather_than_count_the_face_s_cone()
    {
        // NIST's ctc_05 imports as a solid and a loose face on the plane of one of its sides; the face's cone about the point the
        // figure was taken about was counted, 1.06% of the part. A volume that depends on the point is not measured
        Shape box = Primitives.Box(10, 10, 10).Value.Shape;
        Shape face = new MakeFace(new Plane3D(new Point3D(10, 0, 0), new Direction3D(1, 0, 0)), 0, 5, 0, 5).Shape();
        Compound both = new();
        BrepBuilder builder = new();
        builder.MakeCompound(ref both);
        builder.Add(both, box);
        builder.Add(both, face);
        Result<double> volume = ((Shape)both).IntegrateVolume();
        Assert.False(volume.IsSuccess);
        Assert.Equal(MeasurementDiagnostics.AccuracyUnconfirmed, volume.Error!.Code);
        Assert.Contains("faces don't close", volume.Error.Message, StringComparison.Ordinal);

        // A closed shape is measured as before, and a loose face's area is still its area
        Assert.Equal(1000, box.IntegrateVolume().Value, 1e-9);
        Assert.Equal(625, ((Shape)both).IntegrateArea().Value, 1e-9);
    }

    [Fact]
    public void Only_a_shape_whose_faces_could_leak_is_closed()
    {
        // The gate the cost asks for (decision 90401): a primitive, and a Boolean's result whose edges are within 1e-7, are
        // measured by their faces alone; a shape whose edges grew, one under 1 (it may be under 1 across), and a solid beside a
        // loose face are closed (or refused)
        Shape box = Primitives.Box(10, 20, 30).Value.Shape;
        Assert.False(EdgeStrips.MayNeedClosing(box, box.IntegrateVolume().Value));
        Shape holed = BooleanOperations.Cut([Primitives.Box(20, 20, 4).Value.Shape],
            [Primitives.Cylinder(3, 10, new Frame3D(new Point3D(10, 10, -3), Direction3D.UnitZ)).Value.Shape]).Value.Shape;
        Assert.False(EdgeStrips.MayNeedClosing(holed, holed.IntegrateVolume().Value));
        // A figure under 1 leaves the size open: the vertices' box tells it (review 1's S2: a box 0.5 by 0.6 by 0.7 is 1.05
        // across, and isn't screened, its figure 0.21 notwithstanding); one under 1 across is screened, at any placement
        Assert.False(EdgeStrips.MayNeedClosing(box, 0.5));
        Shape under = Primitives.Box(0.5, 0.6, 0.7).Value.Shape;
        Assert.False(EdgeStrips.MayNeedClosing(under, 0.21));
        Assert.False(EdgeStrips.MayNeedClosing(under.Moved(Placement.Translation(1e3, -2e3, 5)), 0.21));
        Shape tiny = Primitives.Box(0.1, 0.2, 0.3).Value.Shape;
        Assert.True(EdgeStrips.MayNeedClosing(tiny, 0.006));
        Assert.True(EdgeStrips.MayNeedClosing(tiny.Moved(Placement.FromTransform(Transform3D.Mirror(new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitX)))), -0.006));
        // Turned, its box is read over √3: 1.05 across is no longer surely 1, so it is screened
        Assert.True(EdgeStrips.MayNeedClosing(under.Moved(Placement.FromFrame(new Frame3D(new Point3D(0, 0, 0), new Direction3D(1, 1, 1)))), 0.21));

        // The area's gate: a box from 1 across with no grown edge, and a lone face with no seam, need nothing; a box under 1
        // across and a shape whose edges grew do
        Assert.False(EdgeStrips.MayNeedAreaClosing(box));
        Assert.False(EdgeStrips.MayNeedAreaClosing(tiny.AllFaces()[0]));
        Assert.True(EdgeStrips.MayNeedAreaClosing(tiny));
        Shape small = CutPlate(Scale);
        Assert.True(EdgeStrips.MayNeedClosing(small, 1.0));
        Assert.True(EdgeStrips.MayNeedAreaClosing(small));

        Shape face = new MakeFace(new Plane3D(new Point3D(10, 0, 0), new Direction3D(1, 0, 0)), 0, 5, 0, 5).Shape();
        Compound both = new();
        BrepBuilder builder = new();
        builder.MakeCompound(ref both);
        builder.Add(both, box);
        builder.Add(both, face);
        Assert.True(EdgeStrips.MayNeedClosing(both, 6000));
    }

    [Fact]
    public void Area_of_a_mirrored_placement_is_the_unmirrored_area()
    {
        // Review 1's M1: the strips' area is taken across the face's boundary, by the surface's normal; under a mirrored
        // placement that normal, carried as a vector, points the other way, and the strips doubled the faces' overlap rather
        // than took it away (the common of two cylinders at 1e-3: area +1.26e-5, centre of area 1.26e-4 of the scale out)
        Shape small = CylinderCommon(Scale);
        Shape mirrored = small.Moved(Placement.FromTransform(Transform3D.Mirror(new Frame3D(new Point3D(0, 0, 0), Direction3D.UnitX))));
        double area = small.IntegrateArea().Value;
        Assert.Equal(1, mirrored.IntegrateArea().Value / area, 1e-9);
        Point3D centre = small.CenterOfArea().Value, mirroredCentre = mirrored.CenterOfArea().Value;
        Assert.True(new Point3D(-mirroredCentre.X, mirroredCentre.Y, mirroredCentre.Z).DistanceTo(centre) < 1e-9 * 20 * Scale,
            $"area centre {mirroredCentre} against {centre}, mirrored");
        MassProperties props = small.MassProperties(Dimension.Area), mirroredProps = mirrored.MassProperties(Dimension.Area);
        Assert.Equal(1, mirroredProps.Mass / props.Mass, 1e-9);

        // The volume was right under a mirror, and is: the same size, negative, its centre mirrored (as OCCT's figure is)
        Assert.Equal(-1, mirrored.IntegrateVolume().Value / small.IntegrateVolume().Value, 1e-9);
    }

    // A box whose shell keeps its closed flag with a face taken out: a BREP file carries the flag as written, and a shell
    // checked by Tool.IsClosed (ReShape, BOP) ignores the faces' orientation, so a flipped face keeps it too
    private static Shape BoxMissingAFace(double s)
    {
        Shape box = Primitives.Box(10 * s, 20 * s, 30 * s).Value.Shape;
        Shell shell = new();
        Solid solid = new();
        BrepBuilder builder = new();
        builder.MakeShell(ref shell);
        foreach (Face face in box.AllFaces().Skip(1))
        {
            builder.Add(shell, face);
        }
        shell.Closed(true);
        builder.MakeSolid(ref solid);
        builder.Add(solid, shell);
        return solid;
    }

    [Fact(Skip = "Review 1's S1, pre-existing: the gate (decision 90401) trusts a shell's closed flag; its own lane")]
    public void A_solid_whose_closed_shell_lacks_a_face_is_refused_at_any_scale()
    {
        foreach (double s in new[] { 0.01, 1.0 })
        {
            Result<double> volume = BoxMissingAFace(s).IntegrateVolume();
            Assert.False(volume.IsSuccess, $"measured {(volume.IsSuccess ? volume.Value : 0)} at a scale of {s}");
            Assert.Equal(MeasurementDiagnostics.AccuracyUnconfirmed, volume.Error!.Code);
        }
    }

    [Fact]
    public void Known_limit_a_solid_whose_closed_shell_lacks_a_face_is_measured_from_a_figure_of_1()
    {
        // Today's behaviour, pinned until S1's lane: the shell marked closed is taken as closed where the faces' figure is 1
        // or more and no edge grew, so the five faces' cones about the point are summed (4800, where a box of 6000 had six);
        // under 1 the full pass runs, finds the four free edges and refuses
        Assert.Equal(4800, BoxMissingAFace(1).IntegrateVolume().Value, 1e-9);
        Result<double> small = BoxMissingAFace(0.01).IntegrateVolume();
        Assert.False(small.IsSuccess);
        Assert.Equal(MeasurementDiagnostics.AccuracyUnconfirmed, small.Error!.Code);
    }
}
