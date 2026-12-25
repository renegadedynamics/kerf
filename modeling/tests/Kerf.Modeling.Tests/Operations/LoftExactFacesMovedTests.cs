// A loft's exact cones and cylinders under what is done to them next (lane LCN, issue 226; decisions 86401, 86402): their
// faces moved, hollowed with a branch and a bore, thickened, filleted, and through STEP, against closed forms and the same
// solid made from the primitives. And the offset itself given faces whose seams are segments in their parameters, not lines.
using Kerf.Construction;
using Kerf.Measurement;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftExactFacesMovedTests
{
    private static Sketch Disc(double r, double z) => new Sketch(new Circle(r)).Moved(Placement.Translation(0, 0, z));

    private static double Frustum(double r, double s, double h) => Math.PI * h / 3 * (r * r + r * s + s * s);

    private static Part Made(Result<Part> result)
    {
        Assert.True(result.IsSuccess, result.Error?.Message);
        Assert.True(result.Value.IsValid);
        return result.Value;
    }

    private static Part Lofted(bool straight, params (double R, double Z)[] sections)
    {
        var made = Loft(sections.Select(s => Disc(s.R, s.Z)), new ModelLoftOptions { Interpolation = straight ? LoftInterpolation.Straight : LoftInterpolation.Smooth });
        Assert.True(made.IsSuccess, made.Error?.Message);
        return made.Value.Part;
    }

    private static Face Top(Part p) => p.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z)!;

    private static Face Foot(Part p) => p.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MinBy(f => f.Center().Z)!;

    private static Face Side(Part p) => p.Faces().Where(f => f.GeometryKind != GeometryKind.Plane).MaxBy(f => f.Area)!;

    private static Part Branched(Part p) =>
        Made(p.Add((Part)(Placement.Translation(15, 0, 30) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * new Cylinder(6, 30))));

    private static Part Bored(Part p) => Made(p.Subtract((Part)(Placement.Translation(0, 0, 30) * new Cylinder(1.2, 80))));

    private static void Near(double wanted, double got) => Assert.True(Math.Abs(got - wanted) <= 1e-9 * wanted, $"{got:R} for {wanted:R}");

    // The faces moved by their closed forms: the top up or down along the side's own slope, the foot down, the side out square to itself
    private static void MovesRight(Part p, double r, double s, double h)
    {
        double slope = (s - r) / h, out1 = Math.Sqrt(1 + slope * slope);
        Near(Frustum(r, s, h), p.Volume);
        Near(Frustum(r, s + slope, h + 1), Made(OffsetFaces(p, [Top(p)], 1)).Volume);
        Near(Frustum(r, s - slope, h - 1), Made(OffsetFaces(p, [Top(p)], -1)).Volume);
        Near(Frustum(r - slope, s, h + 1), Made(OffsetFaces(p, [Foot(p)], 1)).Volume);
        Near(Frustum(r + 0.5 * out1, s + 0.5 * out1, h), Made(OffsetFaces(p, [Side(p)], 0.5)).Volume);
        Near(Frustum(r - 0.5 * out1, s - 0.5 * out1, h), Made(OffsetFaces(p, [Side(p)], -0.5)).Volume);
    }

    [Theory]
    [InlineData(18, 14, false)]
    [InlineData(14, 18, false)]
    [InlineData(14, 14, false)]
    [InlineData(18, 14, true)]
    [InlineData(14, 14, true)]
    public void A_loft_of_two_circles_has_its_faces_moved(double r, double s, bool straight) => MovesRight(Lofted(straight, (r, 0), (s, 60)), r, s, 60);

    [Fact]
    public void A_loft_of_three_circles_on_one_cone_has_its_faces_moved() => MovesRight(Lofted(false, (18, 0), (16, 30), (14, 60)), 18, 14, 60);

    [Fact]
    public void A_lofted_cone_far_from_the_origin_and_turned_has_its_faces_moved()
    {
        var p = (Part)(Placement.Translation(700, -300, 200) * Placement.Rotation(Angle.FromDegrees(20), Angle.FromDegrees(35), Angle.FromDegrees(50)) * Lofted(false, (18, 0), (14, 60)));
        double lean = Math.Sqrt(1 + 1 / 225.0);
        Near(Frustum(18 + 0.5 * lean, 14 + 0.5 * lean, 60), Made(OffsetFaces(p, [Side(p)], 0.5)).Volume);
        Near(Frustum(18, 14 - 1 / 15.0, 61), Made(OffsetFaces(p, [p.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MinBy(f => f.Area)!], 1)).Volume);
    }

    [Theory]
    [InlineData(18, 14)]
    [InlineData(14, 14)]
    public void A_lofted_post_does_what_the_primitive_does(double r, double s)
    {
        var loft = Lofted(false, (r, 0), (s, 60));
        var own = (Part)(Placement.Translation(0, 0, 30) * (r == s ? new Cylinder(r, 60) : (BasePartObject)new Cone(r, s, 60)));
        Part[] both = [loft, own];

        void Same(Func<Part, Result<Part>> op)
        {
            var (a, b) = (Made(op(both[0])), Made(op(both[1])));
            Near(b.Volume, a.Volume);
            Assert.Equal(b.Faces().Count, a.Faces().Count);
        }

        Same(p => { var q = Branched(p); return Offset(q, -1.5, new ModelOffsetOptions { Openings = [Foot(q)] }); });
        Same(p => { var q = Bored(p); return Offset(q, -1.5, new ModelOffsetOptions { Openings = [Top(q)] }); });
        Same(p => { var q = Bored(p); return OffsetFaces(q, [Top(q)], 1); });
        Same(p => Offset(p, 1, new ModelOffsetOptions { Join = JoinKind.Intersection }));
        Same(p => Thicken(Side(p), 1));
        Same(p => Fillet(p, Top(p).Edges(), 1.5));
        Same(p => Chamfer(p, Top(p).Edges(), 1.5));
        Same(p => Draft(p, Side(p), Frame3D.XY, Angle.FromDegrees(2)));
    }

    [Fact]
    public void The_issues_own_post_is_hollowed_with_its_branch()
    {
        // Issue 226's figure, 0.12.1's and the cone primitive's
        var p = Branched(Lofted(false, (18, 0), (14, 60)));
        Assert.Equal(10087.485, Made(Offset(p, -1.5, new ModelOffsetOptions { Openings = [Foot(p)] })).Volume, 0.001);
    }

    [Fact]
    public void A_lofted_cone_written_to_step_and_read_back_has_its_faces_moved()
    {
        using var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportStep(Lofted(false, (18, 0), (14, 60)), stream).IsSuccess);
        stream.Position = 0;
        var read = Importers.ImportStep(stream);
        Assert.True(read.IsSuccess, read.Error?.Message);
        MovesRight(new Part(read.Value.Shape), 18, 14, 60);
    }

    // The kernel's own ruled loft, whose seams were Beziers over [0, 1] (decision 86403)
    [Theory]
    [InlineData(18, 14)]
    [InlineData(14, 14)]
    public void The_kernels_ruled_loft_of_two_circles_has_its_faces_moved(double r, double s)
    {
        var p = new Part(Sweeps.Loft([Disc(r, 0).Wires()[0], Disc(s, 60).Wires()[0]], new LoftOptions { MakeSolid = true, Ruled = true }).Value.Shape);
        MovesRight(p, r, s, 60);
        Assert.True(Draft(p, Side(p), Frame3D.XY, Angle.FromDegrees(2)).IsSuccess);
    }

    // Flat sides and cones together, their edges shared: against the tapered extrusion of the same section
    [Fact]
    public void The_kernels_ruled_loft_of_rounded_rectangles_does_what_the_extrusion_does()
    {
        Sketch Rounded(double w, double c, double z) => new Sketch(new RectangleRounded(w, w, c)).Moved(Placement.Translation(0, 0, z));
        var loft = new Part(Sweeps.Loft([Rounded(36, 8, 0).Wires()[0], Rounded(28, 4, 60).Wires()[0]], new LoftOptions { MakeSolid = true, Ruled = true }).Value.Shape);
        var own = Made(Extrude(Rounded(36, 8, 0), 60, new ModelExtrudeOptions { Taper = Angle.FromRadians(Math.Atan(4 / 60.0)) }));
        foreach (var op in new Func<Part, Result<Part>>[]
                 {
                     p => OffsetFaces(p, [Top(p)], 1), p => OffsetFaces(p, [Foot(p)], 1), p => Offset(p, 1, new ModelOffsetOptions { Join = JoinKind.Intersection }),
                     p => Offset(p, 1.5, new ModelOffsetOptions { Openings = [Top(p)] }),
                 })
        {
            var (a, b) = (Made(op(loft)), Made(op(own)));
            Near(b.Volume, a.Volume);
            Assert.Equal(b.Faces().Count, a.Faces().Count);
        }
    }

    // As a face's seam is where a file, or an older loft, wrote it: a B-spline of degree 1 as long as the seam in the cone's parameters
    [Theory]
    [InlineData(18, 14, 0)]
    [InlineData(14, 14, 0)]
    [InlineData(18, 14, 5)]
    public void A_seam_that_is_a_segment_in_its_faces_parameters_is_carried_on(double r, double s, double start)
    {
        double slope = (s - r) / 60, length = 60 * Math.Sqrt(1 + slope * slope);
        Surface surface = r == s ? new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r)
            : new ConicalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), Angle.FromRadians(Math.Atan(slope)), r);
        var (from, to) = (Vertex.VertexAt(new Point3D(r, 0, 0)), Vertex.VertexAt(new Point3D(s, 0, 60)));
        var range = new Interval(start, start + length);
        Curve2D Segment(double u) => new BSplineCurve2D([new Point2D(u, 0), new Point2D(u, length)], [range.Minimum, range.Maximum], [2, 2], 1);
        var along = new Direction3D((s - r) / length, 0, 60 / length);
        var line = new LineCurve3D(from.Point - new Vector3D(along) * start, along);
        var seam = Edge.FromCurves(line, range, from, to, [(Segment(2 * Math.PI), surface), (Segment(0), surface)], 1e-7).Value;
        Edge Ring(Vertex at, double radius, double z, double v) =>
            Edge.FromCurves(new CircleCurve3D(new Frame3D(new Point3D(0, 0, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), radius), new Interval(0, 2 * Math.PI), at, at,
                            [(new LineCurve2D(new Point2D(0, v), new Direction2D(1, 0)), surface)], 1e-7).Value;
        var (foot, top) = (Ring(from, r, 0, 0), Ring(to, s, 60, length));
        var side = Face.FromSurface(surface, boundary: Wire.FromEdges([foot, seam, top.Reversed(), seam.Reversed()]).Value).Value;
        var lids = new[] { (foot, 0.0), (top, 60.0) }.Select(l => Face.FromSurface(new PlaneSurface(new Point3D(0, 0, l.Item2), new Direction3D(0, 0, 1)), boundary: Wire.FromEdges([l.Item1]).Value).Value).ToArray();
        var solid = Solid.FromShells([Shell.Create([side, lids[0].Reversed(), lids[1]])], checkResult: true);
        Assert.True(solid.IsSuccess, solid.Error?.Message);
        MovesRight(new Part([solid.Value]), r, s, 60);
    }
}
