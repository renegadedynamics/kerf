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

    // The issue's other figure: a bore of 1.2 through a post 20 to 15.5 over 85, hollowed by 0.5 with its top open
    [Fact]
    public void The_issues_own_post_is_hollowed_with_its_bore()
    {
        var own = (Part)(Placement.Translation(0, 0, 42.5) * new Cone(20, 15.5, 85));
        foreach (var post in new[] { Lofted(false, (20, 0), (15.5, 85)), own })
        {
            var p = Made(post.Subtract((Part)(Placement.Translation(0, 0, 42.5) * new Cylinder(1.2, 200))));
            Assert.Equal(5658.673, Made(Offset(p, -0.5, new ModelOffsetOptions { Openings = [Top(p)] })).Volume, 0.001);
        }
    }

    // Cones on one axis that meet at a slight angle (decision 86404): made by every maker, hollowed with the top open, against the
    // hollow's own profile. The kernel took them as tangent, within 0.1 radians, and made no join between their offsets
    [Theory]
    [InlineData(1, 12, 10, 9)]
    [InlineData(1, 10, 12, 11)]
    [InlineData(0.25, 10.9, 10.3, 9.8)]
    [InlineData(0.88, 9.6, 10.6, 10.6)]
    [InlineData(1, 12, 11, 10.0002)]
    [InlineData(1, 12, 11, 9.9998)]
    [InlineData(2, 12, 11, 10.002)]
    public void Cones_that_meet_at_a_slight_angle_are_hollowed(double wall, double a, double b, double c)
    {
        (double R, double Z)[] q = [(a, 0), (b, 20), (c, 40)];
        var outline = new Polyline([new Point3D(0, 0, 0), .. q.Select(p => new Point3D(p.R, 0, p.Z)), new Point3D(0, 0, 40)], close: true);
        Part[] made =
        [
            Lofted(true, q),
            new Part(Sweeps.Loft(q.Select(p => (Shape)Disc(p.R, p.Z).Wires()[0]).ToArray(), new LoftOptions { MakeSolid = true, Ruled = true }).Value.Shape),
            Made(Revolve(FillOutline(outline).Value, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), Angle.FromDegrees(360))),
        ];
        double wanted = Frustum(a, b, 20) + Frustum(b, c, 20) - Cavity(q, wall);
        foreach (var p in made)
        {
            var result = Offset(p, -wall, new ModelOffsetOptions { Openings = [Top(p)] });
            Assert.Equal(wanted, Made(result).Volume, 1e-7 * wanted);
            Assert.DoesNotContain(result.Diagnostics, d => d.Code.Value == "offset.tolerance-grown");
        }
    }

    // One frustum on another, 10 high each, their sides leaning by the slopes given
    private static Part Pot(double a, double b, double c)
    {
        var up = new Alignment(Align.Center, Align.Center, Align.Minimum);
        Part Piece(double r, double s, double z) => (Part)(Placement.Translation(0, 0, z) * (r == s ? (Part)new Cylinder(r, 10, align: up) : new Cone(r, s, 10, align: up)));
        return Made(Piece(a, b, 0).Add(Piece(b, c, 10)));
    }

    // Issue 249: a pot whose sides bend by under 0.1 radians, hollowed by 1. Its inner edge had a tolerance of the wall times the bend
    // (0.105 at 0.1 then 0) and lay 0.05 from where the inner walls cross; straight then widening was refused with the default join
    [Theory]
    [InlineData(0.05, 0, JoinKind.Arc)]
    [InlineData(0.05, 0, JoinKind.Intersection)]
    [InlineData(0.1, 0, JoinKind.Arc)]
    [InlineData(0.1, 0, JoinKind.Intersection)]
    [InlineData(0.2, 0.1, JoinKind.Arc)]
    [InlineData(0.2, 0.1, JoinKind.Intersection)]
    [InlineData(0, 0.05, JoinKind.Arc)]
    [InlineData(0, 0.05, JoinKind.Intersection)]
    [InlineData(0, 0.09, JoinKind.Arc)]
    [InlineData(0, 0.09, JoinKind.Intersection)]
    public void A_pot_that_bends_slightly_has_its_inner_edge_where_its_walls_cross(double first, double second, JoinKind join)
    {
        double a = 15, b = a + 10 * first, c = b + 10 * second, l1 = Math.Sqrt(1 + first * first), l2 = Math.Sqrt(1 + second * second);
        var p = Pot(a, b, c);
        var pot = Made(Hollow(p, -1, new ModelOffsetOptions { Join = join, Openings = [Top(p)] }));
        // The walls' crossing; or, where the outline is dented and the join is an arc, the two ends of the arc about the outer edge
        double low = a - l1, crossing = 10 + (l2 - l1) / (second - first), radius = low + first * crossing, cavity;
        List<(double R, double Z)> wanted;
        if (join == JoinKind.Arc && second > first)
        {
            cavity = Cavity([(a, 0), (b, 10), (c, 20)], 1);
            wanted = [(b - 1 / l1, 10 + first / l1), (b - 1 / l2, 10 + second / l2)];
        }
        else
        {
            cavity = Frustum(low + first, radius, crossing - 1) + Frustum(radius, c - l2, 20 - crossing);
            wanted = [(radius, crossing)];
        }
        Assert.Equal(Frustum(a, b, 10) + Frustum(b, c, 10) - cavity, pot.Volume, 1e-7 * p.Volume);
        // (Closed circles: the arc's own seam is an open one)
        var inner = pot.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && e.StartPoint().DistanceTo(e.EndPoint()) < 1e-9).Select(e => (Edge: e, At: e.StartPoint()))
            .Select(e => (e.Edge, R: Math.Sqrt(e.At.X * e.At.X + e.At.Y * e.At.Y), e.At.Z)).Where(e => e.Z is > 2 and < 18 && e.R < b - 0.5).OrderBy(e => e.Z).ToList();
        Assert.Equal(wanted.Count, inner.Count);
        foreach (var (edge, at) in inner.Zip(wanted))
        {
            Assert.Equal(at.R, edge.R, 1e-6);
            Assert.Equal(at.Z, edge.Z, 1e-6);
        }
        Assert.All(pot.Edges(), e => Assert.InRange(e.Tolerance, 0, 1e-6));
    }

    // Issue 246: the inner wall of such a pot, whose edge lay off it, was meshed too coarsely; now it is within the deflection
    [Theory]
    [InlineData(0.01)]
    [InlineData(0.003)]
    public void A_pot_that_bends_slightly_has_its_inner_wall_meshed_within_the_deflection(double deflection)
    {
        var p = Pot(10, 12, 13);
        var pot = Made(Hollow(p, -1, new ModelOffsetOptions { Openings = [Top(p)] }));
        double l1 = Math.Sqrt(1.04), l2 = Math.Sqrt(1.01), crossing = 10 + (l2 - l1) / (0.1 - 0.2), most = 0;
        var mesh = Kerf.Meshing.Mesher.Mesh((Shape)pot, new Kerf.Meshing.MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(0.3) }).Value;
        var seen = 0;
        foreach (var face in mesh.Faces)
        {
            var at = face.NodePositions.ToArray();
            var corners = face.Triangles.ToArray();
            for (var i = 0; i < corners.Length; i += 3)
                for (var k = 0; k < 3; k++)
                {
                    int m = 3 * corners[i + k], n = 3 * corners[i + (k + 1) % 3];
                    double x = (at[m] + at[n]) / 2, y = (at[m + 1] + at[n + 1]) / 2, z = (at[m + 2] + at[n + 2]) / 2, r = Math.Sqrt(x * x + y * y);
                    // The middles of the triangles' sides on the inner wall, clear of its floor, its rim and the bend
                    if (z is < 1.01 or > 19.99 || Math.Abs(z - crossing) < 0.2)
                        continue;
                    var off = Math.Abs(r - (z < crossing ? 10 - l1 + 0.2 * z : 12 - l2 + 0.1 * (z - 10)));
                    if (off < 0.5)
                        (most, seen) = (Math.Max(most, off), seen + 1);
                }
        }
        Assert.True(seen > 100, $"{seen} places");
        Assert.InRange(most, 0, deflection);
    }

    // What a hollow of two cones takes out, its floor a wall up and its top open: each side's line moved in square to itself, met by the
    // other's where the outline juts out and joined by an arc about the edge where it is dented
    private static double Cavity((double R, double Z)[] q, double t)
    {
        double k1 = (q[1].R - q[0].R) / (q[1].Z - q[0].Z), k2 = (q[2].R - q[1].R) / (q[2].Z - q[1].Z);
        double l1 = Math.Sqrt(1 + k1 * k1), l2 = Math.Sqrt(1 + k2 * k2), rm = q[1].R, zm = q[1].Z;
        double First(double z) => rm + k1 * (z - zm) - t * l1;
        double Second(double z) => rm + k2 * (z - zm) - t * l2;
        if (k2 <= k1)
        {
            double at = zm + (k1 == k2 ? 0 : t * (l2 - l1) / (k2 - k1));
            return Frustum(First(t), First(at), at - t) + Frustum(Second(at), Second(q[2].Z), q[2].Z - at);
        }
        double from = zm + t * k1 / l1, to = zm + t * k2 / l2, arc = 0;
        const int steps = 1000;
        for (int i = 0; i <= steps; i++)
        {
            double z = from + (to - from) * i / steps, r = rm - Math.Sqrt(t * t - (z - zm) * (z - zm));
            arc += (i is 0 or steps ? 1 : i % 2 == 1 ? 4 : 2) * Math.PI * r * r * (to - from) / steps / 3;
        }
        return Frustum(First(t), First(from), from - t) + arc + Frustum(Second(to), Second(q[2].Z), q[2].Z - to);
    }

    // The solid with no edge marked smooth, as a file may give it
    private static Part Unmarked(Part part) => new(Unmarked((Shape)part));

    private static Shape Unmarked(Shape given)
    {
        using var overlay = Kerf.Engine.Topology.Tools.WorkingOverlay.Begin(given);
        var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
        foreach (var edge in given.Edges())
            if (given.Faces().Where(f => f.Edges().Any(e => e.IsSame(edge))).ToList() is [var one, var other])
                builder.Continuity(edge, one, other, Continuity.C0);
        return overlay.Finish(given);
    }

    // A drafted side that runs smoothly into corners not drafted with it, their edges not marked (decision 86405): the solid cut by the
    // turned plane, or refused; it was given with the corners standing past the plane, 73583.674 for 72829.462
    [Theory]
    [InlineData(0.5)]
    [InlineData(2)]
    [InlineData(5)]
    [InlineData(-2)]
    public void A_draft_that_leaves_its_smooth_neighbors_is_right_or_refused(double degrees)
    {
        Sketch Rounded(double z) => new Sketch(new RectangleRounded(36, 36, 8)).Moved(Placement.Translation(0, 0, z));
        var p = Unmarked(Loft([Rounded(0), Rounded(60)], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part);
        var sides = p.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().Z - 30) < 1).ToList();
        Assert.Equal(4, sides.Count);
        foreach (var side in sides)
        {
            var at = side.Center();
            var drafted = Draft(p, side, Frame3D.XY, Angle.FromDegrees(degrees));
            if (!drafted.IsSuccess)
            {
                Assert.Equal(ModelingDiagnostics.DraftFailed, drafted.Error!.Code);
                continue;
            }
            var past = (Part)(Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(0), Angle.FromRadians(Math.Atan2(at.Y, at.X))) * Placement.Translation(18, 0, 0)
                * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(-degrees), Angle.FromDegrees(0)) * new Box(200, 200, 400, align: new Alignment(Align.Minimum, Align.Center, Align.Center)));
            Near(Made(p.Subtract(past)).Volume, drafted.Value.Volume);
            if (degrees == 2)
                Assert.Equal(72829.462, drafted.Value.Volume, 3);
        }
    }

    // A rounded prism fused from boxes and cylinders, its uprights unmarked: at the neutral plane rounding puts the new edge 2e-6 the
    // other side of the old one, which refused a right draft (decision 86405)
    [Fact]
    public void A_right_draft_isnt_refused_for_rounding_at_the_neutral_plane()
    {
        Part Upright(Part p, double x, double y) => (Part)(Placement.Translation(x, y, 30) * p);
        var prism = Made(Upright(new Box(36, 20, 60), 0, 0).Add([(IShape)Upright(new Box(20, 36, 60), 0, 0), Upright(new Cylinder(8, 60), 10, 10),
            Upright(new Cylinder(8, 60), -10, 10), Upright(new Cylinder(8, 60), 10, -10), Upright(new Cylinder(8, 60), -10, -10)]));
        var side = prism.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && f.Center().X < -17);
        Assert.Equal(72829.4623, Made(Draft(prism, side, Frame3D.XY, Angle.FromDegrees(2))).Volume, 3);
    }

    // The same check from moves of 0.006 mm to 10: what is built is the solid less what the turned plane takes, and none is refused where
    // the engine had it right
    [Theory]
    [InlineData(1e-4 * 1.01)]
    [InlineData(1e-3)]
    [InlineData(1e-2)]
    [InlineData(0.16)]
    public void A_draft_is_judged_by_how_far_it_moves_the_face(double angle)
    {
        Sketch Rounded(double z) => new Sketch(new RectangleRounded(36, 36, 8)).Moved(Placement.Translation(0, 0, z));
        var p = Unmarked(Loft([Rounded(0), Rounded(60)], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part);
        // The area past a line at depth d into a side, over the height
        double Past(double d)
        {
            if (d >= 8)
                return 20 * 8 + Math.PI * 32 + 36 * (d - 8);
            var t = Math.Acos(1 - d / 8);
            return 20 * d + 64 * (t - Math.Sin(t) * Math.Cos(t));
        }
        double gone = 0, steps = 20000;
        for (var i = 0; i < steps; i++)
            gone += Past((i + 0.5) / steps * 60 * Math.Tan(angle)) * 60 / steps;
        foreach (var side in p.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().Z - 30) < 1))
        {
            var raw = new Kerf.Engine.Features.Api.DraftAngle(p);
            raw.Add(side, Direction3D.UnitZ, angle, new Plane3D(Point3D.Origin, Direction3D.UnitZ));
            raw.Build();
            var right = raw.IsDone && Math.Abs(p.Volume - new Part(raw.Shape()).Volume - gone) < 1e-3 * gone;
            Assert.Equal(right, Draft(p, side, Frame3D.XY, Angle.FromRadians(angle)).IsSuccess);
        }
    }

    // Sections one above another make each side a stack of bands in one plane, or on one cylinder: any of them, drafted, takes the
    // column (and a rounded one's ring) along, as the extrusion's one side does (decisions 86406 and 86407)
    [Theory]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    [InlineData(7)]
    public void A_side_in_bands_is_drafted_as_one(int sections)
    {
        foreach (var section in new[] { new Sketch(new Rectangle(36, 36)), new Sketch(new RectangleRounded(36, 36, 8)) })
        {
            var p = Loft(Enumerable.Range(0, sections).Select(i => section.Moved(Placement.Translation(0, 0, 60.0 * i / (sections - 1)))),
                         new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part;
            var whole = Made(Extrude(section, 60));
            static List<Face> Column(Part of) => [.. of.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && f.Center().X > 17.9)];
            Assert.Equal(sections - 1, Column(p).Count);
            foreach (var (degrees, height) in new[] { (2.0, 0.0), (-2.0, 0.0), (2.0, 13.0), (-3.0, 40.0) })
            {
                var about = new Frame3D(new Point3D(0, 0, height), Direction3D.UnitZ, Direction3D.UnitX);
                var wanted = Made(Draft(whole, Column(whole), about, Angle.FromDegrees(degrees))).Volume;
                foreach (var faces in Column(p).Select(f => new List<Face> { f }).Append(Column(p)))
                {
                    var drafted = Made(Draft(p, faces, about, Angle.FromDegrees(degrees)));
                    Assert.Equal(p.Faces().Count, drafted.Faces().Count);
                    Near(wanted, drafted.Volume);
                }
            }
        }
    }

    // Run with little stack: a walk that called itself for each face would end the process at some hundreds of them
    private static void OnASmallStack(Action body)
    {
        System.Runtime.ExceptionServices.ExceptionDispatchInfo? failed = null;
        var thread = new Thread(() =>
        {
            try
            {
                body();
            }
            catch (Exception e)
            {
                failed = System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(e);
            }
        }, 256 * 1024);
        thread.Start();
        thread.Join();
        failed?.Throw();
    }

    // Flats and the arcs tangent to them, as many of each, round a circle of 30
    private static Sketch ManySided(int sides)
    {
        int corners = sides / 2;
        double half = Math.PI / corners, side = 60 * Math.Sin(half), cut = 0.3 * side;
        Point3D Corner(int i) => new(30 * Math.Cos(2 * half * i), 30 * Math.Sin(2 * half * i), 0);
        var curves = new List<Curve>();
        for (int i = 0; i < corners; i++)
        {
            var (a, b, c) = (Corner(i), Corner(i + 1), Corner(i + 2));
            var (from, to, next) = (a + (b - a) * 0.3, b + (a - b) * 0.3, b + (c - b) * 0.3);
            curves.Add(new Line(from, to));
            // The arc's middle: its radius is cut / tan(half), and its center that much over cos(half) in from the corner
            double radius = cut / Math.Tan(half), at = 30 - cut / Math.Sin(half) + radius;
            curves.Add(new ThreePointArc(to, new Point3D(at * Math.Cos(2 * half * (i + 1)), at * Math.Sin(2 * half * (i + 1)), 0), next));
        }
        return FillOutline(curves).Value;
    }

    // Half a minute in the making, so made once
    private static readonly Lazy<Part> FiveThousandSided = new(() => Made(Extrude(ManySided(5000), 60)));

    // An outline of area a and perimeter l, smooth and convex, drafted in all round by an angle of this tangent over a height h: at each
    // height it is the outline moved in by d, whose area is a - l d + pi d²
    private static double TiltedIn(double a, double l, double h, double tangent) =>
        a * h - l * tangent * h * h / 2 + Math.PI * tangent * tangent * h * h * h / 3;

    // A draft goes on from face to face over smooth edges, however many (decision 86408)
    [Theory]
    [InlineData(60, false)]
    [InlineData(500, false)]
    [InlineData(60, true)]
    [InlineData(500, true)]
    public void A_side_in_very_many_bands_is_drafted(int bands, bool rounded) => OnASmallStack(() =>
    {
        var section = rounded ? new Sketch(new RectangleRounded(36, 36, 8)) : new Sketch(new Rectangle(36, 36));
        var p = Loft(Enumerable.Range(0, bands + 1).Select(i => section.Moved(Placement.Translation(0, 0, 60.0 * i / bands))),
                     new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part;
        double tangent = Math.Tan(Math.PI / 180);
        var drafted = Made(Draft(p, p.Faces().First(f => f.GeometryKind == GeometryKind.Plane && f.Center().X > 17.9), Frame3D.XY, Angle.FromDegrees(1)));
        Assert.Equal(p.Faces().Count, drafted.Faces().Count);
        Near(rounded ? TiltedIn(36 * 36 - (4 - Math.PI) * 64, 4 * 20 + 16 * Math.PI, 60, tangent) : 36 * 36 * 60 - 36 * tangent * 1800, drafted.Volume);
    });

    [Theory]
    [InlineData(700)]
    [InlineData(5000)]
    public void An_extrusion_of_very_many_smooth_sides_is_drafted(int sides) => OnASmallStack(() =>
    {
        var p = sides == 5000 ? FiveThousandSided.Value : Made(Extrude(ManySided(sides), 60));
        Assert.Equal(sides + 2, p.Faces().Count);
        double half = 2 * Math.PI / sides, side = 60 * Math.Sin(half), radius = 0.3 * side / Math.Tan(half);
        double perimeter = sides / 2 * 0.4 * side + 2 * Math.PI * radius;
        // The corners' kites, less the sectors in them
        double area = sides / 2 * (900 * Math.Sin(2 * half) / 2 - 0.3 * side * radius) + Math.PI * radius * radius;
        Near(area * 60, p.Volume);
        var drafted = Made(Draft(p, p.Faces().First(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().Z - 30) < 1), Frame3D.XY, Angle.FromDegrees(1)));
        Assert.Equal(p.Faces().Count, drafted.Faces().Count);
        Near(TiltedIn(area, perimeter, 60, Math.Tan(Math.PI / 180)), drafted.Volume);
    });

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_draft_of_very_many_faces_stops_at_a_time_limit(bool bands) => OnASmallStack(() =>
    {
        var p = bands
            ? Loft(Enumerable.Range(0, 501).Select(i => new Sketch(new RectangleRounded(36, 36, 8)).Moved(Placement.Translation(0, 0, 60.0 * i / 500))),
                   new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part
            : FiveThousandSided.Value;
        var side = p.Faces().First(f => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.Center().Z - 30) < 1);
        var clock = System.Diagnostics.Stopwatch.StartNew();
        using (Cancellation.Within(TimeSpan.FromMilliseconds(50)))
        {
            Assert.Throws<TimeLimitExceededException>(() => Draft(p, side, Frame3D.XY, Angle.FromDegrees(1)));
        }
        Assert.True(clock.Elapsed < TimeSpan.FromSeconds(30), $"{clock.Elapsed}");
    });

    // One band of a column alone: made and drafted as a solid of its own, then added (the upgrade note of 86406)
    [Fact]
    public void One_band_is_drafted_alone_as_a_solid_of_its_own()
    {
        Sketch Square(double z) => new Sketch(new Rectangle(36, 36)).Moved(Placement.Translation(0, 0, z));
        var straight = new ModelLoftOptions { Interpolation = LoftInterpolation.Straight };
        var top = Loft([Square(40), Square(60)], straight).Value.Part;
        var drafted = Made(Draft(top, top.Faces().Single(f => f.Center().X > 17.9), new Frame3D(new Point3D(0, 0, 40), Direction3D.UnitZ, Direction3D.UnitX), Angle.FromDegrees(2)));
        Near(77760 - 36 * 200 * Math.Tan(Math.PI / 90), Made(Loft([Square(0), Square(20), Square(40)], straight).Value.Part.Add(drafted)).Volume);
    }

    // A side of 117 spans, with a small bump in the last section: the crease runs over a few spans of the edge below it, between places
    // looked at, and the edge isn't marked; without the bump it is (decision 86406)
    [Theory]
    [InlineData(62, 0.5)]
    [InlineData(9, 0.05)]
    [InlineData(100, 1.7)]
    [InlineData(62, 0)]
    public void An_edge_creased_in_one_short_span_is_not_marked(int at, double bump)
    {
        double[] knots = [.. Enumerable.Range(0, 118).Select(i => i / 117.0)];
        int[] times = [4, .. Enumerable.Repeat(1, 116), 4];
        double[] all = [.. knots.SelectMany((k, i) => Enumerable.Repeat(k, times[i]))];
        Sketch Section(double b, double z)
        {
            Point3D[] poles = [.. Enumerable.Range(0, 120).Select(i => new Point3D(-50 + 100 * (all[i + 1] + all[i + 2] + all[i + 3]) / 3, -20 - (i == at ? b : 0), z))];
            return FillOutline(new IShape[] { new Curve(Edge.FromCurve(new BSplineCurve3D(poles, knots, times, 3)).Value), new Line(new Point3D(50, -20, z), new Point3D(50, 20, z)),
                new Line(new Point3D(50, 20, z), new Point3D(-50, 20, z)), new Line(new Point3D(-50, 20, z), new Point3D(-50, -20, z)) }).Value;
        }
        var p = Loft([Section(0, 0), Section(0, 20), Section(bump, 40)], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part;
        var joints = p.Edges().Where(e => Math.Abs(e.Center().Z - 20) < 1e-6 && Math.Abs(e.Center().Y + 20) < 1e-3).ToList();
        Assert.NotEmpty(joints);
        foreach (var joint in joints)
        {
            var faces = p.Faces().Where(f => f.Edges().Any(x => x.IsSame(joint))).ToList();
            Assert.Equal(bump == 0, Kerf.Engine.Topology.Brep.Tool.Continuity(joint, faces[0], faces[1]) > Continuity.C0);
        }
    }

    private static int Marked(Shape shape) => shape.Edges().Count(e => shape.Faces().Where(f => f.Edges().Any(x => x.IsSame(e))).ToList() is [var one, var other]
        && Kerf.Engine.Topology.Brep.Tool.Continuity(e, one, other) > Continuity.C0);

    // Two flat patches meeting on the z axis, the second leaning (by 0.46 radians at 5) over a twentieth of the edge. Sewing, which looks
    // at places, marks it, so its mark is taken off first
    [Theory]
    [InlineData(0)]
    [InlineData(1e-9)]
    [InlineData(5)]
    public void A_crease_in_one_short_span_leaves_the_edge_unmarked(double lean)
    {
        double[] knots = [0, 26, 27.5, 29, 100];
        Face Patch(Func<int, Point3D> left, Func<int, Point3D> right) => Face.FromSurface(new BSplineSurface(
            new Grid<Point3D>(Enumerable.Range(0, 5).Select(left).Concat(Enumerable.Range(0, 5).Select(right)).ToArray(), 2, 5), [0, 1], knots, [2, 2], [2, 1, 1, 1, 2], 1, 1)).Value;
        Face one = Patch(j => new(-10, 0, knots[j]), j => new(0, 0, knots[j])), other = Patch(j => new(0, 0, knots[j]), j => new(10, j == 2 ? lean : 0, knots[j]));
        var sewn = Unmarked(Kerf.Healing.HealingOperations.Sew([(Shape)one, other]).Value.Shape);
        Assert.Equal(0, Marked(sewn));
        Assert.Equal(lean == 0 ? 1 : 0, Marked(Kerf.Healing.HealingOperations.MarkSmoothEdges(sewn).Value.Shape));
    }

    // Planes, cylinders and cones are proved from their equations: an extrusion's own marks, taken off, come back, and no others
    [Theory]
    [InlineData(0)]
    [InlineData(3)]
    public void An_extrusions_marks_come_back(double taper)
    {
        Shape made = Made(Extrude(new Sketch(new RectangleRounded(36, 30, 8)), 60, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper) }));
        Assert.Equal(8, Marked(made));
        Assert.Equal(0, Marked(Unmarked(made)));
        Assert.Equal(8, Marked(Kerf.Healing.HealingOperations.MarkSmoothEdges(Unmarked(made)).Value.Shape));
    }

    // A kink of 1.1e-6 to 1.5e-6 radians between two cones, and the top moved alone: the sides don't move, so nothing parts them
    // (decision 86404)
    [Theory]
    [InlineData(1.1e-6)]
    [InlineData(1.5e-6)]
    [InlineData(1e-4)]
    public void A_post_with_a_slight_kink_has_its_top_moved(double kink)
    {
        foreach (var sign in new[] { 1, -1 })
        {
            double middle = 11 + sign * 10 * kink;
            var profile = FillOutline(new Polyline(new Point3D[] { new(0, 0, 0), new(12, 0, 0), new(middle, 0, 20), new(10, 0, 40), new(0, 0, 40) }, close: true)).Value;
            var post = Made(Revolve(profile, Axis3D.ZAxis));
            double slope = (10 - middle) / 20;
            Near(Frustum(12, middle, 20) + Frustum(middle, 10 + slope, 21), Made(OffsetFaces(post, [Top(post)], 1)).Volume);
        }
    }

    [Fact]
    public void A_refused_draft_says_the_face_beside_was_carried_back()
    {
        Sketch Rounded(double z) => new Sketch(new RectangleRounded(36, 36, 8)).Moved(Placement.Translation(0, 0, z));
        var p = Unmarked(Loft([Rounded(0), Rounded(60)], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part);
        var drafted = Draft(p, p.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && f.Center().X < -17).Single(), Frame3D.XY, Angle.FromDegrees(2));
        Assert.False(drafted.IsSuccess);
        Assert.Contains("isn't marked smooth", drafted.Error!.Message, StringComparison.Ordinal);
        Assert.Equal(2, drafted.Error.Shapes.Length);
    }

    // A loft's edges are marked where its faces run on smoothly (decision 86406): a side's draft takes its ring along, as an
    // extrusion's does
    [Theory]
    [InlineData(2)]
    [InlineData(-2)]
    [InlineData(5)]
    public void A_drafted_side_of_a_loft_takes_its_smooth_neighbors_as_an_extrusions_does(double degrees)
    {
        var section = new Sketch(new RectangleRounded(36, 36, 8));
        Part DraftedSide(Part p) => Made(Draft(p, p.Faces().Where(f => f.GeometryKind == GeometryKind.Plane && f.Center().X > 17).Single(), Frame3D.XY, Angle.FromDegrees(degrees)));
        var lofted = Loft([section, section.Moved(Placement.Translation(0, 0, 60))], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part;
        Near(DraftedSide(Made(Extrude(section, 60))).Volume, DraftedSide(lofted).Volume);
        // Written to STEP and read back, the same
        Near(DraftedSide(Made(Extrude(section, 60))).Volume, DraftedSide(ThroughStep(lofted)).Volume);
        if (degrees == 2)
            Assert.Equal(66551.403582, DraftedSide(lofted).Volume, 5);
    }

    private static Part ThroughStep(Part part)
    {
        using var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportStep(part, stream).IsSuccess);
        stream.Position = 0;
        return new Part(Importers.ImportStep(stream).Value.Shape);
    }

    // Tangent at the foot and not at the top (or all but): the corners' edges are smooth only in part, and aren't marked
    [Theory]
    [InlineData(0.3)]
    [InlineData(1e-3)]
    [InlineData(1e-6)]
    public void An_edge_smooth_only_in_part_is_not_marked(double kink)
    {
        Sketch Outline(double k, double z)
        {
            // A square of 36 with corners of 8: tangent to its sides, or with their middles pulled in by k
            Point3D On(double x, double y, int turn) => new Point3D(x, y, z).Transformed(Placement.Rotation(z: Angle.FromDegrees(90 * turn)).Transform);
            var middle = 10 + 8 * Math.Cos(Math.PI / 4) - k;
            return FillOutline([.. Enumerable.Range(0, 4).SelectMany(t => new Curve[] { new Line(On(18, -10, t), On(18, 10, t)), new ThreePointArc(On(18, 10, t), On(middle, middle, t), On(10, 18, t)) })]).Value;
        }
        foreach (var k in new[] { 0, kink })
        {
            var p = Loft([Outline(0, 0), Outline(k, 60)], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight }).Value.Part;
            var smooth = Drawing.DrawingOperations.ProjectLines([(Shape)p], Drawing.Camera.Along(new Direction3D(1, 2, -1))).Value.Edges
                .Where(e => e.Kind == Drawing.LineKind.Smooth).Select(e => e.Source).ToList();
            var corners = 0;
            foreach (var edge in p.Edges().Where(e => Math.Abs(e.StartPoint().Z - e.EndPoint().Z) > 1))
            {
                // The most its faces' normals part by, at its ends or between. (The loft may split a corner beside its edge: that edge is smooth)
                var faces = p.Faces().Where(f => f.Edges().Any(x => x.IsSame(edge))).ToList();
                var apart = new[] { 0, 0.5, 1 }.Max(t => faces[0].NormalAt(edge.PositionAt(t)).AngleTo(faces[1].NormalAt(edge.PositionAt(t))).Radians);
                var marked = smooth.Any(x => x.IsSame(edge));
                if (apart > 1e-9)
                {
                    corners++;
                    Assert.False(marked, $"marked, {apart:E2} apart");
                }
                else if (k == 0)
                    Assert.True(marked);
            }
            Assert.Equal(k == 0 ? 0 : 8, corners);
        }
    }

    // Eight uprights smooth and eight rims sharp in a drawing, solid or surface, Straight or Smooth; a square's uprights sharp; and
    // the record still names what is in the result
    [Theory]
    [InlineData(LoftInterpolation.Straight)]
    [InlineData(LoftInterpolation.Smooth)]
    public void A_loft_marks_the_edges_its_faces_run_smoothly_over(LoftInterpolation interpolation)
    {
        var options = new ModelLoftOptions { Interpolation = interpolation };
        Shape[] Sections(Sketch s) => [s, s.Moved(Placement.Translation(0, 0, 60))];
        static int Uprights(Shape shape, Drawing.LineKind kind) =>
            Drawing.DrawingOperations.ProjectLines([shape], Drawing.Camera.Along(new Direction3D(1, 2, -1))).Value.Edges
                .Where(e => e.Kind == kind && e.Source.Edges().Any(x => Math.Abs(x.Center().Z - 30) < 1)).Select(e => e.Source).Distinct(ShapeComparer.Same).Count();
        var outline = new Sketch(new RectangleRounded(36, 36, 8));
        var rounded = Sections(outline);
        var made = Loft(rounded, options).Value;
        foreach (var shape in new Shape[] { made.Part, SurfaceLoft(rounded.Select(s => (Shape)s.Wires()[0]), options).Value.Surface })
        {
            Assert.Equal(8, Uprights(shape, Drawing.LineKind.Smooth));
            Assert.Equal(0, Uprights(shape, Drawing.LineKind.Sharp));
        }
        Assert.Equal(8, Uprights(ThroughStep(made.Part), Drawing.LineKind.Smooth));
        // Tapered with its corners' radius kept: their faces are sheared, and tangent all the same
        var tapered = Loft([outline, new Sketch(new RectangleRounded(28, 28, 8)).Moved(Placement.Translation(0, 0, 60))], options).Value.Part;
        Assert.Equal(8, Uprights(tapered, Drawing.LineKind.Smooth));
        Assert.Equal(0, Uprights(tapered, Drawing.LineKind.Sharp));
        var square = Loft(Sections(new Sketch(new Rectangle(36, 36))), options).Value.Part;
        Assert.Equal(0, Uprights(square, Drawing.LineKind.Smooth));
        Assert.Equal(4, Uprights(square, Drawing.LineKind.Sharp));
        var record = made.Part.History;
        Assert.NotNull(record);
        foreach (var edge in outline.Edges())
        {
            var side = Assert.Single(record.Generated(edge), x => x.Type == ShapeKind.Face);
            Assert.Contains(made.Part.Faces(), f => f.IsSame(side));
            var rim = Assert.Single(record.Modified(edge));
            Assert.Contains(made.Part.Edges(), e => e.IsSame(rim));
        }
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
