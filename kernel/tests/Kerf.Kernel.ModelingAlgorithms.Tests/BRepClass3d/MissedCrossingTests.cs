// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// Points a solid's classifier read on the wrong side, unsaid: past a crossing its intersector missed on a surface of
/// revolution (decision 78002), by one inside a loose edge's tolerance (decision 78003), and by one on an edge just
/// behind the point (decision 78004). Judged by the solids' own formulas. The solids stand for the corpus's bug32424, and trj8_b1-ec-214, trj9_io1-id-214 and trj3_s1-al-214.
/// </summary>
public class MissedCrossingTests
{
    // A pipe bent round in a ring of radius 20, its wall from 1e-4 to 2, both its faces on surfaces of revolution
    private static Shape Ring()
    {
        var axis = new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
        Shape Wall(double radius)
        {
            var circle = new CircleCurve3D(new Frame3D(new Point3D(20, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), radius);
            return new MakeFace(new RevolutionSurface(circle, axis), 1e-7).InternalFace();
        }

        Shape outer = Builder.MakeShell([Wall(2)]), inner = Builder.MakeShell([Wall(1e-4)]);
        // the bore first: the classifier aims its first line at the first face
        Shape solid = Builder.MakeSolid([inner.Reversed(), outer]);
        var volume = new Properties();
        MassPropertiesBuilder.VolumeProperties(solid, volume);
        return volume.Mass() > 0 ? TestShapes.Frozen(solid) : TestShapes.Frozen(Builder.MakeSolid([inner, outer.Reversed()]));
    }

    [Fact]
    public void Points_in_a_pipe_with_a_tiny_bore_are_inside()
    {
        Shape ring = Ring();
        var explorer = new SolidExplorer(ring);
        var random = new Random(78002);
        int inside = 0;
        for (int i = 0; i < 1500; i++)
        {
            double turn = random.NextDouble() * 2 * Math.PI, across = random.NextDouble() * 2 * Math.PI, away = 0.01 + (random.NextDouble() * 2.6);
            if (Math.Abs(away - 2) < 0.01)
            {
                continue;
            }

            double r = 20 + (away * Math.Cos(across));
            var p = new Point3D(r * Math.Cos(turn), r * Math.Sin(turn), away * Math.Sin(across));
            var classifier = new SClassifier();
            classifier.Perform(explorer, p, 1e-7);
            Assert.True(classifier.StateOrUnknown() == (away < 2 ? Containment.In : Containment.Out), $"{p}, {away} from the pipe's middle: {classifier.StateOrUnknown()}");
            inside += away < 2 ? 1 : 0;
        }

        Assert.True(inside > 900);
    }

    private const double Overhang = 0.1, Loose = 0.15;

    // The unit box but its side x = 1, whose top edge is held loosely: it lies at 1 + overhang, in the top's plane, the side's
    // corners within its ends' tolerance.
    // A small box far off comes first: the classifier aims its first line at the first face, here past the loose edge
    private static Shape Overhanging(double overhang)
    {
        var builder = new BrepBuilder();
        Vertex V(double x, double y, double z)
        {
            var v = new Vertex();
            bool loose = x == 1 && z == 1;
            builder.MakeVertex(ref v, new Point3D(x, y, z), loose ? Loose + 0.01 : 1e-7);
            return v;
        }

        Vertex[] bottom = [V(0, 0, 0), V(1, 0, 0), V(1, 1, 0), V(0, 1, 0)], top = [V(0, 0, 1), V(1, 0, 1), V(1, 1, 1), V(0, 1, 1)];
        Edge E(in Vertex a, in Vertex b, in Point3D from, in Point3D to, double tolerance)
        {
            var d = new Vector3D(from, to);
            var e = new Edge();
            builder.MakeEdge(ref e, new LineCurve3D(from, new Direction3D(d.X, d.Y, d.Z)), tolerance);
            builder.Add(e, a.Oriented(Orientation.Forward));
            builder.Add(e, b.Oriented(Orientation.Reversed));
            builder.Range(e, 0, d.Magnitude);
            return e;
        }

        Edge Plain(in Vertex a, in Vertex b) => E(a, b, Tool.Pnt(a), Tool.Pnt(b), 1e-7);
        Edge[] low = [Plain(bottom[0], bottom[1]), Plain(bottom[1], bottom[2]), Plain(bottom[2], bottom[3]), Plain(bottom[3], bottom[0])];
        Edge[] high = [Plain(top[0], top[1]), E(top[1], top[2], new Point3D(1 + overhang, 0, 1), new Point3D(1 + overhang, 1, 1), Loose), Plain(top[2], top[3]), Plain(top[3], top[0])];
        Edge[] up = [.. bottom.Select((v, i) => Plain(v, top[i]))];
        Shape F(Plane3D plane, params (Edge Edge, bool Forward)[] sides)
        {
            Wire wire = Builder.MakeWire(sides.Select(s => (Shape)((Shape)s.Edge).Oriented(s.Forward ? Orientation.Forward : Orientation.Reversed)));
            var face = new Face();
            builder.MakeFace(ref face, new PlaneSurface(plane), 1e-7);
            builder.Add(face, wire);
            return face;
        }

        Plane3D P(double x, double y, double z, double nx, double ny, double nz) => new(new Point3D(x, y, z), new Direction3D(nx, ny, nz));
        Shape[] faces =
        [
            F(P(0, 0, 1, 0, 0, 1), (high[0], true), (high[1], true), (high[2], true), (high[3], true)),
            F(P(0, 0, 0, 0, 0, -1), (low[3], false), (low[2], false), (low[1], false), (low[0], false)),
            F(P(0, 0, 0, 0, -1, 0), (low[0], true), (up[1], true), (high[0], false), (up[0], false)),
            F(P(1, 0, 0, 1, 0, 0), (low[1], true), (up[2], true), (high[1], false), (up[1], false)),
            F(P(0, 1, 0, 0, 1, 0), (low[2], true), (up[3], true), (high[2], false), (up[2], false)),
            F(P(0, 0, 0, -1, 0, 0), (low[3], true), (up[0], true), (high[3], false), (up[3], false)),
        ];
        Shape far = Primitives.Box(0.02, 0.02, 0.02).Value.Shape.Moved(Placement.At(new Point3D(2.3, 0.5, 5)));
        return TestShapes.Frozen(Builder.MakeSolid([far.AllShells()[0], Builder.MakeShell(faces)]));
    }

    [Theory]
    [InlineData(Overhang)]
    [InlineData(-Overhang)]
    public void Points_by_a_loose_edge_are_on_their_own_side_or_undecided(double overhang)
    {
        Shape box = Overhanging(overhang);
        var explorer = new SolidExplorer(box);
        var random = new Random(78003);
        int asked = 0, undecided = 0;
        for (int i = 0; i < 4000; i++)
        {
            // by the side with the loose edge, further from it and its ends than their tolerances
            var p = new Point3D(0.7 + (random.NextDouble() * 0.6), 0.02 + (random.NextDouble() * 0.96), 0.2 + (random.NextDouble() * 1.1));
            double edge = Math.Sqrt(Math.Pow(p.X - 1 - overhang, 2) + Math.Pow(p.Z - 1, 2));
            double end = Math.Min(p.DistanceTo(new Point3D(1, 0, 1)), p.DistanceTo(new Point3D(1, 1, 1)));
            if (edge < Loose + 0.05 || end < Loose + 0.06 || Math.Abs(p.X - 1) < 1e-4 || Math.Abs(p.Z - 1) < 1e-4)
            {
                continue;
            }

            asked++;
            var classifier = new SClassifier();
            classifier.Perform(explorer, p, 1e-7);
            Containment said = classifier.StateOrUnknown();
            undecided += said == Containment.Unknown ? 1 : 0;
            Assert.True(said == Containment.Unknown || said == (p.X < 1 && p.Z < 1 ? Containment.In : Containment.Out), $"{p}: {said}");
        }

        Assert.True(asked > 2000, $"{asked}");
        Assert.True(undecided < asked / 100, $"{undecided} of {asked} undecided");
    }

    [Fact]
    public void A_line_aimed_at_a_crossing_by_a_loose_edge_past_it_is_given_up()
    {
        // through the side x = 1 within the tolerance of the loose edge at x = 1.1, which the line passes only past its aim
        Shape box = Overhanging(Overhang);
        var explorer = new SolidExplorer(box);
        var random = new Random(780032);
        for (int i = 0; i < 200; i++)
        {
            var p = new Point3D(0.5, 0.3 + (0.4 * random.NextDouble()), 0.6 + (0.2 * random.NextDouble()));
            var aim = new Point3D(1, 0.3 + (0.4 * random.NextDouble()), 0.905 + (0.02 * random.NextDouble()));
            try
            {
                SClassifier.s_testLine = (new Line3D(p, new Direction3D(new Vector3D(p, aim))), p.DistanceTo(aim));
                SClassifier.s_testLineFaulty = false;
                new SClassifier().Perform(explorer, p, 1e-7);
                Assert.True(SClassifier.s_testLineFaulty, $"{p} to {aim}");
            }
            finally
            {
                SClassifier.s_testLine = null;
                SClassifier.s_testLineFaulty = false;
            }
        }
    }

    // An elliptic ring, turned, with points in its middle plane, where the line the explorer aims often runs along the plane:
    // up to 352 of 2,400 were undecided, the more the further the ring from the origin
    [Theory]
    [InlineData(0)]
    [InlineData(1000)]
    [InlineData(10000)]
    public void Points_in_the_middle_plane_and_by_the_wall_of_a_ring_far_from_the_origin_are_decided(double away)
    {
        var random = new Random(78005);
        for (int turn = 0; turn < 4; turn++)
        {
            Vector3D Any() => new(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5);
            var frame = new Frame3D(new Point3D(0, 0, 0), new Direction3D(Any()), new Direction3D(Any()));
            var centre = new Point3D(away, away * -0.3, away * 0.7);
            Vector3D x = new(frame.XDirection), y = new(frame.YDirection), z = x.Cross(y);
            var ellipse = new EllipseCurve3D(new Frame3D(frame.Origin + (x * 8), -frame.YDirection, frame.XDirection), 3, 1.2);
            Shape wall = new MakeFace(new RevolutionSurface(ellipse, new Axis3D(frame.Origin, new Direction3D(z))), 1e-7).InternalFace();
            Shape shell = Builder.MakeShell([wall]), solid = Builder.MakeSolid([shell]);
            var volume = new Properties();
            MassPropertiesBuilder.VolumeProperties(solid, volume);
            var explorer = new SolidExplorer(TestShapes.Frozen((volume.Mass() > 0 ? solid : Builder.MakeSolid([shell.Reversed()])).Moved(Placement.At(centre))));
            for (int i = 0; i < 150; i++)
            {
                double r = 13 * random.NextDouble(), at = 2 * Math.PI * random.NextDouble();
                if (Math.Abs(Math.Abs(r - 8) - 3) < 1e-3)
                {
                    continue;
                }

                Point3D p = centre + (x * (r * Math.Cos(at))) + (y * (r * Math.Sin(at)));
                var classifier = new SClassifier();
                classifier.Perform(explorer, p, 1e-7);
                Assert.True(classifier.StateOrUnknown() == (Math.Abs(r - 8) < 3 ? Containment.In : Containment.Out), $"{p}, {r} from the axis: {classifier.StateOrUnknown()}");
            }

            // and points 1e-4 to 0.05 off its wall, whose proof ends at a crossing that far off
            for (int i = 0; i < 100; i++)
            {
                double at = 2 * Math.PI * random.NextDouble(), t = 2 * Math.PI * random.NextDouble(), off = Math.Pow(10, -4 + (2.7 * random.NextDouble())) * (i % 2 == 0 ? 1 : -1);
                double nr = 1.2 * Math.Cos(t), nz = 3 * Math.Sin(t), n = Math.Sqrt((nr * nr) + (nz * nz)), r = 8 + (3 * Math.Cos(t)) + (off * nr / n);
                Point3D p = centre + (x * (r * Math.Cos(at))) + (y * (r * Math.Sin(at))) + (z * ((1.2 * Math.Sin(t)) + (off * nz / n)));
                var classifier = new SClassifier();
                classifier.Perform(explorer, p, 1e-7);
                Assert.True(classifier.StateOrUnknown() == (off < 0 ? Containment.In : Containment.Out), $"{p}, {off} from the wall: {classifier.StateOrUnknown()}");
            }
        }
    }

    // An L: a box 10 x 10 x 4 less its corner past (5, 5). Its inner edge runs up from (5, 5), its outer ones from (5, 10) and (10, 5)
    [Theory]
    [InlineData(5, 5)]
    [InlineData(5, 10)]
    [InlineData(10, 5)]
    public void A_line_with_an_edge_just_behind_its_point_is_not_misread(double x, double y)
    {
        Shape corner = Primitives.Box(9, 9, 9).Value.Shape.Moved(Placement.At(new Point3D(5, 5, -1)));
        Shape solid = TestShapes.Frozen(BooleanOperations.Cut([Primitives.Box(10, 10, 4).Value.Shape], [corner]).Value.Shape.AllSolids()[0]);
        var explorer = new SolidExplorer(solid);
        var random = new Random(78004);
        int decided = 0;
        for (int i = 0; i < 3000; i++)
        {
            // the line leaves the edge, passes the point 0.01 to 0.3 on, and is asked 30 further
            double turn = random.NextDouble() * 2 * Math.PI, rise = random.NextDouble() - 0.5, back = 0.01 + (0.29 * random.NextDouble());
            Vector3D along = new Vector3D(Math.Cos(turn), Math.Sin(turn), rise).Normalized();
            Point3D p = new Point3D(x, y, 1 + (2 * random.NextDouble())) + (along * back);
            if (Math.Min(Math.Min(Math.Abs(p.X - 5), Math.Abs(p.X - 10)), Math.Min(Math.Abs(p.Y - 5), Math.Abs(p.Y - 10))) < 1e-4)
            {
                continue;
            }

            Containment said;
            bool givenUp;
            try
            {
                SClassifier.s_testLine = (new Line3D(p, new Direction3D(along)), 30);
                SClassifier.s_testLineFaulty = false;
                var classifier = new SClassifier();
                classifier.Perform(explorer, p, 1e-7);
                said = classifier.StateOrUnknown();
                givenUp = SClassifier.s_testLineFaulty;
            }
            finally
            {
                SClassifier.s_testLine = null;
                SClassifier.s_testLineFaulty = false;
            }

            Containment truth = p.X < 10 && p.Y < 10 && !(p.X > 5 && p.Y > 5) ? Containment.In : Containment.Out;
            Assert.True(givenUp || said == truth, $"{p} along {along}: {said}");
            decided += givenUp ? 0 : 1;

            // and by the classifier's own lines
            var own = new SClassifier();
            own.Perform(explorer, p, 1e-7);
            Assert.True(own.StateOrUnknown() == truth, $"{p}: {own.StateOrUnknown()}");
        }

        // most are given up, the edge being the nearest thing on the line; those that cross a face sooner ahead decide
        Assert.True(decided > 20, $"{decided} decided");
    }
}
