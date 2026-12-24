// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// Decision 78002: a line's crossings with a face on a surface of revolution or extrusion, found along its swept curve
/// (<see cref="SweptProof"/>). Judged without the kernel's intersectors: the side of a point is read from a polygon of the
/// closed curve, round the axis or along the sweep.
/// </summary>
public class SweptProofTests
{
    // A face on the surface whose pcurves are the rectangle [u0, u1] x [v0, v1]
    private static Face Rect(Surface s, double u0, double u1, double v0, double v1)
    {
        var w = new MakeWire();
        (Point2D a, Point2D b)[] sides = [(new(u0, v0), new(u1, v0)), (new(u1, v0), new(u1, v1)), (new(u1, v1), new(u0, v1)), (new(u0, v1), new(u0, v0))];
        foreach (var (a, b) in sides)
        {
            var d = new Vector2D(a, b);
            w.Add(new MakeEdge(new LineCurve2D(a, new Direction2D(d.X, d.Y)), s, 0.0, d.Magnitude).InternalEdge());
        }

        Face f = new MakeFace(s, w.InternalWire()).InternalFace();
        Kerf.Engine.Construction.Library.BrepLibrary.BuildCurves3d(f);
        return f;
    }

    // A closed curve in the plane y = 0 round (5, 0, 0): a circle, an ellipse, or a periodic B-spline
    private static Curve3D Profile(string kind)
    {
        var frame = new Frame3D(new Point3D(5, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0));
        switch (kind)
        {
            case "circle":
                return new CircleCurve3D(frame, 2);
            case "ellipse":
                return new EllipseCurve3D(frame, 3, 1);
            default:
                var poles = new Point3D[8];
                for (int i = 0; i < 8; i++)
                {
                    double a = i * Math.PI / 4, r = i % 2 == 0 ? 3.2 : 1.4;
                    poles[i] = new Point3D(5 + (r * Math.Cos(a)), 0, r * Math.Sin(a));
                }

                return new BSplineCurve3D(poles, [0, 1, 2, 3, 4, 5, 6, 7, 8], [1, 1, 1, 1, 1, 1, 1, 1, 1], 3, true);
        }
    }

    private static (double X, double Z)[] Polygon(Curve3D curve)
    {
        const int n = 20000;
        var polygon = new (double, double)[n];
        for (int i = 0; i < n; i++)
        {
            Point3D p = curve.Value(curve.FirstParameter + ((curve.LastParameter - curve.FirstParameter) * i / n));
            polygon[i] = (p.X, p.Z);
        }

        return polygon;
    }

    private static bool Inside((double X, double Z)[] polygon, double x, double z)
    {
        bool inside = false;
        for (int i = 0, j = polygon.Length - 1; i < polygon.Length; j = i++)
        {
            if ((polygon[i].Z > z) != (polygon[j].Z > z)
                && x < ((polygon[j].X - polygon[i].X) * (z - polygon[i].Z) / (polygon[j].Z - polygon[i].Z)) + polygon[i].X)
            {
                inside = !inside;
            }
        }

        return inside;
    }

    [Theory]
    [InlineData("circle", true)]
    [InlineData("ellipse", true)]
    [InlineData("spline", true)]
    [InlineData("circle", false)]
    [InlineData("ellipse", false)]
    [InlineData("spline", false)]
    public void Random_lines_cross_where_the_profile_says(string kind, bool revolved)
    {
        Curve3D profile = Profile(kind);
        (double X, double Z)[] polygon = Polygon(profile);
        double first = profile.FirstParameter, last = profile.LastParameter;
        Surface surface = revolved ? new RevolutionSurface(profile, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)))
            : new ExtrusionSurface(profile, new Direction3D(0, 1, 0));
        Face face = revolved ? Rect(surface, 0, 2 * Math.PI, first, last) : Rect(surface, first, last, -50, 50);
        Placement placement = Placement.At(new Point3D(3, -2, 7));
        Shape moved = ((Shape)face).Moved(placement);
        SweptProof proof = Assert.IsType<SweptProof>(SweptProof.Of(ShapeCastsFace(moved)));

        bool In(in Point3D p) => revolved ? Inside(polygon, Math.Sqrt((p.X * p.X) + (p.Y * p.Y)), p.Z) : Inside(polygon, p.X, p.Z);
        var random = new Random(78002);
        int settled = 0, crossings = 0;
        const int lines = 60;
        for (int i = 0; i < lines; i++)
        {
            // every fourth line square to the axis or the sweep, every fourth along x or nearly
            double Away() => (random.NextDouble() * 16) - 8;
            var from = new Point3D(Away(), Away(), (random.NextDouble() * 6) - 3);
            var along = new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, i % 4 == 0 ? 0 : i % 4 == 1 ? 1e-4 : random.NextDouble() - 0.5);
            var direction = new Direction3D(along.X, along.Y, along.Z);
            var line = new Line3D(from.Transformed(placement.Transform), direction);
            var found = new List<RayProof.Crossing>();
            if (proof.Crossings(line, -20, 20, found) is not RayProof.Outcome.Proved)
            {
                continue;
            }

            settled++;
            crossings += found.Count;
            Point3D At(double w) => from.Translated(new Vector3D(direction) * w);
            found.Sort((a, b) => a.W.CompareTo(b.W));
            foreach (RayProof.Crossing crossing in found)
            {
                Assert.True(surface.Value(crossing.U, crossing.V).DistanceTo(At(crossing.W)) < 1e-9, $"line {i} at {crossing.W}: off the surface");
            }

            // between one crossing and the next nothing changes, and across each the side does
            // (a line along an extrusion may start inside)
            bool startsInside = In(At(-20));
            double[] ends = [-20, .. found.Select(c => c.W), 20];
            for (int k = 0; k + 1 < ends.Length; k++)
            {
                double low = ends[k], high = ends[k + 1];
                if (high - low < 1e-4)
                {
                    continue;
                }

                bool inside = In(At((low + high) / 2));
                Assert.Equal((k % 2 == 1) != startsInside, inside);
                for (int q = 1; q < 40; q++)
                {
                    double w = low + ((high - low) * q / 40);
                    Assert.True(w - low < 1e-4 || high - w < 1e-4 || In(At(w)) == inside, $"line {i}: a crossing missed between {low} and {high}");
                }
            }
        }

        Assert.True(settled >= lines - 3, $"only {settled} of {lines} lines settled");
        Assert.True(crossings > lines / 2, $"{crossings} crossings");
    }

    private static Face ShapeCastsFace(Shape shape) => shape.AllFaces().Single();

    [Fact]
    public void Both_walls_of_a_bore_a_ten_thousandth_in_radius_are_found()
    {
        // bug32424's fault: the polyhedron's intersector found the far wall and not the near one
        var bore = new CircleCurve3D(new Frame3D(new Point3D(5, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 1e-4);
        Face face = Rect(new RevolutionSurface(bore, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 0, 2 * Math.PI, 0, 2 * Math.PI);
        SweptProof proof = Assert.IsType<SweptProof>(SweptProof.Of(face));
        var found = new List<RayProof.Crossing>();
        Assert.Equal(RayProof.Outcome.Proved, proof.Crossings(new Line3D(new Point3D(5.00002, 0, -1), new Direction3D(0, 0, 1)), 0, 3, found));
        double half = Math.Sqrt(1e-8 - 4e-10);
        Assert.Equal([1 - half, 1 + half], found.Select(c => c.W).Order(), (a, b) => Math.Abs(a - b) < 1e-10);
        Assert.NotEqual(found[0].Leaving, found[1].Leaving);
    }

    [Fact]
    public void A_line_that_touches_or_lies_in_the_surface_is_not_settled()
    {
        var axis = new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
        Face torus = Rect(new RevolutionSurface(Profile("circle"), axis), 0, 2 * Math.PI, 0, 2 * Math.PI);
        SweptProof proof = Assert.IsType<SweptProof>(SweptProof.Of(torus));
        // along y at the torus's outer equator, and along x over its top
        Assert.Equal(RayProof.Outcome.Unproved, proof.Crossings(new Line3D(new Point3D(7, -9, 0), new Direction3D(0, 1, 0)), 0, 20, []));
        Assert.Equal(RayProof.Outcome.Unproved, proof.Crossings(new Line3D(new Point3D(-9, 0, 2), new Direction3D(1, 0, 0)), 0, 20, []));
        // clear of the touch, or short of it
        Assert.Equal(RayProof.Outcome.Proved, proof.Crossings(new Line3D(new Point3D(7, -9, 0), new Direction3D(0, 1, 0)), 0, 5, []));
        Assert.Equal(RayProof.Outcome.Proved, proof.Crossings(new Line3D(new Point3D(7.001, -9, 0), new Direction3D(0, 1, 0)), 0, 20, []));

        // a line along an extrusion, in it and clear of it
        Face wall = Rect(new ExtrusionSurface(Profile("circle"), new Direction3D(0, 1, 0)), 0, 2 * Math.PI, 0, 4);
        SweptProof along = Assert.IsType<SweptProof>(SweptProof.Of(wall));
        Assert.Equal(RayProof.Outcome.Unproved, along.Crossings(new Line3D(new Point3D(7, -9, 0), new Direction3D(0, 1, 0)), 0, 20, []));
        var found = new List<RayProof.Crossing>();
        Assert.Equal(RayProof.Outcome.Proved, along.Crossings(new Line3D(new Point3D(5, -9, 0), new Direction3D(0, 1, 0)), 0, 20, found));
        Assert.Empty(found);
    }
}
