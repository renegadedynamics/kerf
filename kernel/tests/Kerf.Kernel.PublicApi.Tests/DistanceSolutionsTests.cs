// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// A distance's <c>Solutions</c> hold each place the minimum is reached (decision 2643, OCCT #305): two edges on
/// curves whose distance has more than one minimum, at 0 (crossings and touches) and above it. Every curve here goes
/// to the curve–curve global search (an offset curve's or an ellipse's), where OCCT's search can step past a minimum.
/// </summary>
public class DistanceSolutionsTests
{
    private const double Tol = 1e-7;
    private static readonly Direction3D Z = new(0, 0, 1);

    // OCCT #305's curves: an arc of an ellipse made as the issue's GC_MakeEllipse and GC_MakeArcOfEllipse make it, offset
    // by 1.358370 in the plane
    private static Curve3D OffsetEllipseArc(Point3D centre, double angle, double major, double minor, double u1, double u2)
    {
        Frame3D frame = new Frame3D(centre, Z).Rotated(new Axis3D(centre, Z), Angle.FromRadians(angle));
        TrimmedCurve3D arc = GeometryOperations.Arc(new Ellipse3D(frame, major, minor), Angle.FromRadians(u1), Angle.FromRadians(u2)).Value;
        return new OffsetCurve3D(arc, 1.358370, Z);
    }

    private static Curve3D Issue305A() =>
        OffsetEllipseArc(new Point3D(-10.1267, -3.83438, 0), 3.05018, 3.28231, 3.22419, 3.74954, 8.81587);

    private static Curve3D Issue305B() =>
        OffsetEllipseArc(new Point3D(-4.28788, -4.29777, 0), 0.179513, 3.7124, 3.54058, 3.42763, 8.6199);

    // An arc of the circle of radius r about (cx, 0, 0) offset outwards by d: an arc of radius r + d, as an offset curve
    private static Curve3D OffsetCircleArc(double cx, double r, double d, double u1, double u2) =>
        new OffsetCurve3D(GeometryOperations.Arc(new Circle3D(new Frame3D(new Point3D(cx, 0, 0), Z), r), Angle.FromRadians(u1), Angle.FromRadians(u2)).Value, d, Z);

    // An arc of the ellipse about the origin with its major radius a along X and its minor radius b along Y
    private static Curve3D EllipseArc(double a, double b, double u1, double u2) =>
        GeometryOperations.Arc(new Ellipse3D(new Frame3D(new Point3D(0, 0, 0), Z), a, b), Angle.FromRadians(u1), Angle.FromRadians(u2)).Value;

    private static DistanceResult Distance(Curve3D a, Curve3D b) =>
        Edge.FromCurve(a).Value.Distance(Edge.FromCurve(b).Value).Value;

    private static void AssertNear(Point3D expected, Point3D actual, double tolerance = Tol) =>
        Assert.True(new Vector3D(expected, actual).Magnitude < tolerance, $"{actual} isn't {expected}");

    // Each expected pair of points is a solution's on the edges' insides, in any order, and every solution is one of them
    private static void AssertSolutions(DistanceResult distance, params (Point3D OnA, Point3D OnB)[] expected) =>
        AssertSolutions(distance, ClosestFeatureKind.Edge, expected);

    private static void AssertSolutions(DistanceResult distance, ClosestFeatureKind support,
        params (Point3D OnA, Point3D OnB)[] expected)
    {
        Assert.Equal(expected.Length, distance.Solutions.Length);
        foreach ((Point3D onA, Point3D onB) in expected)
        {
            DistanceSolution solution = Assert.Single(distance.Solutions,
                s => new Vector3D(onA, s.PointOnA).Magnitude < Tol && new Vector3D(onB, s.PointOnB).Magnitude < Tol);
            Assert.Equal(support, solution.FeatureKindA);
            Assert.Equal(support, solution.FeatureKindB);
        }
    }

    [Fact]
    public void Two_offset_ellipse_arcs_that_cross_twice_give_both_crossings()
    {
        // OCCT #305: GeomAPI_ExtremaCurveCurve and the distance between edges on these curves found the crossing at the
        // bottom, (-7.846, -7.831), and not the one at the top, near (-7.1, -0.5)
        Curve3D a = Issue305A(), b = Issue305B();
        DistanceResult distance = Distance(a, b);
        Assert.True(distance.Value < 1e-9);
        Assert.Equal(2, distance.Solutions.Length);
        foreach (DistanceSolution solution in distance.Solutions)
        {
            AssertNear(solution.PointOnA, solution.PointOnB, 1e-9);
        }

        // The one found before comes first, as before (OCCT's point to the last digit)
        AssertNear(new Point3D(-7.845690560378543, -7.830647024529389, 0), distance.Solutions[0].PointOnA, 1e-12);
        Assert.Equal(8.46060153031102, distance.Solutions[0].ParametersA.X, 1e-12);
        Assert.Equal(3.7539955662574753, distance.Solutions[0].ParametersB.X, 1e-12);

        // The other, at the top: between the issue's samples 3.749540 and 4.256173 of the first curve and 8.100673 and
        // 8.619900 of the second, where its printout shows the curves cross
        DistanceSolution top = distance.Solutions[1];
        Assert.InRange(top.ParametersA.X, 3.749540, 4.256173);
        Assert.InRange(top.ParametersB.X, 8.100673, 8.619900);
        AssertNear(new Point3D(-7.176940, -0.303191, 0), top.PointOnA, 1e-6);

        // Each is a crossing the planar intersection of the same curves, a different algorithm, finds
        Plane3D plane = new(new Point3D(0, 0, 0), Z);
        var hits = a.ToCurve2D(plane).Value.Intersect(b.ToCurve2D(plane).Value).Value;
        Assert.Equal(2, hits.Length);
        foreach (DistanceSolution solution in distance.Solutions)
        {
            Assert.Contains(hits, h => new Vector2D(h.Point, new Point2D(solution.PointOnA.X, solution.PointOnA.Y)).Magnitude < 1e-7);
        }
    }

    [Fact]
    public void Arcs_that_cross_or_touch_more_than_once_give_each_place()
    {
        double t = 2 * Math.PI;

        // Two arcs of radius 2 about (0, 0) and (3, 0) cross at (1.5, ±√(4 - 1.5²)); OCCT found one
        double y = Math.Sqrt(4 - 1.5 * 1.5);
        DistanceResult twoCircles = Distance(OffsetCircleArc(0, 1.5, 0.5, -1.5, 1.5),
            OffsetCircleArc(3, 1.5, 0.5, Math.PI - 1.5, Math.PI + 1.5));
        Assert.True(twoCircles.Value < 1e-9);
        AssertSolutions(twoCircles, (new Point3D(1.5, y, 0), new Point3D(1.5, y, 0)),
            (new Point3D(1.5, -y, 0), new Point3D(1.5, -y, 0)));

        // A circle of radius 2 and the ellipse x²/9 + y²/2.25 = 1 cross where x² = 7/3 and y² = 5/3; OCCT found two of the
        // four
        double x = Math.Sqrt(7.0 / 3), z = Math.Sqrt(5.0 / 3);
        DistanceResult four = Distance(OffsetCircleArc(0, 1.5, 0.5, 0.2, t - 0.2), EllipseArc(3, 1.5, 0.2, t - 0.2));
        Assert.True(four.Value < 1e-9);
        AssertSolutions(four, (new Point3D(x, z, 0), new Point3D(x, z, 0)), (new Point3D(x, -z, 0), new Point3D(x, -z, 0)),
            (new Point3D(-x, z, 0), new Point3D(-x, z, 0)), (new Point3D(-x, -z, 0), new Point3D(-x, -z, 0)));

        // A circle of radius 3 inside the ellipse with radii 4 and 3 touches it at (0, ±3), tangent there; OCCT found
        // one
        DistanceResult touching = Distance(OffsetCircleArc(0, 2.5, 0.5, 0.2, t - 0.2), EllipseArc(4, 3, 0.2, t - 0.2));
        Assert.True(touching.Value < 1e-9);
        AssertSolutions(touching, (new Point3D(0, 3, 0), new Point3D(0, 3, 0)), (new Point3D(0, -3, 0), new Point3D(0, -3, 0)));
    }

    [Fact]
    public void Arcs_apart_give_each_nearest_place()
    {
        double t = 2 * Math.PI;

        // A circle of radius 2 inside the ellipse with radii 4 and 3, both about the origin: nearest at (0, ±2) and
        // (0, ±3), 1 apart (the ellipse's nearest points to its centre are its minor vertices). OCCT found both
        DistanceResult inside = Distance(OffsetCircleArc(0, 1.5, 0.5, 0.2, t - 0.2), EllipseArc(4, 3, 0.2, t - 0.2));
        Assert.Equal(1, inside.Value, 1e-9);
        AssertSolutions(inside, (new Point3D(0, 2, 0), new Point3D(0, 3, 0)), (new Point3D(0, -2, 0), new Point3D(0, -3, 0)));

        // The same with a circle of radius 2.99: 0.01 apart
        DistanceResult close = Distance(OffsetCircleArc(0, 2.49, 0.5, 0.2, t - 0.2), EllipseArc(4, 3, 0.2, t - 0.2));
        Assert.Equal(0.01, close.Value, 1e-9);
        AssertSolutions(close, (new Point3D(0, 2.99, 0), new Point3D(0, 3, 0)), (new Point3D(0, -2.99, 0), new Point3D(0, -3, 0)));
    }

    [Fact]
    public void Concentric_arcs_keep_their_ends_as_the_solutions()
    {
        // Arcs of radius 2 and 3 about the origin over the same angles, 0.2 to 1.2: the distance is 1 all along, and the
        // solutions are the arcs' ends, as OCCT gives them, not points between
        DistanceResult parallel = Distance(OffsetCircleArc(0, 1.5, 0.5, 0.2, 1.2), OffsetCircleArc(0, 2.5, 0.5, 0.2, 1.2));
        Assert.Equal(1, parallel.Value, 1e-9);
        AssertSolutions(parallel, ClosestFeatureKind.Vertex,
            (new Point3D(2 * Math.Cos(0.2), 2 * Math.Sin(0.2), 0), new Point3D(3 * Math.Cos(0.2), 3 * Math.Sin(0.2), 0)),
            (new Point3D(2 * Math.Cos(1.2), 2 * Math.Sin(1.2), 0), new Point3D(3 * Math.Cos(1.2), 3 * Math.Sin(1.2), 0)));
    }
}
