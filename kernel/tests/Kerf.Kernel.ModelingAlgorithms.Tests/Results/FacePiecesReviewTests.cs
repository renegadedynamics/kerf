// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Results;

/// <summary>
/// Two faces that share a place inside both are never proved apart (decision 88208): of any surface, weights far from each other, a high degree,
/// periodic, over a part of its range, mirrored, turned over, far from the origin, large or small.
/// </summary>
public class FacePiecesReviewTests
{
    private readonly Random _random = new(88208);

    private double From(double least, double most) => least + (most - least) * _random.NextDouble();

    private Point3D Near(double reach) => new(From(-reach, reach), From(-reach, reach), From(-reach, reach));

    private Direction3D Way() => new(From(-1, 1), From(-1, 1), From(0.1, 1));

    private double[] Weights(int count, int how) => [.. Enumerable.Range(0, count).Select(_ => how switch { 0 => 1, 1 => From(0.2, 5), _ => Math.Pow(10, From(-6, 6)) })];

    private (double[] Knots, int[] Times, int Poles) Knots(int degree, bool periodic)
    {
        int spans = _random.Next(3, 6);
        double[] knots = new double[spans + 1];
        int[] times = new int[spans + 1];
        for (int i = 0; i <= spans; i++)
        {
            (knots[i], times[i]) = (i == 0 ? From(-5, 5) : knots[i - 1] + From(0.01, 2), _random.Next(1, degree + 1));
        }
        (times[0], times[^1]) = periodic ? (1, 1) : (degree + 1, degree + 1);
        // A periodic one needs more poles than its degree
        times[1] = periodic ? degree : times[1];
        return (knots, times, periodic ? times.Skip(1).Sum() : times.Sum() - degree - 1);
    }

    private Curve3D Curve()
    {
        int how = _random.Next(3), degree = _random.Next(4) == 0 ? _random.Next(9, 26) : _random.Next(1, 6);
        bool periodic = _random.Next(2) == 0;
        (double[] knots, int[] times, int poles) = Knots(degree, periodic);
        return _random.Next(3) == 0
            ? new EllipseCurve3D(new Ellipse3D(new Frame3D(Near(5), Way()), From(5, 9), From(0.1, 5)))
            : new BSplineCurve3D([.. Enumerable.Range(0, poles).Select(i => new Point3D(9 * Math.Cos(6.0 * i / poles), 9 * Math.Sin(6.0 * i / poles) + From(-2, 2), From(-2, 2)))], knots, times, degree, periodic, Weights(poles, how));
    }

    private Surface Free()
    {
        int how = _random.Next(3), u = _random.Next(4) == 0 ? _random.Next(9, 26) : _random.Next(1, 6), v = _random.Next(1, 6);
        bool round = _random.Next(2) == 0;
        (double[] inU, int[] timesInU, int n) = Knots(u, round);
        (double[] inV, int[] timesInV, int m) = Knots(v, false);
        var poles = new Point3D[n * m];
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < m; j++)
            {
                poles[i * m + j] = new Point3D(9 * Math.Cos(6.0 * i / n) + From(-2, 2), 20.0 * j / m + From(-2, 2), 9 * Math.Sin(6.0 * i / n));
            }
        }
        return new BSplineSurface(new Grid<Point3D>(poles, n, m), inU, inV, timesInU, timesInV, u, v, round, false, new Grid<double>(Weights(n * m, how), n, m));
    }

    // A face, over all of what it may be or a part
    private Face Next()
    {
        var at = new CoordinateSystem(new Frame3D(Near(5), Way()));
        double u = From(-7, 7), v = From(-7, 7), turn = _random.Next(3) == 0 ? 2 * Math.PI : From(0.05, 6.2), high = _random.Next(2) == 0 ? Math.PI / 2 : From(0.1, 1.5);
        int kind = _random.Next(8);
        switch (kind)
        {
            case 0:
                return new MakeFace(new PlaneSurface(at), u, u + turn, v, v + 9, 1e-7).Face();
            case 1:
                return new MakeFace(new CylindricalSurface(at, From(0.1, 9)), u, u + turn, v, v + 9, 1e-7).Face();
            case 2:
                return new MakeFace(new ConicalSurface(at, Angle.FromRadians(From(0.01, 1.5)), From(0, 9)), u, u + turn, v, v + 9, 1e-7).Face();
            case 3:
                return new MakeFace(new SphericalSurface(at, From(0.1, 9)), u, u + turn, -high, From(0, Math.PI / 2), 1e-7).Face();
            case 4:
                return new MakeFace(new ToroidalSurface(at, From(0, 9), From(0.1, 9)), u, u + turn, v, v + From(0.1, 6.2), 1e-7).Face();
        }
        Surface surface = kind == 5 ? new ExtrusionSurface(Curve(), Way()) : Free();
        (Interval inU, Interval inV) = surface.Bounds;
        double low = kind == 5 ? v : inV.Minimum, most = kind == 5 ? v + 9 : inV.Maximum;
        return _random.Next(2) == 0
            ? new MakeFace(surface, inU.Minimum, inU.Maximum, low, most, 1e-7).Face()
            : new MakeFace(surface, From(inU.Minimum, 0.5 * (inU.Minimum + inU.Maximum)), From(0.51 * inU.Maximum + 0.49 * inU.Minimum, inU.Maximum), From(low, 0.5 * (low + most)), From(0.51 * most + 0.49 * low, most), 1e-7).Face();
    }

    private Face Placed(Face face)
    {
        Shape placed = _random.Next(6) switch
        {
            0 => new Transform(face, Transform3D.Mirror(new Frame3D(Near(5), Way()))).Shape(),
            1 => ((Shape)face).MovedAsPlacement(Placement.FromTransform(Transform3D.Mirror(new Frame3D(Near(5), Way())))),
            2 => ((Shape)face).MovedAsPlacement(Placement.Translation(-1e6, 4e5, 1e6)),
            3 => new Transform(face, Transform3D.Scale(new Point3D(1, 2, 3), Math.Pow(10, From(-3, 1)))).Shape(),
            4 => ((Shape)face).Reversed(),
            _ => face,
        };
        return (Face)placed;
    }

    private Point3D Inside(Face face)
    {
        var surface = new FaceSurfaceAdaptor(face);
        // Often near an edge
        double Of(double least, double most) => _random.Next(3) switch { 0 => least + 1e-5 * (most - least), 1 => most - 1e-5 * (most - least), _ => From(least, most) };
        return surface.Value(Of(surface.FirstUParameter(), surface.LastUParameter()), Of(surface.FirstVParameter(), surface.LastVParameter()));
    }

    [Fact]
    public void Two_faces_that_share_a_place_are_never_proved_apart()
    {
        Face[] faces = [.. Enumerable.Range(0, 90).Select(_ => Next())];
        for (int i = 0; i < 3000; i++)
        {
            Face one = Placed(faces[_random.Next(faces.Length)]), other = Placed(faces[_random.Next(faces.Length)]);
            other = (Face)((Shape)other).MovedAsPlacement(Placement.Translation(new Vector3D(Inside(other), Inside(one))));
            FacePieces? a = FacePieces.Of(one), b = FacePieces.Of(other);
            Assert.True(a is not null && b is not null, $"{i}");
            long work = 0;
            Assert.False(a.IsClearOf(b, ref work), $"{i} {new FaceSurfaceAdaptor(one).GetType()} {new FaceSurfaceAdaptor(other).GetType()}");
        }
    }
}
