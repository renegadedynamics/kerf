// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Results;

/// <summary>Round faces proved apart without a mesh (decision 88205), against points taken all along what sweeps them.</summary>
public class RoundFaceTests
{
    private const int Points = 400;

    // A face of a kind chosen at random, about an axis at a place
    private static Face Made(Random random, CoordinateSystem at)
    {
        double From(double least, double most) => least + (most - least) * random.NextDouble();
        double a = From(1, 10), from = From(-10, 10), turned = random.Next(2) == 0 ? 2 * Math.PI : From(1, 6);
        (double low, double high) = (From(-1.5, 0.5), From(0.6, 1.5));
        return random.Next(4) switch
        {
            0 => new MakeFace(new Cylinder3D(at, a), 0, turned, from, from + From(0.5, 10)).Face(),
            1 => new MakeFace(new Cone3D(at, Angle.FromRadians(From(-0.6, 0.6)), a + 6), 0, turned, from / 2, from / 2 + From(0.5, 5)).Face(),
            2 => new MakeFace(new Sphere3D(at, a), 0, turned, low, high).Face(),
            _ => new MakeFace(new Torus3D(at, a + 3, From(0.5, 3)), 0, turned, 3 * low, 3 * high).Face(),
        };
    }

    // Points along what sweeps a face, as distance from an axis and place along it
    private static (double R, double Z)[] Swept(Face face, CoordinateSystem at)
    {
        var surface = new FaceSurfaceAdaptor(face);
        double u = 0.4 * surface.FirstUParameter() + 0.6 * surface.LastUParameter();
        return [.. Enumerable.Range(0, Points + 1).Select(i =>
        {
            var from = new Vector3D(at.Origin, surface.Value(u, surface.FirstVParameter() + (surface.LastVParameter() - surface.FirstVParameter()) * i / Points));
            var axis = new Vector3D(at.ZDirection);
            return (axis.Cross(from).Magnitude, axis.Dot(from));
        })];
    }

    private static bool Cross((double R, double Z)[] a, (double R, double Z)[] b)
    {
        static double Side((double R, double Z) p, (double R, double Z) q, (double R, double Z) r) => (q.R - p.R) * (r.Z - p.Z) - (q.Z - p.Z) * (r.R - p.R);
        for (int i = 1; i < a.Length; i++)
            for (int j = 1; j < b.Length; j++)
                if (Side(a[i - 1], a[i], b[j - 1]) * Side(a[i - 1], a[i], b[j]) < 0 && Side(b[j - 1], b[j], a[i - 1]) * Side(b[j - 1], b[j], a[i]) < 0)
                    return true;
        return false;
    }

    [Fact]
    public void Two_about_one_axis_are_said_to_be_apart_only_where_they_are()
    {
        var random = new Random(214);
        (int apart, int cross) = (0, 0);
        for (int n = 0; n < 1500; n++)
        {
            var axis = new Direction3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() + 0.1);
            var at = new CoordinateSystem(new Point3D(random.Next(100), 3, -7), axis);
            // The other's origin is somewhere along it, and it may point the other way
            var along = at.Origin + (10 * random.NextDouble() - 5) * new Vector3D(axis);
            Face one = Made(random, at), two = Made(random, new CoordinateSystem(along, random.Next(2) == 0 ? axis : axis.Reversed()));
            (double R, double Z)[] a = Swept(one, at), b = Swept(two, at);
            RoundFace first = RoundFace.Of(one)!, second = RoundFace.Of(two)!;
            bool clear = first.IsClearOf(second);
            Assert.Equal(clear, second.IsClearOf(first));
            if (Cross(a, b))
            {
                cross++;
                Assert.False(clear, $"{n}");
            }
            else if (a.Min(p => b.Min(q => Math.Abs(p.R - q.R) + Math.Abs(p.Z - q.Z))) > 1.5)
            {
                apart++;
                Assert.True(clear, $"{n}");
            }
        }
        Assert.True(apart > 500 && cross > 50, $"{apart} {cross}");
    }

    [Fact]
    public void Cylinders_side_by_side_or_one_within_the_other_are_apart()
    {
        Face Wall(double x, double radius, bool down = false) =>
            new MakeFace(new Cylinder3D(new CoordinateSystem(new Point3D(x, 0, 0), new Direction3D(0, 0, down ? -1 : 1)), radius), 0, 2 * Math.PI, down ? -10 : 0, down ? 0 : 10).Face();
        bool Clear(Face a, Face b) => RoundFace.Of(a)!.IsClearOf(RoundFace.Of(b)!);
        Assert.True(Clear(Wall(0, 3), Wall(5.01, 2)));
        Assert.True(Clear(Wall(0, 3), Wall(5.01, 2, down: true)));
        Assert.True(Clear(Wall(0, 5), Wall(1.9, 3)));
        Assert.False(Clear(Wall(0, 3), Wall(5, 2)));
        Assert.False(Clear(Wall(0, 3), Wall(4.9, 2)));
        Assert.False(Clear(Wall(0, 5), Wall(2.1, 3, down: true)));
        // An axis that leans
        Face leaning = new MakeFace(new Cylinder3D(new CoordinateSystem(new Point3D(5.01, 0, 0), new Direction3D(-0.01, 0, 1)), 2), 0, 2 * Math.PI, 0, 10).Face();
        Assert.False(Clear(Wall(0, 3), leaning));
    }

    // What the swept line of a round face does in a flat ring's plane, asked of many of each
    [Fact]
    public void A_flat_face_square_to_the_axis_is_said_to_be_apart_only_where_it_is()
    {
        var random = new Random(2140);
        (int apart, int cross) = (0, 0);
        for (int n = 0; n < 1500; n++)
        {
            var axis = new Direction3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() + 0.1);
            var at = new CoordinateSystem(new Point3D(random.Next(100), 3, -7), axis);
            double height = 16 * random.NextDouble() - 8, hole = random.Next(3) == 0 ? 0 : 1 + 10 * random.NextDouble(), rim = hole + 0.5 + 10 * random.NextDouble();
            var level = new CoordinateSystem(at.Origin + height * new Vector3D(axis), random.Next(2) == 0 ? axis : axis.Reversed());
            var flat = new MakeFace(new Plane3D(level), new MakeWire(new MakeEdge(new Circle3D(new Frame3D(level.Origin, level.ZDirection), rim)).Edge()).Wire());
            if (hole > 0)
            {
                flat.Add((Wire)new MakeWire(new MakeEdge(new Circle3D(new Frame3D(level.Origin, level.ZDirection), hole)).Edge()).Wire().Reversed());
            }
            Face round = Made(random, at);
            bool clear = RoundFace.Of(round)!.IsClearOf(FlatFace.Of(flat.Face(), new Plane3D(level))!);
            (double R, double Z)[] a = Swept(round, at);
            bool goesThrough = false;
            for (int i = 1; i < a.Length; i++)
            {
                double before = a[i - 1].Z - height, after = a[i].Z - height;
                if (before * after < 0)
                {
                    double r = a[i - 1].R + before / (before - after) * (a[i].R - a[i - 1].R);
                    goesThrough |= r > hole && r < rim;
                }
            }
            if (goesThrough)
            {
                cross++;
                Assert.False(clear, $"{n}");
            }
            else if (a.Min(p => Math.Max(Math.Abs(p.Z - height), Math.Max(hole - p.R, p.R - rim))) > 0.5)
            {
                apart++;
                Assert.True(clear, $"{n}");
            }
        }
        Assert.True(apart > 300 && cross > 50, $"{apart} {cross}");
    }

    [Fact]
    public void Faces_through_their_axis_and_of_other_kinds_arent_asked()
    {
        var at = new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
        Assert.Null(RoundFace.Of(new MakeFace(new Plane3D(at), 0, 1, 0, 1).Face()));
        Assert.Null(RoundFace.Of(new MakeFace(new Cone3D(at, Angle.FromRadians(0.5), 1), 0, 6, -5, -4).Face()));
        Assert.Null(RoundFace.Of(new MakeFace(new Torus3D(at, 1, 3), 0, 6, 0, 1).Face()));
    }
}
