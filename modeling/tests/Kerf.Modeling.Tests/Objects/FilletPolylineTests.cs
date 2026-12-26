// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Objects;

using Kerf.Modeling;

/// <summary>
/// A <see cref="FilletPolyline"/> whose rounds meet joins them with no line between, and one whose rounds overlap is refused,
/// naming the side and the largest radius that fits (decision 86905, issue 252): radii from just past half a side to the
/// whole of it gave a path that turned straight back on itself, and exactly half was refused.
/// </summary>
public class FilletPolylineTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static readonly Point3D[] Handle = [P(0, 0, 0), P(0, 0, 30), P(20, 0, 30), P(20, 0, 0)];

    private static readonly Point3D[] Square = [P(0, 0), P(10, 0), P(10, 10), P(0, 10)];

    // Each piece starts where the last ended, and goes on the way it went
    private static void IsSmooth(FilletPolyline path, bool close)
    {
        var edges = path.Edges().ToList();
        Assert.Equal(close, path.Wires()[0].IsClosed);
        for (int i = 0; i < edges.Count - (close ? 0 : 1); i++)
        {
            Edge one = edges[i], next = edges[(i + 1) % edges.Count];
            Assert.True(one.PositionAt(1).DistanceTo(next.PositionAt(0)) < 1e-6);
            Assert.True(one.TangentAt(1).Dot(next.TangentAt(0)) > 0.999999);
        }
    }

    [Theory]
    [InlineData(5.0, 5)]
    [InlineData(9.99, 5)]
    [InlineData(10.0, 4)]
    public void RoundsThatFitOrMeet(double radius, int edges)
    {
        var path = new FilletPolyline(Handle, radius);
        Assert.Equal(edges, path.Edges().Count);
        Assert.Equal(80 - 4 * radius + Math.PI * radius, path.Length, 6);
        IsSmooth(path, close: false);
    }

    [Theory]
    [InlineData(10.01)]
    [InlineData(12.0)]
    [InlineData(20.0)]
    [InlineData(21.0)]
    public void RoundsThatOverlapAreRefused(double radius)
    {
        var made = FilletPolyline.Make(Handle, radius);
        Assert.True(made.IsFailure);
        Assert.Equal(ModelingDiagnostics.FilletFailed, made.Error!.Code);
        Assert.Contains("(0, 0, 30) to (20, 0, 30)", made.Error!.Message);
        Assert.Contains("largest radius that fits the whole path is 10.", made.Error!.Message);
    }

    private static void TheRadiusSaidBuilds(Result<FilletPolyline> refused, Func<double, Result<FilletPolyline>> with)
    {
        Assert.True(refused.IsFailure);
        const string before = "fits the whole path is ";
        string said = refused.Error!.Message[(refused.Error.Message.IndexOf(before, StringComparison.Ordinal) + before.Length)..].TrimEnd('.');
        var built = with(double.Parse(said, System.Globalization.CultureInfo.InvariantCulture));
        Assert.True(built.IsSuccess, $"{refused.Error.Message} But: {built.Error?.Message}");
    }

    // The radius named was rounded to one that left a line shorter than the tolerance, and was refused in its turn, naming itself
    [Fact]
    public void TheRadiusARefusalNamesBuilds()
    {
        Point3D[] path = [P(0, 1), P(0, 0), P(0.2, 0), P(-0.8, 1)];
        TheRadiusSaidBuilds(FilletPolyline.Make(path, 0.06), r => FilletPolyline.Make(path, r));

        var random = new Random(3);
        int named = 0;
        for (int k = 0; k < 300; k++)
        {
            Point3D[] p = [.. Enumerable.Range(0, 5).Select(_ => P(10 * random.NextDouble(), 10 * random.NextDouble()))];
            double[] radii = [.. Enumerable.Range(0, 3).Select(_ => 0.2 + 4 * random.NextDouble())];
            if (FilletPolyline.Make(p, radii) is not { IsFailure: true } refused)
                continue;
            string message = refused.Error!.Message;
            var parts = System.Text.RegularExpressions.Regex.Matches(message[message.IndexOf(". ", StringComparison.Ordinal)..], @"([\d.E-]+) at \(([^)]*)\)");
            if (System.Text.RegularExpressions.Regex.Match(message, @"fit at ([\d.E-]+) times") is { Success: true } times)
            {
                double part = double.Parse(times.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture);
                Assert.True(FilletPolyline.Make(p, [.. radii.Select(r => r * part)]).IsSuccess, message);
                named++;
            }
            foreach (System.Text.RegularExpressions.Match one in parts)
            {
                int corner = Enumerable.Range(1, 3).Single(i => Kerf.Modeling.Formatting.Point(p[i]) == $"({one.Groups[2].Value})");
                double[] changed = [.. radii];
                changed[corner - 1] = double.Parse(one.Groups[1].Value, System.Globalization.CultureInfo.InvariantCulture);
                Assert.True(FilletPolyline.Make(p, changed).IsSuccess, message);
                named++;
            }
        }
        Assert.True(named > 100, $"{named} figures");
    }

    [Fact]
    public void EachCornersOwnRadius()
    {
        var path = new FilletPolyline(Handle, [5, 15]);
        Assert.Equal(4, path.Edges().Count);
        Assert.Equal(80 - 40 + 10 * Math.PI, path.Length, 6);
        IsSmooth(path, close: false);

        var made = FilletPolyline.Make(Handle, [5, 16]);
        Assert.True(made.IsFailure);
        Assert.Contains("is 4 at (0, 0, 30)", made.Error!.Message);
        Assert.Contains("15 at (20, 0, 30)", made.Error!.Message);
    }

    [Fact]
    public void AClosedPathOfRoundsAlone()
    {
        var circle = new FilletPolyline(Square, 5, close: true);
        Assert.Equal(4, circle.Edges().Count);
        Assert.Equal(10 * Math.PI, circle.Length, 6);
        IsSmooth(circle, close: true);
        Assert.Contains("is 5.", FilletPolyline.Make(Square, 5.2, close: true).Error!.Message);
    }

    [Fact]
    public void ARoundThatUsesUpAnEndSide()
    {
        var quarter = new FilletPolyline([P(0, 0), P(10, 0), P(10, 10)], 10);
        Assert.Single(quarter.Edges());
        Assert.Equal(5 * Math.PI, quarter.Length, 6);
        var hook = new FilletPolyline([P(0, 0), P(0, 10), P(30, 10), P(30, -20)], 10);
        Assert.Equal(4, hook.Edges().Count);
        IsSmooth(hook, close: false);
        Assert.Contains("(0, 0, 0) to (10, 0, 0)", FilletPolyline.Make([P(0, 0), P(10, 0), P(10, 30)], 10.5).Error!.Message);
    }

    [Fact]
    public void PointsStraightOnHaveNoCorner()
    {
        var path = new FilletPolyline([P(0, 0), P(10, 0), P(20, 0), P(20, 20)], 5);
        Assert.Equal(40 - 10 + 2.5 * Math.PI, path.Length, 6);
        IsSmooth(path, close: false);
        // The round would run past the point before it
        Assert.True(FilletPolyline.Make([P(0, 0), P(10, 0), P(12, 0), P(12, 20)], 5).IsFailure);
        Assert.True(FilletPolyline.Make([P(0, 0), P(10, 0), P(5, 0)], 1).IsFailure);
    }

    [Theory]
    [InlineData(double.NaN)]
    [InlineData(double.PositiveInfinity)]
    [InlineData(-1.0)]
    public void ARadiusThatIsNoSizeIsAnArgument(double radius) =>
        KerfAssert.Throws<ArgumentException>(() => new FilletPolyline(Handle, radius));

    // Paths in the plane and in space, corners of any angle, against the length by formula, at the largest radius that fits and past it
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void AnyAngle(bool close)
    {
        var random = new Random(86905);
        for (int k = 0; k < 150; k++)
        {
            int n = 3 + random.Next(4);
            bool flat = random.Next(2) == 0;
            Point3D[] p = [.. Enumerable.Range(0, n).Select(_ => P(20 * random.NextDouble(), 20 * random.NextDouble(), flat ? 0 : 20 * random.NextDouble()))];
            var turn = new double[n];
            for (int i = close ? 0 : 1; i < (close ? n : n - 1); i++)
            {
                Vector3D before = p[i] - p[(i - 1 + n) % n], after = p[(i + 1) % n] - p[i];
                turn[i] = Math.Atan2(before.Cross(after).Magnitude, before.Dot(after));
            }
            double sides = 0, largest = double.MaxValue;
            for (int i = 0; i < (close ? n : n - 1); i++)
            {
                double side = (p[(i + 1) % n] - p[i]).Magnitude;
                sides += side;
                largest = Math.Min(largest, side / (Math.Tan(turn[i] / 2) + Math.Tan(turn[(i + 1) % n] / 2)));
            }
            if (largest < 1e-3)
            {
                continue;
            }
            foreach (double part in new[] { 0.4, 1.0 })
            {
                double radius = part * largest;
                var path = new FilletPolyline(p, radius, close);
                Assert.Equal(sides + turn.Sum(t => radius * (t - 2 * Math.Tan(t / 2))), path.Length, 5);
                IsSmooth(path, close);
            }
            TheRadiusSaidBuilds(FilletPolyline.Make(p, 1.001 * largest, close), r => FilletPolyline.Make(p, r, close));
            TheRadiusSaidBuilds(FilletPolyline.Make(p, 1.7 * largest, close), r => FilletPolyline.Make(p, r, close));
        }
    }

    // The kin (decision 86906): a rectangle's corners rounded or cut on a wire and on a sketch meet at half its width and are
    // refused past it, and its offset by half its width, a line there and back that passed for a closed curve, closes up
    [Fact]
    public void TheKinDoNotDoubleBack()
    {
        var curve = new Curve([new Polyline([P(0, 0), P(10, 0), P(10, 30), P(0, 30)], close: true)]);
        Assert.Equal(40 + 10 * Math.PI, curve.Fillet2D(curve.Vertices(), 5).Edges().Sum(e => e.Length), 6);
        Assert.Equal(40 + 20 * Math.Sqrt(2), curve.Chamfer2D(curve.Vertices(), 5).Edges().Sum(e => e.Length), 6);
        Assert.ThrowsAny<Exception>(() => curve.Fillet2D(curve.Vertices(), 5.01));
        Assert.ThrowsAny<Exception>(() => curve.Chamfer2D(curve.Vertices(), 5.01));
        Assert.Equal(4, ((IShape1D)curve.Offset2D(-4.999)).Edges().Count);
        Assert.Contains("closes up", Assert.ThrowsAny<Exception>(() => curve.Offset2D(-5)).Message);
    }
}
