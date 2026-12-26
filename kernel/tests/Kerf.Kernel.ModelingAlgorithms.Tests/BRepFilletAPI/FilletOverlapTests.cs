// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// The rounds at the feet of two bosses, or at the mouths of two holes, that overlap (lane FOF, decisions 87101 to 87104): their union, whichever is made
/// first and in one call or two, or a failure that says they overlap. Never the two whole, with what they share in the volume twice, and never the ball
/// of the later one rolled on up the other. The union is worked out here without Kerf's fillets of the pair, by columns.
/// </summary>
public class FilletOverlapTests
{
    private const double X = 60, Y = 45, Top = 10;

    private static readonly MassOptions Precise = new() { Tolerance = 1e-9 };

    // A boss, or a hole, on a plate of 120 x 90 x 10: round (o), a cone whose sides lean in by Turn (c), a square of half side Size (q), or a slot of
    // that radius and half length (s), turned; and its fillet's radius
    private readonly record struct Block(char Kind, double Size, double AtX, double AtY, double Turn, double Radius)
    {
        public static Block Parse(string text)
        {
            string[] p = text.Split(',');
            double At(int i) => double.Parse(p[i], CultureInfo.InvariantCulture);
            return new Block(p[0][0], At(1), At(2), At(3), At(4), At(5));
        }

        // How far a place on the plate is from the outline of the foot, less than nought inside
        public double Off(double x, double y)
        {
            double dx = x - AtX, dy = y - AtY;
            if (Kind is 'o' or 'c')
            {
                return Math.Sqrt(dx * dx + dy * dy) - Size;
            }
            double across = Math.Abs(dx * Math.Cos(Turn) + dy * Math.Sin(Turn)) - (Kind == 'q' ? Size : 0);
            double along = Math.Abs(-dx * Math.Sin(Turn) + dy * Math.Cos(Turn)) - Size;
            return (across < 0 || along < 0 ? Math.Max(across, along) : Math.Sqrt(across * across + along * along)) is var off && Kind == 'q' ? off
                : (along < 0 ? across : Math.Sqrt(across * across + along * along)) - Size;
        }

        private double Lean => Kind == 'c' ? Turn : 0;

        // How far off the foot the round's edge on the plate is
        public double Reach => Radius / Math.Tan((Math.PI / 2 + Lean) / 2);

        // The round's height over a place, or its depth beside a hole
        public double Height(double x, double y)
        {
            double off = Off(x, y);
            return off < -Reach * Math.Sin(Lean) || off >= Reach ? 0 : Radius - Math.Sqrt(Math.Max(0, Radius * Radius - (off - Reach) * (off - Reach)));
        }

        public Shape Solid(double from, double to)
        {
            double size = Size, turn = Turn, x = AtX, y = AtY;
            Shape Round(double along) => Topology.Solid.Cylinder(size, to - from, new Frame3D(new Point3D(x - along * Math.Sin(turn), y + along * Math.Cos(turn), from), Direction3D.D.Z)).Value.Shape;
            if (Kind == 'o')
            {
                return Round(0);
            }
            if (Kind == 'c')
            {
                return Topology.Solid.Cone(size + (Top - from) * Math.Tan(turn), size - (to - Top) * Math.Tan(turn), to - from, new Frame3D(new Point3D(x, y, from), Direction3D.D.Z)).Value.Shape;
            }
            Shape square = Topology.Solid.Box(new Point3D(-size, -size, from), new Point3D(size, size, to)).Value.Shape
                .Moved(Placement.Rotation(new Axis3D(new Point3D(0, 0, 0), Direction3D.D.Z), Angle.FromRadians(turn))).Moved(Placement.Translation(new Vector3D(x, y, 0)));
            return Kind == 'q' ? square : square.Fuse(Round(-size)).Value.Shape.Fuse(Round(size)).Value.Shape.Simplify().Value.Shape;
        }
    }

    private sealed record Pair(bool Holes, Block One, Block Two, double Scale)
    {
        // boss|hole;kind,size,x,y,turn,radius;kind,...;scale
        public static Pair Parse(string text)
        {
            string[] p = text.Split(';');
            return new Pair(p[0] == "hole", Block.Parse(p[1]), Block.Parse(p[2]), double.Parse(p[3], CultureInfo.InvariantCulture));
        }

        public Shape Bare()
        {
            Shape plate = Solid.Box(new Point3D(-X, -Y, 0), new Point3D(X, Y, Top)).Value.Shape;
            foreach (Block block in new[] { One, Two })
            {
                plate = (Holes ? plate.Cut(block.Solid(-1, 11)) : plate.Fuse(block.Solid(9, 24))).Value.Shape;
            }
            plate = plate.Simplify().Value.Shape.AllSolids()[0];
            return Scale == 1 ? plate : plate.Scaled(Scale, new Point3D(0, 0, 0)).Value.Shape;
        }

        // What is left of a block's edge at the plate's top
        public EdgeFillet[] Edges(Shape part, Block block) =>
            [.. part.AllEdges().Where(e => !Tool.Degenerated(e) && Enumerable.Range(0, 5).All(i => At(e, i / 4.0) is var p
                    && Math.Abs(p.Z / Scale - Top) < 1e-5 && Math.Abs(block.Off(p.X / Scale, p.Y / Scale)) < 1e-5))
                .Distinct().Select(e => new EdgeFillet(e, block.Radius * Scale))];

        // The volume of both rounds, in the part's own units before it's scaled: each alone, less what they share
        public double Union(Shape bare)
        {
            double each = new[] { One, Two }.Sum(b => bare.Fillet(Edges(bare, b)).Value.Shape.IntegrateVolume(Precise).Value - bare.IntegrateVolume(Precise).Value) / Math.Pow(Scale, 3);
            return Math.Abs(each) - Shared();
        }

        public double Shared()
        {
            double x0 = -X, x1 = X, y0 = -Y, y1 = Y;
            for (int pass = 0; pass < 6; pass++)
            {
                const int n = 400;
                double dx = (x1 - x0) / n, dy = (y1 - y0) / n, a0 = X, a1 = -X, b0 = Y, b1 = -Y, near = dx + dy;
                for (int i = 0; i < n; i++)
                {
                    for (int j = 0; j < n; j++)
                    {
                        double x = x0 + (i + 0.5) * dx, y = y0 + (j + 0.5) * dy;
                        if (One.Off(x, y) < One.Reach + near && Two.Off(x, y) < Two.Reach + near)
                        {
                            (a0, a1, b0, b1) = (Math.Min(a0, x), Math.Max(a1, x), Math.Min(b0, y), Math.Max(b1, y));
                        }
                    }
                }
                (x0, x1, y0, y1) = (Math.Max(-X, a0 - dx), Math.Min(X, a1 + dx), Math.Max(-Y, b0 - dy), Math.Min(Y, b1 + dy));
            }
            const int columns = 1200;
            double sum = 0;
            for (int i = 0; i < columns; i++)
            {
                for (int j = 0; j < columns; j++)
                {
                    double x = x0 + (i + 0.5) * (x1 - x0) / columns, y = y0 + (j + 0.5) * (y1 - y0) / columns;
                    sum += Math.Min(One.Height(x, y), Two.Height(x, y));
                }
            }
            return sum * (x1 - x0) * (y1 - y0) / columns / columns;
        }
    }

    private static Point3D At(Edge edge, double part)
    {
        var curve = new EdgeCurveAdaptor(edge);
        return curve.Value(curve.FirstParameter() + (curve.LastParameter() - curve.FirstParameter()) * part);
    }

    private enum Order
    {
        FirstThenSecond,
        SecondThenFirst,
        OneCall,
        OneCallTheOtherWay,
    }

    // What the fillets added, or took; null with the failure where they failed
    private static double? Made(Pair pair, Shape bare, Order order, out Diagnostic? failure)
    {
        Block[][] calls = order switch
        {
            Order.FirstThenSecond => [[pair.One], [pair.Two]],
            Order.SecondThenFirst => [[pair.Two], [pair.One]],
            Order.OneCall => [[pair.One, pair.Two]],
            _ => [[pair.Two, pair.One]],
        };
        Shape part = bare;
        foreach (Block[] call in calls)
        {
            EdgeFillet[] edges = [.. call.SelectMany(b => pair.Edges(part, b))];
            Result<ShapeWithHistory<Shape>> made = part.Fillet(edges);
            if (!made.IsSuccess)
            {
                failure = made.Error;
                return null;
            }
            part = made.Value.Shape;
            Assert.True(part.Validate().IsValid);

            // Every edge made a round, and it is there
            Shape[] faces = [.. part.AllFaces().Select(static f => (Shape)f)];
            Assert.All(edges, e => Assert.Contains(made.Value.History.Generated(e.Edge), f => faces.Any(x => x.IsSame(f))));
        }
        failure = null;
        return Math.Abs(part.IntegrateVolume(Precise).Value - bare.IntegrateVolume(Precise).Value) / Math.Pow(pair.Scale, 3);
    }

    // To what the columns and a small part's own volume come to
    private static double Near(Pair pair, double shared) => (pair.Scale == 1 ? 1e-5 : 4e-5) + 1e-3 * shared;

    /// <summary>Every order gives the union. In two calls with the larger round first it was the ball of the smaller rolled on up the larger one's, by
    /// up to 1.5 more; and the first six were joined right and refused, when points told a join that had failed (decisions 87101 and 87102).</summary>
    [Theory]
    [InlineData("hole;s,2.52,0,0,0.04,2;o,5.87,10.4323,3.8389,0,0.5;1")]
    [InlineData("hole;s,2.98,0,0,1.4,2;o,4.34,5.9782,8.4884,0,1;1")]
    [InlineData("hole;s,5.14,0,0,6,1.5;o,4.37,12.9522,1.8561,0,2;1")]
    [InlineData("boss;s,2.73,0,0,5.52,1.5;o,5.8,5.5057,-9.4908,0,1.5;1")]
    [InlineData("boss;s,4.93,0,0,0.12,2;o,4.38,12.3366,8.8978,0,3;1")]
    [InlineData("boss;o,2.64,0,0,0,2;s,2.81,-3.3095,-8.5266,1.75,1;0.02")]
    [InlineData("boss;o,4.28,0,0,0,2;s,5.48,6.3352,13.471,1.62,2;0.02")]
    [InlineData("boss;s,5.51,0,0,2.73,1;s,5.13,-1.4776,18.9103,2.22,2;0.02", "OneCall OneCallTheOtherWay")]
    [InlineData("boss;s,8.25,0,0,1.62,1;s,4.55,6.0483,18.8286,0.56,1;0.02", "OneCall OneCallTheOtherWay")]
    [InlineData("boss;o,6,0,0,0,3;o,3,12.8,0,0,2;1", "SecondThenFirst")]
    public void Two_rounds_that_overlap_are_joined_whatever_the_order(string pair, string refused = "")
    {
        Pair two = Pair.Parse(pair);
        Shape bare = two.Bare();
        double union = two.Union(bare), shared = two.Shared();
        Assert.True(shared > 1e-4);
        foreach (Order order in Enum.GetValues<Order>())
        {
            double? made = Made(two, bare, order, out Diagnostic? failure);
            if (refused.Split(' ').Contains(order.ToString()))
            {
                // The join can't be made this way round yet: loud, or right
                Assert.True(made is null || Math.Abs(made.Value - union) < Near(two, shared), $"{order}: {made - union} from the union");
                continue;
            }
            Assert.True(made is not null, $"{order}: {failure?.Message}");
            Assert.True(Math.Abs(made.Value - union) < Near(two, shared), $"{order}: {made - union} from the union, which shares {shared}");
        }
    }

    /// <summary>The Boolean keeps both rounds whole where they cross at a small angle, or joins them along a chord of where they cross: valid, and what they
    /// share is in the volume twice. Refused, and the message says why, or right: never that (decision 87102).</summary>
    [Theory]
    [InlineData("boss;c,3.83,0,0,0.183,3;o,5.68,3.291,14.6137,0,3;1")]
    [InlineData("boss;c,7.26,0,0,0.343,0.5;o,6.43,14.416,-1.8642,0,0.5;1")]
    [InlineData("boss;o,4.35,0,0,0,1.5;o,3.17,8.0761,-6.7246,0,1.5;1")]
    [InlineData("boss;o,3.37,0,0,0,1.5;o,4.83,-4.2049,-10.2876,0,1.5;0.02")]
    [InlineData("boss;o,4.09,0,0,0,3;o,6.96,-12.4164,11.5989,0,3;0.02")]
    [InlineData("boss;o,6.61,0,0,0,3;o,5.53,-8.6046,15.7455,0,3;0.02")]
    [InlineData("boss;o,7.11,0,0,0,1;o,6.2,-13.2612,7.6032,0,1;0.02")]
    [InlineData("boss;o,7.78,0,0,0,1;o,6.38,5.4024,-15.1974,0,1;0.02")]
    [InlineData("boss;o,16.32,-20,0,0,1;o,16.52,12.3334,12.908,0,1;1")]
    [InlineData("boss;o,3.86,0,0,0,1;o,7.49,5.837,11.7463,0,1;0.02")]
    [InlineData("boss;o,5,0,0,0,1.5;o,5,13.46,0,0,2;1")]
    [InlineData("hole;o,4.66,0,0,0,1.5;q,4.61,5.3923,-11.3816,2.39,1;1")]
    [InlineData("hole;q,7.99,0,0,0.55,2;o,6.59,-18.4303,-3.5173,0,1;1")]
    [InlineData("hole;s,6.61,0,0,2.31,3;q,6.49,18.217,-11.087,1.1,3;1")]
    [InlineData("boss;s,7.35,0,0,2.12,0.5;s,3.91,3.7031,-17.853,0.95,2;0.02")]
    public void Two_rounds_that_cant_be_joined_are_refused_and_never_counted_twice(string pair)
    {
        Pair two = Pair.Parse(pair);
        Shape bare = two.Bare();
        double union = two.Union(bare), shared = two.Shared();
        foreach (Order order in Enum.GetValues<Order>())
        {
            if (Made(two, bare, order, out Diagnostic? failure) is { } made)
            {
                Assert.True(Math.Abs(made - union) < 0.5 * shared + 1e-9, $"{order}: {made - union} from the union, which shares {shared}");
            }
            else
            {
                Assert.Contains("overlap, and couldn't be joined where they cross", failure!.Message, StringComparison.Ordinal);
            }
        }
    }

    /// <summary>One boss moved away from another by steps, from its foot touching the other's round to the two clear: the part never jumps from one shape
    /// to another, and the order makes no difference. It switched from the union to the ball at a gap of 2.55 (decision 87103).</summary>
    [Theory]
    [InlineData(6, 2, 3, 1)]
    [InlineData(5, 2, 5, 1.5)]
    public void A_gap_that_grows_never_changes_the_kind_of_part(double a, double r, double b, double q)
    {
        for (double gap = r + 0.05; gap < r + q - 0.05; gap += 0.1)
        {
            Pair two = new(false, new Block('o', a, 0, 0, 0, r), new Block('o', b, Math.Round(a + gap + b, 6), 0, 0, q), 1);
            Shape bare = two.Bare();
            double union = two.Union(bare), shared = two.Shared();
            foreach (Order order in Enum.GetValues<Order>())
            {
                double? made = Made(two, bare, order, out Diagnostic? failure);
                Assert.True(made is not null, $"gap {gap}, {order}: {failure?.Message}");
                Assert.True(Math.Abs(made.Value - union) < Near(two, shared), $"gap {gap}, {order}: {made - union} from the union");
            }
        }
    }

    /// <summary>Bosses with bores in them, through the plate or into it, get the feet the solid ones do. A bored one was neither a solid to join nor a
    /// hollow to cut, so the larger first gave the ball and the smaller first was refused (decision 87103).</summary>
    [Theory]
    [InlineData(2.1, -5)]
    [InlineData(2.5, -5)]
    [InlineData(2.5, 5)]
    public void A_bored_boss_has_the_foot_the_solid_one_has(double gap, double from)
    {
        Pair two = new(false, new Block('o', 6, 0, 0, 0, 2), new Block('o', 3, 9 + gap, 0, 0, 1), 1);
        Shape solid = two.Bare();
        Shape bored = solid.Cut(Solid.Cylinder(2.4, 40, new Frame3D(new Point3D(0, 0, from), Direction3D.D.Z)).Value.Shape).Value.Shape
            .Cut(Solid.Cylinder(1.2, 40, new Frame3D(new Point3D(9 + gap, 0, from), Direction3D.D.Z)).Value.Shape).Value.Shape.AllSolids()[0];
        double union = two.Union(solid);
        foreach (Order order in Enum.GetValues<Order>())
        {
            double? made = Made(two, bored, order, out Diagnostic? failure);
            Assert.True(made is not null, $"{order}: {failure?.Message}");
            Assert.Equal(union, made.Value, Near(two, two.Shared()));
        }
    }
}
