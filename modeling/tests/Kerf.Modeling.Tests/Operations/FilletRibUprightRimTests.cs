using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// A rib's foot, the upright at one end of it and the rim of a hole near it, rounded in one call. Before kernel decision 95271 the foot at the rib's end was
/// rounded too, without a word, and the five where the rib is as long as the plate were refused; 0.13.1 was right wherever it built. The rounds of the foot and the rim overlap:
/// the ball rolls over the rim's round and dips. What the rim adds was integrated from the ball's path, without Kerf, to 1e-3; the corner of foot and
/// upright is Kerf's own, the same in every version asked for those two alone.
/// </summary>
public class FilletRibUprightRimTests
{
    private static readonly Alignment Standing = new(Align.Center, Align.Center, Align.Minimum);

    private static Part Block(double w, double d, double h, double x, double y, double z) => Placement.Translation(x, y, z) * (Part)new Box(w, d, h, align: Standing);

    private static Part Rod(double r, double h, double x, double y, double z = 0) => Placement.Translation(x, y, z) * (Part)new Cylinder(r, h, align: Standing);

    /// <summary>A plate w x d x t, a rib l long, a thick and h high at y, and a hole of radius q at x, gap from the rib's foot; the rest as the names say, none where 0.</summary>
    private sealed record Rib(double W, double D, double T, double A, double H, double L, double Y, double Q, double Gap, double X,
                              double CrossAt = double.NaN, double CrossHeight = 0, bool Post = false, double Boss = 0, bool SecondHole = false)
    {
        public Part Make()
        {
            double beyond = Y > 0 ? -1 : 1;
            Part p = Block(W, D, T, 0, 0, 0) + Block(L, A, H, 0, Y, T);
            if (CrossHeight > 0)
                p += Block(A, D, CrossHeight, CrossAt, 0, T);
            if (Post)
                p += Block(6, 6, H + 4, -W / 4, Y + beyond * (A / 2 + 10), T);
            if (Boss > 0)
                p += Rod(Boss, H, W / 4, Y + beyond * (A / 2 + 13), T);
            p -= Rod(Q, T, X, Y + A / 2 + Gap + Q);
            return SecondHole ? p - Rod(Q, T, -X, Y - A / 2 - Gap - Q) : p;
        }

        public Edge[] Asked(Part p) => [.. p.Edges().Where(e =>
        {
            Point3D[] at = [e.PositionAt(0), e.PositionAt(0.5), e.PositionAt(1)];
            bool all(Func<Point3D, bool> which) => Array.TrueForAll(at, q => which(q));
            bool side = all(q => Math.Abs(q.Y - Y - A / 2) < 1e-6);
            return (side && all(q => Math.Abs(q.Z - T) < 1e-6))
                || (side && all(q => Math.Abs(q.X - L / 2) < 1e-6) && at[1].Z > T + 1e-6)
                || all(q => Math.Abs(q.Z - T) < 1e-6 && Math.Abs(Math.Sqrt((q.X - X) * (q.X - X) + Math.Pow(q.Y - Y - A / 2 - Gap - Q, 2)) - Q) < 1e-6);
        })];

        /// <summary>A point of the foot at the rib's end, which nobody asks for, clear of the asked rounds.</summary>
        public Point3D EndFoot => new(L / 2, Y - A / 2 + 0.25, T);
    }

    private static readonly Dictionary<string, (Rib Rib, double Size, double Volume)> Parts = new()
    {
        ["crossed"] = (new(75, 70, 12, 6, 9, 60, -7, 3, 5.5, 25, CrossAt: -3, CrossHeight: 6, Post: true), 3, 68712.4478),
        ["two holes"] = (new(85, 75, 9, 5, 15, 46, -7, 4, 1.5, 14, SecondHole: true), 1, 59920.9721),
        ["with a post"] = (new(70, 75, 13, 6, 19, 34, 6, 4.5, 1.5, 7, Post: true, SecondHole: true), 1, 71296.5885),
        ["plain"] = (new(85, 60, 8, 6, 16, 36, 8, 3, 3, -4, Boss: 6), 2, 45836.5739),
        ["long 1"] = (new(105, 65, 11, 7, 10, 105, -8, 2.5, 4.5, 26, Post: true), 3, 82857.5258),
        ["long 2"] = (new(85, 55, 8, 6, 20, 85, 7, 2, 2, -19, Post: true), 1.5, 48387.4607),
        ["long 3"] = (new(90, 65, 11, 7, 13, 90, 4, 2.5, 3.5, -31, Post: true, SecondHole: true), 3, 72826.6255),
        ["long 4"] = (new(70, 70, 13, 6, 9, 70, -6, 2, 2.5, 12, Post: true, Boss: 6), 1.5, 68824.9390),
        ["long 5"] = (new(80, 65, 13, 7, 17, 80, -7, 2.5, 1.5, 19, Post: true, Boss: 5, SecondHole: true), 1.5, 78721.7070),
    };

    [Theory]
    [InlineData("two holes", 0)]
    [InlineData("with a post", 0)]
    [InlineData("plain", 0)]
    [InlineData("plain", 150_000, Skip = "A known fault far from the origin, for 0.15.0: rounded there the part is 0.08 mm³ off, in 0.13.1 too")]
    public void The_foot_at_the_ribs_end_is_left_alone(string which, double away) => Holds(which, away);

    [Theory]
    [InlineData("long 1")]
    [InlineData("long 2")]
    [InlineData("long 3")]
    [InlineData("long 4")]
    [InlineData("long 5")]
    public void A_rib_as_long_as_its_plate_is_built(string which) => Holds(which, 0);

    // 0.13.1 refused it too, and the foot at the rib's end was rounded in between (68726.07)
    [Fact]
    public void A_rib_with_another_across_it_is_right_or_refused()
    {
        var (rib, size, _) = Parts["crossed"];
        Part part = rib.Make();
        if (Fillet(part, rib.Asked(part), size) is { IsSuccess: false } refused)
        {
            Assert.Contains("nearer than their two fillets reach together", refused.Error!.Message, StringComparison.Ordinal);
            return;
        }
        Holds("crossed", 0);
    }

    private static void Holds(string which, double away)
    {
        var (rib, size, volume) = Parts[which];
        Part part = rib.Make();
        var there = Placement.Translation(away, -away / 2, away / 5);
        Edge[] asked = rib.Asked(part);
        if (away != 0)
        {
            int[] index = [.. asked.Select(a => part.Edges().ToList().FindIndex(e => e.IsSame(a)))];
            part = there * part;
            asked = [.. index.Select(i => part.Edges()[i])];
        }
        Assert.InRange(asked.Length, 3, 4);
        Result<Part> made = Fillet(part, asked, size);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(volume, made.Value.Volume, 2e-3);
        if (rib.L < rib.W)
        {
            Point3D end = there.Transform * rib.EndFoot;
            Assert.Contains(made.Value.Edges(), e => e.GeometryKind == GeometryKind.Line && Enumerable.Range(0, 2001).Any(i => e.PositionAt(i / 2000.0).DistanceTo(end) < 0.02));
        }
    }
}
