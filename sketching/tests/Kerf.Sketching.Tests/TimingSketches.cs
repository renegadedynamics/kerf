namespace Kerf.Sketching.Tests;

/// <summary>
/// Unit 17C's timing sketches, written fresh: three families (a chain of segments, a grid of rectangles with a circle in
/// each, a closed rounded profile), each at about 10, 50 and 200 entities (the profile at 12, 52 and 200), fully
/// constrained and drawn roughly. Every drawn
/// number comes from integers, + − × ÷ and √ (no <c>Math.Sin</c>, whose last bits may differ between platforms), so the
/// browser check solves the same inputs as the desktop. Each family also says which dimension the re-solve changes,
/// and how its drag frame frees the sketch and which point it drags.
/// </summary>
internal static class TimingSketches
{
    public static readonly string[] Families = ["chain", "grid", "profile"];

    public static readonly int[] Sizes = [10, 50, 200];

    /// <summary>A family's sketch of about <paramref name="entities"/> entities.</summary>
    public static ConstrainedSketch Make(string family, int entities) => family switch
    {
        "chain" => Chain(entities),
        "grid" => Grid(entities / 5),
        "profile" => Profile(Corners(entities)),
        _ => throw new ArgumentException(family, nameof(family)),
    };

    /// <summary>The dimension a re-solve changes, and its new value.</summary>
    public static (string Id, double Value) Change(string family, int entities) => family switch
    {
        "chain" => ($"len{entities / 2}", 12.5),
        "grid" => ($"w{entities / 10}", 9.25),
        _ => ("side", 10.5),
    };

    /// <summary>
    /// The drag frame: the solved sketch freed (a fix removed, or a dimension made driven), the point dragged, and its
    /// target, a frame's move (under a millimetre) from where the point is.
    /// </summary>
    public static (ConstrainedSketch Free, string Point, Point2D Target) Drag(string family, int entities, ConstrainedSketch solved)
    {
        (ConstrainedSketch free, string point) = family switch
        {
            "chain" => (solved.Remove("origin").AsDriven($"turn{entities / 2}"), $"l{entities - 1}.end"),
            "grid" => (solved.AsDriven($"w{entities / 5 - 1}").AsDriven($"h{entities / 5 - 1}"), $"r{entities / 5 - 1}.end"),
            _ => (solved.AsDriven("side"), $"line{Corners(entities) / 2}.start"),
        };

        var at = free.Position(point);
        return (free, point, new Point2D(at.X + 0.375, at.Y - 0.25));
    }

    /// <summary>
    /// A staircase of <paramref name="n"/> segments joined end to start, alternately at 0° and 60°: each a length (every
    /// fourth equal to the one before), each turn an angle, the first horizontal and its start fixed.
    /// </summary>
    public static ConstrainedSketch Chain(int n)
    {
        var noise = new Noise(17001);
        var sketch = new ConstrainedSketch();
        double x = 0, y = 0;
        double h = Math.Sqrt(3) / 2;
        for (int i = 0; i < n; i++)
        {
            double length = 10 + i % 3;
            double dx = i % 2 == 0 ? length : 0.5 * length, dy = i % 2 == 0 ? 0 : h * length;
            sketch = sketch.Line($"l{i}", new(x + noise.Next(0.3), y + noise.Next(0.3)), new(x + dx + noise.Next(0.3), y + dy + noise.Next(0.3)));
            x += dx;
            y += dy;
        }

        for (int i = 0; i < n; i++)
        {
            if (i > 0)
            {
                sketch = sketch.Coincident($"join{i}", $"l{i - 1}.end", $"l{i}.start")
                               .Angle($"turn{i}", $"l{i - 1}", $"l{i}", Angle.FromDegrees(i % 2 == 0 ? -60 : 60));
            }

            sketch = i % 4 == 3 ? sketch.Equal($"len{i}", $"l{i - 1}", $"l{i}") : sketch.Length($"len{i}", $"l{i}", 10 + i % 3);
        }

        return sketch.Horizontal("level", "l0").Fix("origin", "l0.start", new(0, 0));
    }

    /// <summary>
    /// A grid of <paramref name="cells"/> cells, eight to a row, each a rectangle (four lines joined, horizontal and
    /// vertical, a width and a height) with a circle in it (placed from the rectangle's corner, a radius); each cell placed
    /// from the one before it (or the one below, at a row's start), the first cell's corner fixed.
    /// </summary>
    public static ConstrainedSketch Grid(int cells)
    {
        var noise = new Noise(17002);
        var sketch = new ConstrainedSketch();
        for (int j = 0; j < cells; j++)
        {
            double x0 = 14 * (j % 8), y0 = 10 * (j / 8);
            double w = 8 + j % 3, hgt = 5 + j % 2;
            var p0 = new Point2D(x0 + noise.Next(0.3), y0 + noise.Next(0.3));
            var p1 = new Point2D(x0 + w + noise.Next(0.3), y0 + noise.Next(0.3));
            var p2 = new Point2D(x0 + w + noise.Next(0.3), y0 + hgt + noise.Next(0.3));
            var p3 = new Point2D(x0 + noise.Next(0.3), y0 + hgt + noise.Next(0.3));
            sketch = sketch.Line($"b{j}", p0, new(p1.X + noise.Next(0.2), p1.Y)).Line($"r{j}", p1, new(p2.X, p2.Y + noise.Next(0.2)))
                           .Line($"t{j}", p2, p3).Line($"l{j}", new(p3.X + noise.Next(0.2), p3.Y), p0)
                           .Circle($"c{j}", new(x0 + 4 + noise.Next(0.3), y0 + 2.5 + noise.Next(0.3)), 1.5 + noise.Next(0.2));
        }

        for (int j = 0; j < cells; j++)
        {
            sketch = sketch.Coincident($"k{j}a", $"b{j}.end", $"r{j}.start").Coincident($"k{j}b", $"r{j}.end", $"t{j}.start")
                           .Coincident($"k{j}c", $"t{j}.end", $"l{j}.start").Coincident($"k{j}d", $"l{j}.end", $"b{j}.start")
                           .Horizontal($"hb{j}", $"b{j}").Horizontal($"ht{j}", $"t{j}").Vertical($"vl{j}", $"l{j}").Vertical($"vr{j}", $"r{j}")
                           .Length($"w{j}", $"b{j}", 8 + j % 3).Length($"h{j}", $"l{j}", 5 + j % 2)
                           .HorizontalDistance($"cx{j}", $"b{j}.start", $"c{j}.center", 4)
                           .VerticalDistance($"cy{j}", $"b{j}.start", $"c{j}.center", 2.5);
            sketch = j == 0 ? sketch.Radius("rad0", "c0", 1.5) : sketch.Equal($"rad{j}", "c0", $"c{j}");
            if (j == 0)
            {
                sketch = sketch.Fix("origin", "b0.start", new(0, 0));
            }
            else
            {
                int from = j % 8 == 0 ? j - 8 : j - 1;
                sketch = sketch.HorizontalDistance($"gx{j}", $"b{from}.start", $"b{j}.start", j % 8 == 0 ? 0 : 14)
                               .VerticalDistance($"gy{j}", $"b{from}.start", $"b{j}.start", j % 8 == 0 ? 10 : 0);
            }
        }

        return sketch;
    }

    /// <summary>The profile's corners for about <paramref name="entities"/> entities: an even number, two entities to a corner.</summary>
    public static int Corners(int entities) => (entities + 3) / 4 * 2;

    /// <summary>The profile's right turn, in degrees.</summary>
    public const double Right = 40;

    /// <summary>The profile's left turn, in degrees.</summary>
    public static double Left(int corners) => Right + 720.0 / corners;

    /// <summary>
    /// A closed profile of <paramref name="corners"/> lines (an even number) with its corners rounded, a star with blunt
    /// points: the corners turn left by α and right by 40° in turn, α = 40° + 720°/corners so that the profile closes; k
    /// lines and k arcs (a right turn's arc runs from the next line back, counter-clockwise), joined and tangent at their
    /// ends, the arcs' radii equal (one dimensioned), the sides equal (one dimensioned, two a third of the way round apart
    /// left to the closure), each turn an angle, the first side horizontal and its start fixed at the origin.
    /// </summary>
    public static ConstrainedSketch Profile(int corners)
    {
        var noise = new Noise(17003);
        const double side = 10, rho = 2;
        double right = Right, left = Left(corners);
        var sketch = new ConstrainedSketch();
        double ax = 0, ay = 0, heading = 0;
        for (int i = 0; i < corners; i++)
        {
            bool turnsLeft = i % 2 == 0;
            double next = heading + (turnsLeft ? left : -right);
            var (c0, s0) = CosSinDegrees(heading);
            var (c1, s1) = CosSinDegrees(next);
            double bx = ax + side * c0, by = ay + side * s0;
            double sign = turnsLeft ? 1 : -1;                          // the centre left of the side, or right
            double cx = bx - sign * rho * s0, cy = by + sign * rho * c0;
            double nx = cx + sign * rho * s1, ny = cy - sign * rho * c1; // where the next side starts
            const double e = 0.05;
            var b = new Point2D(bx + noise.Next(e), by + noise.Next(e));
            var nxt = new Point2D(nx + noise.Next(e), ny + noise.Next(e));
            var center = new Point2D(cx + noise.Next(e), cy + noise.Next(e));
            sketch = sketch.Line($"line{i}", new(ax + noise.Next(e), ay + noise.Next(e)), new(bx + noise.Next(e), by + noise.Next(e)));
            sketch = turnsLeft ? sketch.Arc($"arc{i}", center, b, nxt) : sketch.Arc($"arc{i}", center, nxt, b);
            ax = nx;
            ay = ny;
            heading = next;
        }

        for (int i = 0; i < corners; i++)
        {
            int next = (i + 1) % corners;
            bool turnsLeft = i % 2 == 0;
            string toLine = turnsLeft ? "start" : "end", toNext = turnsLeft ? "end" : "start";
            sketch = sketch.Coincident($"ja{i}", $"line{i}.end", $"arc{i}.{toLine}").Coincident($"jb{i}", $"arc{i}.{toNext}", $"line{next}.start")
                           .Tangent($"ta{i}", $"line{i}.end", $"arc{i}.{toLine}").Tangent($"tb{i}", $"arc{i}.{toNext}", $"line{next}.start");
            sketch = i == 0 ? sketch.Radius("round", "arc0", rho) : sketch.Equal($"er{i}", "arc0", $"arc{i}");
            if (i < corners - 1)
                sketch = sketch.Angle($"turn{i}", $"line{i}", $"line{next}", Angle.FromDegrees(turnsLeft ? left : -right));
            if (i == 0)
                sketch = sketch.Length("side", "line0", side);
            else if (i != corners / 3 && i != 2 * corners / 3)
                sketch = sketch.Equal($"es{i}", "line0", $"line{i}");
        }

        return sketch.Horizontal("level", "line0").Fix("anchor", "line0.start", new(0, 0));
    }

    /// <summary>cos and sin of an angle in degrees, by their series after reducing it to [−180°, 180°] (+ − × ÷ only).</summary>
    public static (double Cos, double Sin) CosSinDegrees(double degrees)
    {
        while (degrees > 180)
            degrees -= 360;
        while (degrees < -180)
            degrees += 360;
        double a = degrees * (3.141592653589793 / 180);
        double a2 = a * a;
        double cos = 1, sin = a, termC = 1, termS = a;
        for (int n = 1; n < 30; n++)
        {
            termC *= -a2 / ((2 * n - 1) * (2 * n));
            termS *= -a2 / ((2 * n) * (2 * n + 1));
            cos += termC;
            sin += termS;
        }

        return (cos, sin);
    }

    /// <summary>Deterministic noise: a 64-bit linear congruential generator, its top 53 bits as a fraction.</summary>
    private sealed class Noise(ulong seed)
    {
        private ulong _state = seed;

        /// <summary>A number in [−amplitude, amplitude).</summary>
        public double Next(double amplitude)
        {
            _state = _state * 6364136223846793005UL + 1442695040888963407UL;
            double unit = (_state >> 11) * (1.0 / 9007199254740992.0);
            return amplitude * (2 * unit - 1);
        }
    }
}
