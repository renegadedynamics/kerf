// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Tests.Shared;
using Kerf.Topology;
using Box = Kerf.Construction.SurfaceFolds.Box;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Construction;

/// <summary>
/// Lane FHM (decisions 84701 to 84703): the search for crossings in a sweep's or a loft's surface entered each flat face in
/// every cube its box touched, the cubes as wide as the curved faces' longest triangle, so a long slanted flat face beside a
/// small rounded corner filled the machine's memory. The shapes are made unchecked and the search is run on them itself: on this
/// branch the sweep's other checks refuse some of them.
/// </summary>
public class CrossingSearchTests
{
    private static Angle Deg(double degrees) => Angle.FromDegrees(degrees);

    // A half ring swept along the path's corners, rounded: its middle on the path, turned by turn about it, its first
    // direction to the path's left seen from up
    private static Shape Gutter(Point3D[] path, bool close, Vector3D up, double outer, double inner, double turn)
    {
        Vector3D along = new Vector3D(path[0], path[1]).Normalized();
        up = up.Normalized();
        Vector3D left = up.Cross(along);
        double c = Math.Cos(turn * Math.PI / 180), s = Math.Sin(turn * Math.PI / 180);
        Vector3D x = left * c + up * s;
        Direction3D D(Vector3D v) => new(v.X, v.Y, v.Z);
        // Seen along the path the section's second direction is up turned with it
        var frame = new Frame3D(path[0], D(along), D(x));
        Point3D At(double r) => path[0] + x * r;
        Wire section = Wire.FromEdges([
            Edge.Arc(new Circle3D(frame, outer), Deg(180), Deg(360)).Value, Edge.Line(At(outer), At(inner)).Value,
            Edge.Arc(new Circle3D(frame, inner), Deg(180), Deg(360)).Value, Edge.Line(At(-inner), At(-outer)).Value]).Value;
        return Rounded(section, path, close);
    }

    private static Shape Rounded(Wire section, Point3D[] path, bool close) =>
        Sweeps.Sweep(section, Wire.Polygon(path, close).Value,
                     new SweepOptions { Transition = TransitionMode.RoundCorner, CheckResult = false }).Value.Shape;

    // One corner of 60° between two legs, set down slantwise
    private static Shape Slanted(double leg, double outer)
    {
        Transform3D down = Transform3D.Rotation(Axis3D.XAxis, Deg(40)) * Transform3D.Rotation(Axis3D.YAxis, Deg(35)) * Transform3D.Rotation(Axis3D.ZAxis, Deg(30));
        Point3D P(double x, double y) => new Point3D(x, y, 0).Transformed(down);
        return Gutter([P(0, 0), P(leg, 0), P(leg + 0.5 * leg, leg * Math.Sqrt(3) / 2)], false, Vector3D.UnitZ.Transformed(down), outer, 0.7 * outer, 10);
    }

    private static (Diagnostic? Problem, long Bytes) Searched(Shape shape)
    {
        long before = GC.GetAllocatedBytesForCurrentThread();
        Diagnostic? problem = SurfaceFolds.Problem(shape, ConstructionDiagnostics.SweepFolds, "sweep", "Advice.");
        return (problem, GC.GetAllocatedBytesForCurrentThread() - before);
    }

    // The cubes took 0.4 GB for this one, where larger ones took all there was: asked first, so that without the mend the
    // tests fail here and the larger ones aren't run
    private static void TheSmallOneIsCheap()
    {
        var (problem, bytes) = Searched(Slanted(15, 0.3));
        Assert.Null(problem);
        Assert.InRange(bytes, 1, 60_000_000);
    }

    [Theory]
    [InlineData(30, 1)]
    [InlineData(30, 0.1)]
    [InlineData(3000, 0.1)]
    public void A_long_slanted_flat_face_beside_a_small_corner_is_searched_in_little_memory(double leg, double outer)
    {
        TheSmallOneIsCheap();
        var (problem, bytes) = Searched(Slanted(leg, outer));
        Assert.Null(problem);
        // The same whatever the leg's length over the corner's size
        Assert.InRange(bytes, 1, 60_000_000);
    }

    // Case 79 of seed 99 of lane SWC's random sweeps, a gutter round a closed path of six rounded corners, which ran out of memory
    // under 4 GB beside others. Case 292 of seed 2512 folds as made here, unchecked, before the search gets to it: both are
    // made by the modelling layer in its SweepLongSidesTests
    [Fact]
    public void Random_sweep_99_79_is_searched_in_little_memory() => Random_sweep(
        [new(-135.89211177906202, -67.84769320643217, -12.404274068088267), new(-130.46806046056986, -73.45105411888, -18.973691500029066),
         new(-125.38292928598483, -66.01368000634959, -25.132620946019482), new(-129.0794433330609, -50.265415643233524, -20.655535020323214),
         new(-138.16661092806206, -51.42372809732227, -9.649481850796155), new(-140.1299839169822, -56.33934834690557, -7.27151453790589)],
        new(-0.77112649043886, 0, -0.6366819737855316), 1.3686338209401048, 1.0163916977358747, 283.8057314249713);

    // Case 295 of seed 13 of the review of lane SWC, nothing about it small: a rectangle 0.72 by 0.24, one side of it 0.04 from
    // the path, rounded round a closed path of four points. The side's corners are patches of radius 0.04
    [Fact]
    public void An_off_centre_rectangle_round_a_closed_path_is_searched_in_little_memory()
    {
        TheSmallOneIsCheap();
        Point3D[] path = [new(20.940117937775135, 33.00479744804408, -10.516726087931904), new(3.917792772879811, 35.01586818633608, -3.8142588245518434),
                          new(8.554146083975795, 38.50092167747814, 7.16096790477299), new(20.017437091129068, 37.30215952038616, 3.1410770366013514)];
        Vector3D x = new(0.32344915362989357, 0.7295968830231669, 0.6025521000701802), y = new Vector3D(path[0], path[1]).Normalized().Cross(x);
        Point3D At(double a, double b) => path[0] + x * a + y * b;
        Shape made = Rounded(Wire.Polygon([At(0.04, 0.08), At(0.76, 0.08), At(0.76, 0.32), At(0.04, 0.32)], true).Value, path, true);
        var (problem, bytes) = Searched(made);
        Assert.Null(problem);
        Assert.InRange(bytes, 1, 200_000_000);
    }

    private static void Random_sweep(Point3D[] path, Vector3D up, double outer, double inner, double turn)
    {
        TheSmallOneIsCheap();
        var (problem, bytes) = Searched(Gutter(path, true, up, outer, inner, turn));
        Assert.Null(problem);
        Assert.InRange(bytes, 1, 200_000_000);
    }

    [Fact]
    public void A_search_past_its_limits_says_it_was_not_finished_and_is_no_success()
    {
        TheSmallOneIsCheap();
        Shape made = Slanted(30, 1);
        var whole = new SurfaceFolds.Work();
        Assert.Null(SurfaceFolds.Problem(made, ConstructionDiagnostics.SweepFolds, "sweep", "Advice.", work: whole));
        Assert.InRange(whole.Done, 1, whole.Most / 100);
        foreach (long most in new[] { 0, 1, whole.Done / 2, whole.Done - 1 })
        {
            Unfinished(SurfaceFolds.Problem(made, ConstructionDiagnostics.SweepFolds, "sweep", "Advice.", work: new SurfaceFolds.Work(most)), "steps", "work-limit", most);
        }

        Assert.Null(SurfaceFolds.Problem(made, ConstructionDiagnostics.SweepFolds, "sweep", "Advice.", work: new SurfaceFolds.Work(whole.Done)));

        // Pairs are kept where parts come near each other without touching: a spring's turns, their sides two radii of the wire apart
        Shape spring = Spring(4, 3);
        var turns = new SurfaceFolds.Work();
        Assert.Null(SurfaceFolds.Problem(spring, ConstructionDiagnostics.SweepFolds, "sweep", "Advice.", work: turns));
        Assert.True(turns.Kept > 0);
        Unfinished(SurfaceFolds.Problem(spring, ConstructionDiagnostics.SweepFolds, "sweep", "Advice.", work: new SurfaceFolds.Work(turns.Most, turns.Kept - 1)), "pairs", "pairs-limit", turns.Kept - 1);

        static void Unfinished(Diagnostic? problem, string done, string limit, long most)
        {
            Assert.NotNull(problem);
            Assert.Equal(Severity.Error, problem.Severity);
            Assert.Equal(ConstructionDiagnostics.SweepFolds, problem.Code);
            Assert.Contains("the search for a crossing wasn't finished", problem.Message, StringComparison.Ordinal);
            Assert.Contains($"({most} {done}", problem.Message, StringComparison.Ordinal);
            // The limit reached and how far it got, not the other one's
            Assert.Equal([done, limit], problem.Values.Select(v => v.Name));
            Assert.Equal(most, problem.Values[1].Value);
            Assert.True(problem.Values[0].Value > most);
        }
    }

    // A wire of radius 1 coiled at radius 10
    private static Shape Spring(double pitch, int turns)
    {
        const double radius = 10;
        double slope = Math.Atan(pitch / (2 * Math.PI * radius));
        var across = new Frame3D(new Point3D(radius, 0, 0), new Direction3D(0, Math.Cos(slope), Math.Sin(slope)), Direction3D.UnitX);
        return Sweeps.Sweep(Wire.FromEdges([Edge.Circle(new Circle3D(across, 1)).Value]).Value, Sweeps.Helix(radius, pitch, turns * pitch).Value,
                            new SweepOptions { Frame = SweepFrame.Frenet, CheckResult = false }).Value.Shape;
    }

    // Once a crossing is confirmed only what could come before it in the order is searched: a spring whose turns overlap
    // was searched to its end before the first of its thousands of crossings was given
    [Fact]
    public void A_spring_whose_turns_overlap_is_refused_as_soon_when_it_is_long()
    {
        long few = Steps(4), many = Steps(24);
        Assert.InRange(many, 1, 2 * few);

        static long Steps(int turns)
        {
            Shape made = Spring(1.5, turns);
            var work = new SurfaceFolds.Work();
            Diagnostic? problem = SurfaceFolds.Problem(made, ConstructionDiagnostics.SweepFolds, "sweep", "Advice.", work: work);
            Assert.Contains("crosses", problem?.Message ?? "", StringComparison.Ordinal);
            return work.Done;
        }
    }

    [Fact]
    public void The_edges_and_the_mesh_of_a_loft_count_against_the_limits_too()
    {
        Wire Square(double z, double turn) => Wire.Polygon([.. Enumerable.Range(0, 4).Select(k =>
            new Point3D(5 * Math.Cos((90 * k + turn) * Math.PI / 180), 5 * Math.Sin((90 * k + turn) * Math.PI / 180), z))], true).Value;
        Shape made = Sweeps.Loft([Square(0, 0), Square(10, 20), Square(20, 40)], new LoftOptions { Ruled = true, CheckResult = false }).Value.Shape;
        long Steps(bool meshed, bool edges)
        {
            var work = new SurfaceFolds.Work();
            Assert.Null(SurfaceFolds.Problem(made, ConstructionDiagnostics.LoftFolds, "loft", "", meshed, edges, work));
            var less = new SurfaceFolds.Work(work.Done - 1);
            Assert.Contains("wasn't finished", SurfaceFolds.Problem(made, ConstructionDiagnostics.LoftFolds, "loft", "", meshed, edges, less)!.Message, StringComparison.Ordinal);
            return work.Done;
        }

        long plain = Steps(false, false);
        Assert.True(Steps(false, true) > plain);
        Assert.True(Steps(true, false) > plain);
    }

    [Fact]
    public void The_search_stops_when_asked_at_every_stage()
    {
        TheSmallOneIsCheap();
        Shape made = Slanted(30, 0.1);
        int looks = Looks(int.MaxValue, stops: false);
        // A look a triangle at least
        Assert.True(looks > 1000, $"{looks} looks");
        for (int k = 0; k < 40; k++)
        {
            int still = 2 + (int)((looks - 3L) * k / 39);
            Assert.InRange(Looks(still, stops: true), still, still + 1);
        }

        int Looks(int still, bool stops)
        {
            var clock = new LimitClock(still);
            using (Cancellation.WithinOn(TimeSpan.FromHours(1), clock))
            {
                if (stops)
                {
                    Assert.Throws<TimeLimitExceededException>(() => Searched(made));
                }
                else
                {
                    Assert.Null(Searched(made).Problem);
                }
            }

            return clock.Readings;
        }
    }

    // Finding what lies across each face's sides had no look: 7.8 s without one for a ruled loft of 11,900 curved faces
    [Fact]
    public void Joining_the_faces_at_their_edges_looks_at_cancelling_for_each_face()
    {
        const int sides = 6, sections = 5, curved = sides * (sections - 1);
        Shape made = Sweeps.Loft([.. Enumerable.Range(0, sections).Select(s => (Shape)Wire.Polygon([.. Enumerable.Range(0, sides).Select(k =>
        {
            double turn = 2 * Math.PI * k / sides + 0.1 * s;
            return new Point3D(5 * Math.Cos(turn), 5 * Math.Sin(turn), 4 * s);
        })], true).Value)], new LoftOptions { Ruled = true, CheckResult = false }).Value.Shape;
        // The joining comes straight after what is searched without the edges
        int before = Stop(int.MaxValue, edges: false).Readings, inJoin = 0;
        for (int still = before - 2; still <= before + curved + 2; still++)
        {
            inJoin += Stop(still, edges: true).Where.Contains(".Join(", StringComparison.Ordinal) ? 1 : 0;
        }

        Assert.Equal(curved, inJoin);

        (int Readings, string Where) Stop(int still, bool edges)
        {
            var clock = new LimitClock(still);
            string where = "";
            using (Cancellation.WithinOn(TimeSpan.FromHours(1), clock))
            {
                try
                {
                    Assert.Null(SurfaceFolds.Problem(made, ConstructionDiagnostics.LoftFolds, "loft", "", false, edges));
                }
                catch (TimeLimitExceededException e)
                {
                    where = e.StackTrace ?? "";
                }
            }

            return (clock.Readings, where);
        }
    }

    // The near pairs were put in order without a look: 3 s from asking to stopping for a gear's section of 60 teeth along an
    // arc. A look at least every so many items, in whatever order they come, and the runtime's order
    [Theory]
    [InlineData("random")]
    [InlineData("ordered")]
    [InlineData("backwards")]
    [InlineData("a hill")]
    public void Many_pairs_are_sorted_with_looks_at_cancelling(string order)
    {
        const int count = 1_000_000;
        var random = new Random(3);
        List<(int Key, int Turn)> items = [.. Enumerable.Range(0, count).Select(i => order switch
        {
            "ordered" => (i / 3, i), "backwards" => ((count - i) / 3, i), "a hill" => (Math.Min(i, count - i), i), _ => (random.Next(count / 4), i),
        })];
        List<(int Key, int Turn)> expected = [.. items.Order()];
        long compared = 0, mostBetween = 0;
        var clock = new LimitClock(int.MaxValue);
        using (Cancellation.WithinOn(TimeSpan.FromHours(1), clock))
        {
            int looks = clock.Readings;
            long since = 0;
            SurfaceFolds.Sort(items, (a, b) =>
            {
                compared++;
                (looks, since) = clock.Readings == looks ? (looks, since + 1) : (clock.Readings, 1);
                mostBetween = Math.Max(mostBetween, since);
                return a.CompareTo(b);
            });
        }

        Assert.Equal(expected, items);
        // About n log n comparisons: 20 an item, and twice that for uneven halves
        Assert.InRange(compared, count, 60L * count);
        Assert.InRange(mostBetween, 1, 1_000_000);

        var stops = new LimitClock(20);
        items.Reverse();
        using (Cancellation.WithinOn(TimeSpan.FromHours(1), stops))
        {
            Assert.Throws<TimeLimitExceededException>(() => SurfaceFolds.Sort(items, static (a, b) => a.CompareTo(b)));
        }
    }

    // ---- the tree against the cubes it replaced (decision 84702) ----

    // Boxes of every size and shape, some far longer than the cube, some alike and some flat
    private static Box[] Boxes(int seed, int count, double cube)
    {
        var random = new Random(seed);
        double At() => 20 * cube * (random.NextDouble() - 0.5);
        double Wide() => random.Next(12) switch { 0 => 12 * cube * random.NextDouble(), 1 => 0, _ => cube * random.NextDouble() };
        var boxes = new Box[count];
        for (int i = 0; i < count; i++)
        {
            double x = At(), y = At(), z = At();
            boxes[i] = i > 0 && random.Next(20) == 0 ? boxes[random.Next(i)] : new Box(x, y, z, x + Wide(), y + Wide(), z + Wide());
        }

        return boxes;
    }

    private static Dictionary<(long, long, long), List<int>> Cubes(Box[] boxes, double cube)
    {
        long Key(double x) => (long)Math.Floor(x / cube);
        var cubes = new Dictionary<(long, long, long), List<int>>();
        for (int t = 0; t < boxes.Length; t++)
        {
            Box b = boxes[t];
            for (long x = Key(b.X0); x <= Key(b.X1); x++)
            {
                for (long y = Key(b.Y0); y <= Key(b.Y1); y++)
                {
                    for (long z = Key(b.Z0); z <= Key(b.Z1); z++)
                    {
                        if (!cubes.TryGetValue((x, y, z), out var list))
                        {
                            cubes[(x, y, z)] = list = [];
                        }

                        list.Add(t);
                    }
                }
            }
        }

        return cubes;
    }

    [Theory]
    [InlineData(1, 1, 1.0)]
    [InlineData(2, 2, 1.0)]
    [InlineData(3, 5, 0.37)]
    [InlineData(4, 300, 1.0)]
    [InlineData(5, 600, 0.013)]
    [InlineData(6, 900, 7100.0)]
    public void The_tree_gives_the_cubes_pairs_in_the_cubes_order(int seed, int count, double cube)
    {
        Box[] boxes = Boxes(seed, count, cube);
        var cubes = Cubes(boxes, cube);
        var expected = new List<(int, int)>();
        var had = new HashSet<(int, int)>();
        foreach (List<int> list in cubes.Values)
        {
            for (int a = 0; a < list.Count; a++)
            {
                for (int b = a + 1; b < list.Count; b++)
                {
                    if (Box.Within(boxes[list[a]], boxes[list[b]], 0) && had.Add((list[a], list[b])))
                    {
                        expected.Add((list[a], list[b]));
                    }
                }
            }
        }

        var tree = new SurfaceFolds.BoxTree(boxes, cube);
        var pairs = new List<(int S, int T)>();
        var found = new List<int>();
        for (int s = 0; s < count; s++)
        {
            tree.After(s, found);
            pairs.AddRange(found.Select(t => (s, t)));
        }

        Assert.Equal(expected, pairs.OrderBy(p => tree.Turn(p.S, p.T)!.Value));

        // The search comes to every item once, and no pair of one is before the place given with it, nor that before the last
        var turns = pairs.ToLookup(p => p.S, p => tree.Turn(p.S, p.T)!.Value);
        SurfaceFolds.Place? last = null;
        var come = new HashSet<int>();
        foreach (var (item, from) in tree.InTurn())
        {
            Assert.True(come.Add(item));
            Assert.True(last is not { } before || before.CompareTo(from) < 0);
            Assert.All(turns[item], turn => Assert.True(from.CompareTo(turn) < 0));
            last = from;
        }

        Assert.Equal(count, come.Count);
    }

    [Theory]
    [InlineData(7, 400, 1.0)]
    [InlineData(8, 800, 0.21)]
    public void The_tree_gives_the_boxes_near_an_edge_in_the_cubes_order(int seed, int count, double cube)
    {
        Box[] boxes = Boxes(seed, count, cube);
        var cubes = Cubes(boxes, cube);
        var tree = new SurfaceFolds.BoxTree(boxes, cube);
        var found = new List<(long X, long Y, long Z, int Item)>();
        long Key(double x) => (long)Math.Floor(x / cube);
        foreach (Box q in Boxes(seed + 100, 300, cube))
        {
            var expected = new List<int>();
            for (long x = Key(q.X0); x <= Key(q.X1); x++)
            {
                for (long y = Key(q.Y0); y <= Key(q.Y1); y++)
                {
                    for (long z = Key(q.Z0); z <= Key(q.Z1); z++)
                    {
                        expected.AddRange((cubes.GetValueOrDefault((x, y, z)) ?? []).Where(i => Box.Within(q, boxes[i], 0) && !expected.Contains(i)));
                    }
                }
            }

            tree.Touching(q, found);
            Assert.Equal(expected, found.Select(f => f.Item));
        }
    }

    [Fact]
    public void Boxes_that_share_no_cube_have_no_turn_and_one_that_is_no_number_is_near_nothing()
    {
        Box[] boxes = [new(0, 0, 0, 0.4, 0.4, 0.4), new(double.NaN, 0, 0, 1, 1, 1), new(1.2, 0, 0, 1.5, 1, 1), new(0.3, 0.3, 0.3, 0.5, 0.5, 0.5)];
        var tree = new SurfaceFolds.BoxTree(boxes, 1, 1);
        var found = new List<int>();
        tree.After(0, found);
        Assert.Equal([2, 3], found.Order());
        Assert.Null(tree.Turn(0, 2));
        Assert.NotNull(tree.Turn(0, 3));
        tree.After(1, found);
        Assert.Empty(found);
    }

    // A box without ends touches all the others: its two ends added up are no number, and it was left out
    [Fact]
    public void A_box_without_ends_is_near_every_other()
    {
        double far = double.PositiveInfinity;
        Box[] boxes = [new(-far, -far, -far, far, far, far), .. Boxes(9, 40, 1)];
        var tree = new SurfaceFolds.BoxTree(boxes, 1);
        var found = new List<int>();
        tree.After(0, found);
        Assert.Equal(Enumerable.Range(1, 40), found.Order());
    }
}
