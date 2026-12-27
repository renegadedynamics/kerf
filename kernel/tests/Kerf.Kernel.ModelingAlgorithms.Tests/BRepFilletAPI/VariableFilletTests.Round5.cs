// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

// Round 5 (27 Dec): what the fourth review found. What a blend may take is asked of what the result lost (decision 81116)
public partial class VariableFilletTests
{
    private static readonly string[] EveryWay = ["one radius", "linear", "smooth", "spline", "taper", "width", "two radii", "chamfer"];

    // Constant radii and chamfers still take some of what is beside a chain's end without a word, as on 0.13: work of its own (wip/blend-gate)
    private static readonly string[] Varying = ["linear", "smooth", "spline", "taper", "width", "two radii"];

    // The top front edge blended to a size, by a radius, each law and a chamfer
    private static Result<ShapeWithHistory<Shape>> Blended(Shape part, Point3D at, double size, string how)
    {
        Edge edge = Near(part, at);
        return how switch
        {
            "one radius" => part.Fillet([edge], size),
            "linear" => part.Fillet([EdgeFillet.Along(edge, RadiusLaw.Linear(size, 0.9 * size))]),
            "two radii" => part.Fillet([new EdgeFillet(edge, size, 0.9 * size)]),
            "smooth" => part.Fillet([EdgeFillet.Along(edge, RadiusLaw.Smooth(0.9 * size, size))]),
            "spline" => part.Fillet([EdgeFillet.Along(edge, RadiusLaw.Spline(2, [0, 0, 0, 1, 1, 1], [0.9 * size, size, 0.9 * size]))]),
            "taper" => part.Fillet([EdgeFillet.Along(edge, RadiusLaw.TaperToFit(size))]),
            "width" => part.Fillet([EdgeFillet.Along(edge, RadiusLaw.ChordWidth(Math.Sqrt(2) * size))]),
            _ => part.Chamfer([EdgeChamfer.Symmetric(edge, size)]),
        };
    }

    private static Shape Block80(int rounded)
    {
        Shape box = Block(0, 0, 0, 80, 60, 40);
        Point3D[] corners = [new(0, 0, 9), new(0, 60, 9)];
        return rounded == 0 ? box : box.Fillet([.. corners.Take(rounded).Select(p => EdgeAt(box, p, new Vector3D(0, 0, 1)))], 12).Value.Shape;
    }

    public static TheoryData<string, int> BesideTheEnd()
    {
        var data = new TheoryData<string, int>();
        foreach (string what in new[] { "lug high", "lug low", "lug set back", "lug low, set back", "tab", "tab at the front", "plate", "tab over the end" })
        {
            for (int rounded = 0; rounded < 3; rounded++)
            {
                data.Add(what, rounded);
            }
        }
        return data;
    }

    /// <summary>A lug or a tab on the end face where the chain ends: gone without a word by every blend, where its foot was no hole in the face and
    /// it met the faces beside the edge flush, on a chain. By a law whole or refused, by two radii whole or said; or, level with a face beside the edge, cut along with it and said so.</summary>
    [Theory]
    [MemberData(nameof(BesideTheEnd))]
    public void What_is_beside_a_chains_end_is_kept_or_refused(string what, int rounded)
    {
        Shape plain = Block80(rounded), tool = what switch
        {
            "lug high" => Block(79, 0, 37.5, 85, 3, 39.5),
            "lug low" => Block(79, 0, 34, 85, 3, 37),
            "lug set back" => Block(79, 0.1, 37.5, 85, 3, 39.5),
            "lug low, set back" => Block(79, 1, 33, 81, 3, 36),
            "tab" => Block(79, 2, 39, 85, 3, 40),
            "tab at the front" => Block(79, 0.5, 39, 85, 1.5, 40),
            "plate" => Block(79, 0, 36, 90, 60, 38),
            _ => Block(79, 1, 39, 81, 2, 42),
        };
        Shape part = plain.Fuse(tool).Value.Shape.Simplify().Value.Shape;
        foreach (string how in Varying)
        {
            Result<ShapeWithHistory<Shape>> made = Blended(part, new Point3D(40, 0, 40), 5, how), alone = Blended(plain, new Point3D(40, 0, 40), 5, how);
            if (made.IsFailure)
            {
                output.WriteLine($"{how}: {made.Error!.Code}");
                continue;
            }
            double off = Volume(made.Value.Shape) - Volume(alone.Value.Shape.Fuse(tool).Value.Shape);
            if (made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.TaperedToFit))
            {
                Assert.True(off > -1e-5, $"{how}: {off}"); // a taper keeps clear of it by being smaller, so more is left
                continue;
            }
            output.WriteLine($"{how}: built, {off:G4} from the plain part's with it");
            Assert.True(Math.Abs(off) < 1e-5 || made.Diagnostics.Any(d => d.Code == FilletDiagnostics.PastEdgeEnd || (how == "two radii" && d.Code == FilletDiagnostics.ReachesFeature)), $"{how}: {off} gone without a word");
        }
    }

    /// <summary>A lug across a chain's end, on the front face beside the edge, nicked before without a word.</summary>
    [Theory]
    [InlineData(37)]
    [InlineData(35.4)]
    [InlineData(38.5)]
    public void A_lug_on_the_face_beside_the_edge_is_never_nicked(double top)
    {
        Shape plain = Block80(1), tool = Block(30, -3, top - 2, 50, 1, top), part = plain.Fuse(tool).Value.Shape;
        foreach (string how in EveryWay)
        {
            output.WriteLine(how);
            Result<ShapeWithHistory<Shape>> made = Blended(part, new Point3D(20, 0, 40), 5, how);
            if (how == "taper" && made.IsSuccess)
            {
                Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.TaperedToFit); // smaller there, so it keeps clear
                continue;
            }
            KeptOrRefused(plain, part, made, s => s.Fuse(tool).Value.Shape);
        }
    }

    /// <summary>A blind hole behind a bevelled corner, wholly in what the round takes: gone with it, and not refused.</summary>
    [Theory]
    [InlineData(4, 39.5, 0.2)]
    [InlineData(3.6, 39.3, 0.2)]
    [InlineData(3.8, 38.5, 0.2)]
    [InlineData(4, 39.5, 3)]
    public void A_blind_hole_behind_a_bevel_goes_with_the_corner(double y, double z, double deep)
    {
        Shape plain = Prism([(0, 0), (77, 0), (80, 3), (80, 60), (0, 60)], 40), tool = Rod(new(80 - deep, y, z), new(1, 0, 0), 0.3, deep + 1), part = plain.Cut(tool).Value.Shape;
        foreach (string how in EveryWay)
        {
            double size = how is "one radius" or "chamfer" ? 10 : 10 / 0.9; // a law's least radius is 10: at 9 the hole at 38.5 isn't wholly in it
            Result<ShapeWithHistory<Shape>> made = Blended(part, new Point3D(40, 0, 40), size, how), alone = Blended(plain, new Point3D(40, 0, 40), size, how);
            Assert.True(made.IsSuccess, $"{how}: {made.Error?.Message}");
            Assert.Equal(Volume(alone.Value.Shape.Cut(tool).Value.Shape), Volume(made.Value.Shape), 1e-5);
            Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
        }
    }

    /// <summary>A round deeper than a step past the edge's end goes on over the step's lower part, by two radii as by one, and it's said.</summary>
    [Theory]
    [InlineData(2, 2.5, 3)]
    [InlineData(2, 3, 2.5)]
    [InlineData(1, 3, 2.9)]
    public void A_round_deeper_than_a_step_goes_on_over_it(double down, double from, double to)
    {
        Shape step = Block(0, 0, 0, 60, 40, 20).Fuse(Block(59, 0, 0, 80, 40, 20 - down)).Value.Shape.Simplify().Value.Shape;
        Edge edge = EdgeAt(step, new Point3D(30, 0, 20), new Vector3D(1, 0, 0));
        Result<ShapeWithHistory<Shape>> made = step.Fillet([new EdgeFillet(edge, from, to)]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Shape.Validate().IsValid);
        Diagnostic over = Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
        Assert.Equal(Severity.Warning, over.Severity);

        // A shallower one stops at the riser, with nothing to say
        Result<ShapeWithHistory<Shape>> shallow = step.Fillet([new EdgeFillet(edge, 0.4 * down, 0.8 * down)]);
        Assert.True(shallow.IsSuccess);
        Assert.DoesNotContain(shallow.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
    }

    /// <summary>A plate with three corners rounded: one open chain that starts and ends at the fourth. A law down to nothing at either end builds, and
    /// the same turned round is the mirror image.</summary>
    [Theory]
    [InlineData(100, 60, 20, 8, 3)]
    [InlineData(50, 50, 30, 3, 2)]
    public void A_law_to_nothing_on_a_chain_that_ends_where_it_starts(double x, double y, double z, double corner, double radius)
    {
        Shape box = Block(0, 0, 0, x, y, z);
        Shape plate = box.Fillet([.. new Point3D[] { new(0, 0, 9), new(x, 0, 9), new(x, y, 9) }.Select(p => EdgeAt(box, p, new Vector3D(0, 0, 1)))], corner).Value.Shape;
        foreach (Func<double, double, RadiusLaw> law in new[] { RadiusLaw.Linear, RadiusLaw.Smooth })
        {
            var volumes = new List<double>();
            foreach (int way in new[] { 1, -1 })
            {
                Edge edge = EdgeAt(plate, new Point3D(x / 2, 0, z), new Vector3D(way, 0, 0));
                foreach ((double from, double to) in new[] { (radius, 0.0), (0, radius) })
                {
                    Result<ShapeWithHistory<Shape>> made = plate.Fillet([EdgeFillet.Along(edge, law(from, to))]);
                    Assert.True(made.IsSuccess, $"{from} to {to}, way {way}: {made.Error?.Message}");
                    Assert.True(made.Value.Shape.Validate().IsValid);
                    volumes.Add(Volume(made.Value.Shape));
                }
            }
            Assert.Equal(volumes[0], volumes[3], 1e-5); // the same round, asked from the other end
            Assert.Equal(volumes[1], volumes[2], 1e-5);
        }
    }

    /// <summary>The order the edges are picked in, and which way each runs, doesn't change what a corner of several laws is filled with; and where the
    /// filling couldn't be confirmed, the corner is named.</summary>
    [Fact]
    public void The_order_of_the_picks_changes_nothing()
    {
        Shape step = Block(0, 0, 0, 15, 20, 14).Fuse(Block(14, 0, 0, 30, 20, 6)).Value.Shape.Simplify().Value.Shape;
        Edge[] edges = [.. step.AllEdges().Distinct(ShapeComparer<Edge>.Same)];
        const double r = 0.529604;
        RadiusLaw law = RadiusLaw.Spline(3, [0, 0, 0, 0, 0.5, 1, 1, 1, 1], [r, r, 1.4 * r, r, r]);
        var random = new Random(3);
        double? first = null;
        for (int k = 0; k < 5; k++)
        {
            Edge[] picks = k == 0 ? edges : k == 1 ? [.. edges.Reverse()] : [.. edges.OrderBy(_ => random.Next()).Select(e => random.Next(2) == 0 ? e : ShapeCasts.Edge(((Shape)e).Reversed()))];
            Result<ShapeWithHistory<Shape>> made = step.Fillet([.. picks.Select(e => EdgeFillet.Along(e, law))]);
            Assert.True(made.IsSuccess, made.Error?.Message);
            first ??= Volume(made.Value.Shape);
            Assert.Equal(first.Value, Volume(made.Value.Shape), 1e-9);
            foreach (Diagnostic warned in made.Diagnostics.Where(static d => d.Severity == Severity.Warning))
            {
                output.WriteLine(warned.Message);
                Assert.Matches(@"corner's filling at \((0|15|30), (0|20), (0|6|14)\)", warned.Message);
            }
        }
    }

    /// <summary>A corner that came apart, an edge 3.9 off its curve in a part said to be valid, whose next Boolean fails: refused in every order.</summary>
    [Theory]
    [InlineData(9, 10)]
    [InlineData(10, 9)]
    public void A_corner_that_came_apart_is_refused(double from, double to)
    {
        Shape bevelled = Prism([(0, 0), (77, 0), (80, 3), (80, 60), (0, 60)], 40);
        EdgeFillet[] picks = [new(EdgeAt(bevelled, new Point3D(38.5, 0, 40), new Vector3D(1, 0, 0)), from, to), new(Near(bevelled, new Point3D(78.5, 1.5, 40)), 1), new(Near(bevelled, new Point3D(77, 0, 9)), 1)];
        foreach (int[] order in new int[][] { [0, 1, 2], [2, 0, 1], [2, 1, 0] })
        {
            Result<ShapeWithHistory<Shape>> made = bevelled.Fillet([.. order.Select(i => picks[i])]);
            Assert.True(made.IsFailure);
            output.WriteLine(made.Error!.Message);
        }
    }

    /// <summary>A corner whose radii vary is filled near its rounds, not on them: built, as every release has, and said with the corner and how far off.</summary>
    [Theory]
    [InlineData(new double[] { 3, 3, 3 }, new double[] { 3, 3, 4 })]
    [InlineData(new double[] { 3, 4, 5 }, new double[] { 5, 4, 1 })]
    [InlineData(new double[] { 5.4, 4.3, 1.3 }, new double[] { 2.8, 1.2, 5.2 })]
    public void A_loose_corner_of_two_radii_is_built_and_said(double[] near, double[] far)
    {
        Shape box = Block(0, 0, 0, 60, 40, 20);
        Edge[] edges = [EdgeAt(box, new Point3D(30, 0, 20), new Vector3D(1, 0, 0)), EdgeAt(box, new Point3D(0, 20, 20), new Vector3D(0, 1, 0)), EdgeAt(box, new Point3D(0, 0, 10), new Vector3D(0, 0, 1))];
        Result<ShapeWithHistory<Shape>> made = box.Fillet([.. edges.Select((e, i) => new EdgeFillet(e, near[i], near[i] == far[i] ? null : far[i]))]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Shape.Validate().IsValid);
        Diagnostic said = Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.CornerPatched);
        output.WriteLine(said.Message);
        Assert.Contains("(0, 0, 20)", said.Message, StringComparison.Ordinal);
        Assert.True(said.TryGetValue("off", out _));
    }

    /// <summary>The gap is told against the radius at the corner, 1.1 here, not the 5.7 one edge goes to at its other end (review of 68fa00dfc).</summary>
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void A_loose_corner_is_judged_by_the_radius_at_it(int grows)
    {
        Shape box = Block(0, 0, 0, 60, 40, 20);
        Edge[] edges = [EdgeAt(box, new Point3D(30, 0, 20), new Vector3D(1, 0, 0)), EdgeAt(box, new Point3D(0, 20, 20), new Vector3D(0, 1, 0)), EdgeAt(box, new Point3D(0, 0, 10), new Vector3D(0, 0, 1))]; // the upright one ends at the corner
        Result<ShapeWithHistory<Shape>> made = box.Fillet([.. edges.Select((e, i) => i != grows ? new EdgeFillet(e, 1.1) : i == 2 ? new EdgeFillet(e, 5.7, 1.1) : new EdgeFillet(e, 1.1, 5.7))]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        double loose = made.Value.Shape.AllEdges().Max(static e => e.Tolerance);
        Diagnostic? said = made.Diagnostics.FirstOrDefault(static d => d.Code == FilletDiagnostics.CornerPatched);
        output.WriteLine($"{loose} {said?.Message}");
        Assert.True(said is not null || loose <= 0.011 * 1.1, $"a tolerance of {loose} unsaid");
        if (said is not null)
        {
            Assert.True(said.TryGetValue("radius", out double radius));
            Assert.Equal(1.1, radius, 1e-9);
        }
    }

    /// <summary>All twelve edges of a box by 3, one of them from 3 to 4, which every release before built.</summary>
    [Fact]
    public void Every_edge_of_a_box_with_one_of_two_radii_is_built()
    {
        Shape box = Block(0, 0, 0, 60, 40, 20);
        Edge[] edges = [.. box.AllEdges()];
        Result<ShapeWithHistory<Shape>> made = box.Fillet([new EdgeFillet(edges[0], 3, 4), .. edges.Skip(1).Select(static e => new EdgeFillet(e, 3))]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.NotEmpty(made.Diagnostics.Where(static d => d.Code == FilletDiagnostics.CornerPatched));
    }

    /// <summary>A fill in an inside edge goes on over a lug flush with the floor past the edge's end, and says so; clear of the lug it doesn't.</summary>
    [Theory]
    [InlineData(2.69, true)]
    [InlineData(1, false)]
    public void A_fill_that_goes_on_over_a_lug_says_so(double radius, bool over)
    {
        Shape lower = Block(0, 0, 0, 80, 60, 20), upper = Block(0, 25, 0, 80, 60, 45), lug = Block(79, 16.5, 12, 90, 23.14, 20);
        Shape part = lower.Fuse(upper).Value.Shape.Fuse(lug).Value.Shape.Simplify().Value.Shape;
        Edge edge = Near(part, new Point3D(40, 25, 20));
        foreach (EdgeFillet asked in new[] { EdgeFillet.Along(edge, RadiusLaw.Smooth(0.9 * radius, radius)), new EdgeFillet(edge, radius, 0.9 * radius), new EdgeFillet(edge, 0.9 * radius, radius) })
        {
            Result<ShapeWithHistory<Shape>> made = part.Fillet([asked]);
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.Equal(over, made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastEdgeEnd));
        }
    }

    /// <summary>A law changes no face but those beside its edges and next to them; two radii, which built so before the laws, say what is gone.</summary>
    [Theory]
    [InlineData(4.5, 5)]
    [InlineData(9, 10)]
    public void A_tab_on_a_rounded_corner_is_refused_by_a_law_and_said_by_two_radii(double from, double to)
    {
        Shape box = Block(0, 0, 0, 80, 60, 40);
        Shape plain = box.Fillet([.. new Point3D[] { new(0, 0, 9), new(80, 0, 9) }.Select(p => EdgeAt(box, p, new Vector3D(0, 0, 1)))], 12).Value.Shape, tool = Block(75, 2, 39, 85, 3, 40);
        Shape part = plain.Fuse(tool).Value.Shape.Simplify().Value.Shape;
        Edge edge = Near(part, new Point3D(40, 0, 40));
        Result<ShapeWithHistory<Shape>> law = part.Fillet([EdgeFillet.Along(edge, RadiusLaw.Linear(from, to))]), two = part.Fillet([new EdgeFillet(edge, from, to)]);
        Assert.True(law.IsFailure);
        output.WriteLine(law.Error!.Message);
        if (two.IsSuccess)
        {
            output.WriteLine(string.Join("; ", two.Diagnostics.Select(static d => $"{d.Code}: {d.Message}")));
            Assert.Contains(two.Diagnostics, static d => d.Code == FilletDiagnostics.ReachesFeature || d.Code == FilletDiagnostics.PastEdgeEnd);
        }
    }
}
