using Kerf.Geometry;
using Kerf.Fillets;
using Kerf.Modeling;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// A chamfer longer than the tightest convex arc in a face beside its edges is refused before it's built, saying what fits
/// (decision 1985). The case reported: a prism with corners of 1.7, its end's whole outline chamfered.
/// </summary>
public class ChamferLimitTests
{
    private static Part Prism()
    {
        var box = new Box(40, 30, 30);
        return Fillet(box, box.Edges().Where(e => Math.Abs(e.TangentAt(0.5).Z) > 0.5), 1.7).Value;
    }

    private static ShapeList<Edge> Outline(Part prism) => prism.Faces().OrderBy(f => f.Center().Z).Last().Edges();

    [Fact]
    public void The_reported_prism_at_169_170_171_and_3()
    {
        Part prism = Prism();
        ShapeList<Edge> outline = Outline(prism);
        Assert.Equal(8, outline.Count);

        // As build123d gives it
        Part made = Chamfer(prism, outline, 1.69).Value;
        Assert.True(made.IsValid);
        Assert.Equal(35734.871591, made.Volume, 1e-6);

        // At the arcs' radius the outline closes to a point at each corner: ChFi3d is asked, and fails, and the corners collapsed,
        // the one answer there, are built in its place (lane SC2, decision 3596; it was refused, "to a point ... try a slightly
        // smaller length"). The closed form: a triangle along the straight 126.4 and, round each arc, Pappus with the centroid a
        // third of the length in from it
        Result<Part> at = Chamfer(prism, outline, 1.7);
        Assert.True(at.IsSuccess, at.Error?.Message);
        Assert.True(at.Value.IsValid);
        double r = 1.7;
        Assert.Equal(36000 - (4 - Math.PI) * r * r * 30 - (126.4 * r * r / 2 + 2 * Math.PI * (r - r / 3) * r * r / 2), at.Value.Volume, 1e-6);

        // Past it, refused before anything is built: a failure, not a broken shape
        foreach (double length in new[] { 1.71, 3 })
        {
            Result<Part> refused = Chamfer(prism, outline, length);
            Assert.True(refused.IsFailure);
            Assert.False(refused.TryGetInvalid(out _));
            Assert.Equal(ModelingDiagnostics.ChamferFailed, refused.Error!.Code);
            Assert.Equal($"The chamfer with a length of {length} is too large for these 8 edges: the most that fits is 1.7, the radius of the "
                         + "tightest convex arc in a face beside them, where its edge on that face closes to a point. ChamferOptions.TightCorners = Collapse goes past it, where the whole outline of a flat face is chamfered.", refused.Error.Message);
        }
    }

    [Fact]
    public void A_broken_result_says_the_chamfer_couldnt_be_built_at_its_length()
    {
        // Not past a bend, so left to the check: a square pyramid's corner of three at its limit, its two lengths a hair apart, where
        // ChFi3d makes something not closed (a cube's top at 5 was this, and is built now: unit 18C; and the pyramid's corner at one
        // length, by its planes too: unit 19E)
        Part pyramid = ChamferApexTests.Pyramid();
        Edge[] corner = [.. pyramid.Edges().Where(e => e.Vertices().Any(v => Math.Abs(v.X - 5) < 1e-9 && Math.Abs(v.Y - 5) < 1e-9 && Math.Abs(v.Z) < 1e-9))];
        double limit = pyramid.Shape.ChamferDistanceBound(corner).Value!.Value.Value;
        Result<Part> made = Chamfer(pyramid, corner, limit, limit - 1e-8);
        Assert.True(made.TryGetInvalid(out _));
        Assert.EndsWith($"isn't valid: Not closed. The chamfer couldn't be built at these lengths, the longest {limit:G6}: try a smaller one.", made.Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void MaxChamfer_takes_the_limit_where_it_builds_and_searches_below_it_where_it_doesnt()
    {
        // A box's edge: the width of a face, 10, built; a disc's rim: its radius, the top closing to a point, built
        var box = new Box(10, 10, 10);
        Edge edge = box.Edges().First(e => Math.Abs(e.TangentAt(0.5).Z) > 0.5);
        Assert.Equal(10, box.Shape.ChamferDistanceBound([edge]).Value?.Value);
        Assert.Equal(10, box.FindMaximumChamferDistance([edge]).Value);
        var disc = new Cylinder(5, 10);
        Edge rim = disc.Edges().OrderBy(e => e.Center().Z).Last();
        Assert.Equal(5, disc.FindMaximumChamferDistance([rim]).Value);

        // The prism: at 1.7 the arcs' edge on the end closes to a point, built as the corners collapsed (lane SC2, decision 3596),
        // so the limit itself is the most; before, ChFi3d failed there and the most was the safe maximum just below it, a cone of
        // radius 2e-7 at each corner, and before that the halving's 1.594 (decision 2047)
        Part prism = Prism();
        ShapeList<Edge> outline = Outline(prism);
        Assert.Equal(1.7, prism.Shape.ChamferDistanceBound(outline).Value?.Value);
        SizeBound limit = prism.Shape.ChamferDistanceBound(outline).Value!.Value;
        Assert.Equal(1.7, limit.Value);
        Assert.Equal(1e-7, limit.Tolerance, 1e-20);
        double most = prism.FindMaximumChamferDistance(outline).Value;
        Assert.Equal(1.7, most);
        Result<Part> made = Chamfer(prism, outline, most);
        Assert.True(made.IsSuccess);
        Assert.True(made.Value.IsValid);
        Assert.True(Chamfer(prism, outline, 1.7 - 2e-7).IsSuccess);
        Assert.True(Chamfer(prism, outline, 1.71).IsFailure);
    }

    [Fact]
    public void MaxChamfer_doesnt_try_past_the_limit()
    {
        // The prism's tries, counted: the limit, which builds (lane SC2, decision 3596; it was the limit, then just below it); none
        // past 1.7 asked of ChFi3d
        Part prism = Prism();
        ShapeList<Edge> outline = Outline(prism);
        var asked = new List<double>();
        bool Works(double d)
        {
            asked.Add(d);
            return prism.Shape.Chamfer(outline, d).IsSuccess;
        }
        double window = 2 * prism.Bounds().Value.Diagonal;
        double most = Shape3DExtensions.Largest(new SizeBound(1.7, 1e-7), Works, window, 0.1, 10, ModelingDiagnostics.ChamferFailed, "chamfer length").Value;
        Assert.Equal(prism.FindMaximumChamferDistance(outline).Value, most);
        Assert.Equal([1.7], asked);

        // Without it, the halving's answer, within 0.1 of a length that works, from 10 tries, each past 1.7 refused at once by the
        // chamfer itself
        asked.Clear();
        double searched = Shape3DExtensions.Largest(null, Works, window, 0.1, 10, ModelingDiagnostics.ChamferFailed, "chamfer length").Value;
        Assert.InRange(searched, 1.7 - 0.11, most);
        Assert.Equal(10, asked.Count);
    }

    [Fact]
    public void The_shorthand_throws_the_same()
    {
        Part prism = Prism();
        var failure = Assert.Throws<ModelingException>(() => prism.ChamferedOrThrow(1.71, null, null, Outline(prism)));
        Assert.Contains("the most that fits is 1.7", failure.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Two_lengths_are_judged_by_the_one_on_the_end()
    {
        // build123d's length goes on the reference face, here the end, and length2 down the side, which is straight
        Part prism = Prism();
        Face end = prism.Faces().OrderBy(f => f.Center().Z).Last();
        Assert.True(Chamfer(prism, Outline(prism), 1, 3, end).IsSuccess);
        Assert.Contains("the most that fits is 1.7", Chamfer(prism, Outline(prism), 1.71, 1, end).Error!.Message, StringComparison.Ordinal);

        // By an angle, length2 is length times its tangent: 1 on the end and 1.71 down the side fits; 1.71 on the end doesn't
        Assert.True(Chamfer(prism, Outline(prism), 1, Angle.FromDegrees(Math.Atan(1.71) * 180 / Math.PI), end).IsSuccess);
        Assert.Contains("the most that fits is 1.7", Chamfer(prism, Outline(prism), 1.71, Angle.FromDegrees(30), end).Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Within_tolerance_of_a_rims_limit_is_the_limit_as_for_a_fillet()
    {
        // A cylinder's top rim at its radius is a cone on a cylinder; 5 + 1e-9 failed, though a fillet of 5 + 1e-9 there gives the
        // same as 5 (decision 2523)
        var cylinder = new Cylinder(5, 10);
        Edge rim = cylinder.Edges().Where(e => e.GeometryKind == GeometryKind.Circle).OrderBy(e => e.Center().Z).Last();
        foreach (double length in new[] { 5 - 1e-9, 5, 5 + 1e-9 })
        {
            Assert.Equal(Math.PI * 25 * 5 * 4 / 3, Chamfer(cylinder, [rim], length).Value.Volume, 1e-6);
            Assert.Equal(Fillet(cylinder, [rim], 5).Value.Volume, Fillet(cylinder, [rim], length).Value.Volume, 1e-9);
        }
    }

    [Fact]
    public void The_most_said_to_fit_past_a_rim_is_the_real_limit()
    {
        // A cylinder of 5 by 4: past the top's radius, the wall's height is the less, and the two rims share it. 20 said 5, and 5
        // then said 4 or 2; now both say what a fillet says (decision 2524)
        var cylinder = new Cylinder(5, 4);
        Edge[] rims = [.. cylinder.Edges().Where(e => e.GeometryKind == GeometryKind.Circle)];
        Edge top = rims.OrderBy(e => e.Center().Z).Last();
        foreach ((Edge[] edges, string most) in new[] { (new[] { top }, "4"), (rims, "2") })
        {
            foreach (double length in new[] { 20.0, 5 })
            {
                Result<Part> refused = Chamfer(cylinder, edges, length);
                Assert.Equal(ModelingDiagnostics.ChamferFailed, refused.Error!.Code);
                Assert.Contains($"the most that fits is {most},", refused.Error.Message, StringComparison.Ordinal);
                Result<Part> round = Fillet(cylinder, edges, length);
                if (round.IsSuccess)
                {
                    // One rim's round goes on past the wall's foot, and says the same limit (kernel decision 88714)
                    Assert.Single(edges);
                    Assert.Equal(5, length);
                    Assert.Contains(round.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd && d.TryGetValue(DiagnosticValue.Limit, out double limit) && Math.Abs(limit - 4) < 1e-8);
                    continue;
                }
                Assert.Contains($"the most that fits is {most},", round.Error!.Message, StringComparison.Ordinal);
            }

            // Given back, it's the limit, which uses up the wall, and is built by a turned tool as a fillet is (unit 18E)
            Result<Part> at = Chamfer(cylinder, edges, double.Parse(most, System.Globalization.CultureInfo.InvariantCulture));
            Assert.True(at.IsSuccess);
            Assert.True(at.Value.IsValid);
        }
    }

    [Fact]
    public void A_rims_chamfer_at_its_limit_is_built_and_proved_by_Pappus()
    {
        // Each volume is the cylinder's less each rim's triangle turned about the axis at its centroid's distance (unit 18E)
        var low = new Cylinder(5, 4);
        Edge[] rims = [.. low.Edges().Where(e => e.GeometryKind == GeometryKind.Circle)];
        Edge top = rims.OrderBy(e => e.Center().Z).Last();
        foreach (double length in new[] { 4 - 1e-9, 4, 4 + 1e-9 })
        {
            Assert.Equal(Math.PI * 100 - 2 * Math.PI * 8 * 11 / 3, Chamfer(low, [top], length).Value.Volume, 1e-6);
        }
        Assert.Equal(Math.PI * 100 - 2 * 2 * Math.PI * 2 * 13 / 3, Chamfer(low, rims, 2).Value.Volume, 1e-6);
        // Past it the cone runs out through the bottom, as if the side went on, saying what fits (kernel decision 3183)
        Assert.Contains(Chamfer(low, [top], 4 + 1e-6).Diagnostics, static d => d.IsError && d.Code == FilletDiagnostics.TooLarge); // but where it's asked to go on (kernel decision 89624)
        Result<Part> past = Chamfer(low, [top], 4 + 1e-6, options: new Kerf.Fillets.ChamferOptions { NarrowFaces = Kerf.Fillets.NarrowFaceChamfer.Continue });
        Assert.True(past.IsSuccess, past.Error?.Message);
        Assert.True(Assert.Single(past.Diagnostics, d => d.Code == FilletDiagnostics.PastFaceEnd).TryGetValue(DiagnosticValue.Limit, out double most));
        Assert.Equal(4, most, 1e-9);
        Assert.Equal(Math.PI * 100 - 2 * Math.PI * 8 * 11 / 3, past.Value.Volume, 1e-4);

        // Both rims of a cylinder of 5 by 10 at 5: a bicone
        var tall = new Cylinder(5, 10);
        Part bicone = Chamfer(tall, tall.Edges().Where(e => e.GeometryKind == GeometryKind.Circle), 5).Value;
        Assert.Equal(2 * Math.PI * 25 * 5 / 3, bicone.Volume, 1e-6);
        Assert.Equal(2, bicone.Faces().Count);
    }

    [Fact]
    public void A_blind_holes_rims_and_a_bosss_mix_convex_with_concave()
    {
        // The blind hole's top rim is convex and its floor concave; at 3 they share its 6 mm wall
        Part blind = new Box(30, 30, 10) - Placement.Translation(new Vector3D(0, 0, 2)) * new Cylinder(4, 6);
        Edge[] rims = [.. blind.Edges().Where(e => e.GeometryKind == GeometryKind.Circle)];
        double holed = 9000 - 96 * Math.PI;
        Assert.Equal(holed - 2 * Math.PI * 4.5 * 5 + 2 * Math.PI * 4.5 * 3, Chamfer(blind, rims, 3).Value.Volume, 1e-6);
        double area = 9 * (1 - Math.PI / 4), offset = 3 * (5.0 / 6 - Math.PI / 4) / (1 - Math.PI / 4);
        Assert.Equal(holed - 2 * Math.PI * area * (4 + offset) + 2 * Math.PI * area * (4 - offset), Fillet(blind, rims, 3).Value.Volume, 1e-6);
        Assert.True(Chamfer(blind, rims, 3.01).IsFailure);
    }
}
