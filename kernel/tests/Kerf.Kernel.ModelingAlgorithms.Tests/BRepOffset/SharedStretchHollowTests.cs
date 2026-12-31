// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Healing.Checks;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Hollows whose section edges cross a short way before their ends, through the public API: the crossings the first form
/// of decision 3553's rule dropped (the review of lane OFX), and what a failure says of the faces left without a boundary
/// (decision 3555).
/// </summary>
public class SharedStretchHollowTests
{
    // A cylinder of radius 11, 20 high, with a flat cut at x = -chord
    private static Shape DPrism(double chord) =>
        BooleanOperations.Intersect([Primitives.Cylinder(11, 20).Value.Shape.AsShape()],
                                    [Primitives.Box(new Point3D(-chord, -20, -1), new Point3D(20, 20, 21)).Value.Shape.AsShape()]).Value.Shape;

    private static Face Top(Shape part) => part.AllFaces().MaxBy(f => f.BoundsOrThrow(optimal: true).Minimum.Z);

    // A flat of sagitta 1e-5 (0.03 wide), the part hollowed 1 inwards with its top open. On the floor's offset the flat's
    // section (a line) crosses the cylinder's (an arc) at the cavity's two corners at 1.4e-3 rad, 0.0007 before both
    // edges' ends, where the two are 1e-6 apart: within the tolerance asked, so the rule's first form read the stretch
    // past the crossing as shared, dropped the crossing and the hollow was refused (offset.failed, and on the scaled copy
    // too). The edges part on the crossing's other side, so it is a crossing: the wall has its nine faces, as before the
    // rule. Its volume is the closed form's to within what its grown tolerance allows (it is warned of where that is more
    // than a hundred times the tolerance asked): the flat's corners are made to 1.4e-3, with or without the rule
    [Theory]
    [InlineData(1e-4, 0)]
    [InlineData(1e-5, 0)]
    [InlineData(1e-6, 0)]
    [InlineData(1e-7, 0)]
    [InlineData(1e-6, 777.123)]
    public void A_cylinder_with_a_shallow_flat_is_hollowed(double tolerance, double shift)
    {
        Shape part = DPrism(11 - 1e-5);
        if (shift != 0)
        {
            part = part.Transformed(Transform3D.Translation(new Vector3D(shift, shift, shift)), copyGeometry: true).Value.Shape;
        }
        Solid solid = (Solid)part.AllSolids()[0];
        Result<ShapeWithHistory<Solid>> wall = solid.Hollow([Top(part)], -1, new OffsetOptions { Tolerance = tolerance });
        Assert.True(wall.IsSuccess, string.Join(" | ", wall.Diagnostics.Select(d => $"{d.Code}: {d.Message}")));
        Assert.True(new Analyzer(wall.Value.Shape).IsValid());
        Assert.Equal(9, wall.Value.Shape.AllFaces().Length);
        Assert.DoesNotContain(wall.Diagnostics, d => d.Code == OffsetDiagnostics.Scaled);
        // pi (121 x 20 - 100 x 19), less the two flats' slivers (under 1e-5); measured 1633.523, 0.105 short, the corners'
        // tolerance of 1.4e-3 over the cavity's wall
        Assert.InRange(wall.Value.Shape.IntegrateVolumeOrThrow(), 1633.628 - 0.2, 1633.628 + 0.2);
    }

    // A D shaft with an ordinary flat, its top open, which the engine can't hollow, is made another way (decision 89302)
    [Fact]
    public void A_shaft_with_a_flat_is_hollowed()
    {
        Shape shaft = DPrism(6);
        Shape wall = ((Solid)shaft.AllSolids()[0]).Hollow([Top(shaft)], -1, new OffsetOptions { Tolerance = 1e-4 }).Value.Shape;
        static double Section(double r, double flat) => r * r * (Math.PI - Math.Acos(flat / r)) + flat * Math.Sqrt(r * r - flat * flat);
        Assert.Equal(20 * Section(11, 6) - 19 * Section(10, 5), wall.IntegrateVolumeOrThrow(), 1e-3);
    }

    // A failure names the offset faces left without a boundary, in its message and as the value faces-without-loops
    // (decision 3555): the input given back (a D shaft with an ordinary flat, which the engine can't hollow: its
    // flat's and its cylinder's offsets are left untrimmed; asked unchecked, as checked it is made another way), and an open shell (a box's wall half the box, where the
    // faces meet: none left without a boundary)
    [Fact]
    public void A_failure_carries_the_count_of_faces_without_loops()
    {
        Shape shaft = DPrism(6);
        Result<ShapeWithHistory<Solid>> back = ((Solid)shaft.AllSolids()[0]).Hollow([Top(shaft)], -1, new OffsetOptions { Tolerance = 1e-4, CheckResult = false });
        Assert.False(back.IsSuccess);
        Assert.Equal(OffsetDiagnostics.Failed, back.Error!.Code);
        Assert.True(back.Error.TryGetValue("faces-without-loops", out double left));
        Assert.Equal(2, left);
        Assert.Contains("2 of the offset's faces came out with no boundary", back.Error.Message);

        Shape box = Primitives.Box(100, 100, 100).Value.Shape.AsShape();
        Result<ShapeWithHistory<Solid>> open = ((Solid)box.AllSolids()[0]).Hollow([Top(box)], -50, new OffsetOptions());
        Assert.False(open.IsSuccess);
        Diagnostic shellOpen = Assert.Single(open.Diagnostics, d => d.Code == OffsetDiagnostics.ShellOpen);
        Assert.True(shellOpen.TryGetValue("faces-without-loops", out double none));
        Assert.Equal(0, none);
        Assert.True(shellOpen.TryGetValue("edges", out double edges));
        Assert.True(edges > 0);
    }

    // Kerf.Modeling's letter h (Liberation Sans, tapered 1 degree over 1, its top open; the part as Kerf.Modeling makes it,
    // exported), walls 0.1 inwards at a tolerance of 1e-4, asked as Kerf.Modeling's Offset with openings asks. Pairs of its
    // section edges run together for half their length (1e-7 apart, 20 to 31 points found on each by the 2D intersection,
    // 33 on the review's run), and one of them comes in from one side, crosses, and leaves to the other. The rule's first
    // form dropped every point of such a pair: no vertex, and the walls closed a solid that isn't valid, refused only by
    // the validity check. Now each long pair keeps three of its points, each a crossing with its turn read from the two
    // sides of its stretch, and the turns alternate: the edges cross once net.
    // The part still isn't built, and is refused loudly: one face's offset comes out of loop building with no boundary
    // and the shell is open, as it was before the lane. What stops it is beside the rule: between the crossing and the
    // long stretch the two sections bound a lens 3.6e-5 deep, more than the edges can differ by (their tolerances are
    // 1e-7 to 1.3e-5) and less than the tolerance asked, which the loop builder can't close; a rule that read the
    // tolerance asked as together would swallow it, and with it the shallow flat's crossings above
    [Fact]
    public void The_letter_hs_sections_that_cross_through_a_long_stretch_keep_their_crossing()
    {
        using Stream stream = typeof(SharedStretchHollowTests).Assembly.GetManifestResourceStream("BRepOffset.Issues.letter-h-tapered.brep")!;
        Shape part = ReadBrep(stream);
        Face[] top = [.. part.AllFaces().Where(f => f.BoundsOrThrow(optimal: true).Minimum.Z > 1 - 1e-6)];
        Assert.Single(top);
        var pairs = new List<(int Points, IReadOnlyList<(Point3D At, int Turn)> Made)>();
        bool first = true;
        Result<ShapeWithHistory<Shape>> wall;
        using (OffsetOperations.Scaled.OnRetry(_ => first = false))
        using (Kerf.Engine.Offsets.Inter2d.OnStretches((points, made) =>
        {
            if (first)
            {
                pairs.Add((points, made));
            }
        }))
        {
            wall = part.ThickSolid(top, -0.1, new OffsetOptions { Tolerance = 1e-4, Join = JoinKind.Arc, IntersectAllFaces = true, RemoveInternalEdges = true });
        }
        var longOnes = pairs.Where(p => p.Points >= 20).ToList();
        string read = string.Join("; ", longOnes.Select(p => $"{p.Points} points, turns {string.Join(",", p.Made.Select(m => m.Turn))}"));
        // On the Mac no pair reaches 20 points (the longest have 15, 11 and 10), and the wall is refused as invalid; 0.13.1 refuses it so there too. For
        // 0.15.0. The two of 15 and 11 keep five crossings each where Windows' keep three: one net either way. The one of 10 only touches (two points,
        // neither with a turn), so 11 is where this Mac's pairs part, not a limit with a reason of its own.
        // Only a refusal will do: the letter's sides are slanted splines, so there is no volume apart from Kerf's to hold a wall to
        if (OperatingSystem.IsMacOS() && longOnes.Count == 0)
        {
            var crossing = pairs.Where(p => p.Points >= 11).ToList();
            string all = string.Join("; ", pairs.Where(p => p.Points >= 10).Select(p => $"{p.Points} points, turns {string.Join(",", p.Made.Select(m => m.Turn))}"));
            Assert.True(crossing.Count > 0, "no pair of 11 points or more: " + all);
            Assert.All(crossing, p =>
            {
                int[] turns = [.. p.Made.Select(m => m.Turn)];
                Assert.True(turns.Length >= 3 && turns.Length % 2 == 1 && turns.All(t => t != 0), all);
                Assert.True(turns.Zip(turns.Skip(1)).All(t => t.First == -t.Second), all);
            });
            Assert.False(wall.IsSuccess, "made, and there is no volume to hold it to");
            Assert.Equal(DiagnosticCode.InvalidResult, wall.Error!.Code);
            return;
        }
        Assert.True(longOnes.Count > 0, "no long pair");
        // three crossings each, turning one way, back and the first way again: a crossing, the lens, and the long stretch
        // left to the other side; one crossing net, where the first form made none
        Assert.All(longOnes, p =>
        {
            Assert.True(p.Made.Count == 3 && p.Made.All(m => m.Turn != 0), read);
            Assert.True(p.Made[0].Turn == -p.Made[1].Turn && p.Made[1].Turn == -p.Made[2].Turn, read);
        });

        Assert.False(wall.IsSuccess);
        Assert.False(first);
        Diagnostic open = Assert.Single(wall.Diagnostics, d => d.Code == OffsetDiagnostics.ShellOpen);
        Assert.True(open.TryGetValue("faces-without-loops", out double left));
        Assert.Equal(1, left);
    }

    private static Shape ReadBrep(Stream stream)
    {
        using var reader = new StreamReader(stream);
        Kerf.Engine.Topology.Tools.BrepTools.Read(out Shape shape, reader);
        return shape;
    }
}
