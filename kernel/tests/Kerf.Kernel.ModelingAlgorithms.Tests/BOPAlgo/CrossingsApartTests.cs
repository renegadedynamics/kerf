// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine;
using Kerf.Engine.Booleans.Api;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The pave filler's steps that close a Boolean's faces in their parameters where OCCT leaves them open inside a vertex
/// (<c>SetCrossingsApart</c>; decisions 2276 and 2285 to 2289), each on equal cylinders, one's axis in the other's end
/// plane, a little short of crossing its axis or a little past: the family of decision 2257's sweep.
/// </summary>
public class CrossingsApartTests
{
    private static (Shape Cylinder, Shape Tool) Inputs(double radius, double offset)
    {
        Shape cylinder = Solid.Cylinder(radius, 2 * radius).Value.Shape.Transformed(Transform3D.Translation(new Vector3D(0, 0, -radius))).Value.Shape;
        var turn = Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), Direction3D.UnitX), Angle.FromRadians(Math.PI / 2));
        Shape tool = Solid.Cylinder(radius, 4 * radius).Value.Shape.Transformed(turn).Value.Shape
            .Transformed(Transform3D.Translation(new Vector3D(offset, 2 * radius, radius))).Value.Shape;
        return (cylinder, tool);
    }

    // The cut as the engine makes it, with crossings held apart at so many tolerances (0: OCCT's)
    private static Shape Cut(double radius, double offset, double apart, bool touches = true)
    {
        (Shape cylinder, Shape tool) = Inputs(radius, offset);
        var cut = new Cut();
        var arguments = new NCollection_List<Shape>();
        arguments.Append(cylinder);
        var tools = new NCollection_List<Shape>();
        tools.Append(tool);
        cut.SetArguments(arguments);
        cut.SetTools(tools);
        cut.SetNonDestructive(true);
        cut.SetCrossingsApart(apart, touches);
        cut.Build();
        Assert.True(cut.IsDone);
        return cut.Shape();
    }

    private static int Gaps(Shape shape)
    {
        int gaps = 0;
        for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            gaps += GapClosures.Of(ShapeCasts.Face(faces.Current()))?.Count ?? 0;
        }

        return gaps;
    }

    // The volume as OCCT reads it, with no gap closed
    private static double AsOcct(Shape shape)
    {
        var properties = new Properties();
        MassPropertiesBuilder.VolumeProperties(shape, properties, 1e-9, massOnly: true, closeGaps: false);
        return properties.Mass();
    }

    // The cylinder less half of two equal cylinders' common part, 16/3 r^3, which these offsets change by less than 1e-9 of it
    private static double CutVolume(double radius) => Math.PI * radius * radius * 2 * radius - 8.0 / 3 * radius * radius * radius;

    private static double WidestVertex(Shape shape)
    {
        double widest = 0;
        for (var vertices = new Explorer(shape, ShapeKind.Vertex); vertices.More(); vertices.Next())
        {
            widest = Math.Max(widest, Tool.Tolerance(ShapeCasts.Vertex(vertices.Current())));
        }

        return widest;
    }

    // 1e-10 short of crossing at radius 500, the end circle crosses the tool 3.2e-4 either side of the touch. OCCT's cut is
    // open there, and reads 2e-7 out. Held apart, each crossing is a vertex, the sections' curves end at them exactly, and the
    // cut is closed and reads right (decisions 2285 and 2286)
    [Theory]
    [InlineData(-1e-10)]
    [InlineData(1e-10)]
    public void A_cut_a_little_off_a_touch_is_closed_with_its_crossings_apart(double offset)
    {
        double expected = CutVolume(500), apart = Math.Sqrt(2 * 500 * 1e-10);
        Shape occt = Cut(500, offset, 0);
        Assert.True(Gaps(occt) > 0);
        Assert.True(WidestVertex(occt) > 0.9 * apart);

        Shape made = Cut(500, offset, 10);
        Assert.Equal(0, Gaps(made));
        Assert.True(made.Validate().IsValid);
        Assert.Null(BooleanVolumes.Check(BooleanKind.Cut, [Inputs(500, offset).Cylinder], [Inputs(500, offset).Tool], made, 0));
        Assert.Equal(expected, AsOcct(made), 1e-9 * expected);
        Assert.True(WidestVertex(made) < 0.1 * apart);
    }

    // Past the touch the end circle dips through the tool by less than a tolerance, on the side where it has no vertex. The
    // edge and face step sees one touch and makes one vertex at its middle; given as its two crossings, 1.4e-3 apart at
    // 5e-10, the circle has a vertex at each, within 1e-6 of where the geometry puts them (decision 2286)
    [Fact]
    public void A_touch_that_hides_two_crossings_is_given_as_the_two()
    {
        const double Radius = 500, Offset = 5e-10;
        double apart = Math.Sqrt(2 * Radius * Offset);
        Shape made = Cut(Radius, Offset, 10);
        int found = 0;
        for (var vertices = new Explorer(made, ShapeKind.Vertex); vertices.More(); vertices.Next())
        {
            Point3D at = Tool.Pnt(ShapeCasts.Vertex(vertices.Current()));
            if (Math.Abs(at.Z - Radius) < 1e-9 && Math.Abs(Math.Abs(at.Y) - apart) < 1e-6 && Math.Abs(Math.Abs(at.X) - Radius) < 1e-6)
            {
                found |= at.Y > 0 ? 1 : 2;
            }
        }
        Assert.Equal(3, found);
    }

    // There the walk of one branch stops 4e-5 short of the end circle. Left with a vertex of its own, the branch is open, the
    // face isn't split, and the cut removes nothing: 74% out, which the check refuses. Carried on to the crossing, the cut is
    // closed and right (decision 2287)
    [Fact]
    public void A_curve_that_stops_short_within_a_touch_is_carried_on_to_the_crossing()
    {
        const double Radius = 500, Offset = 5e-10;
        double expected = CutVolume(Radius);
        Shape made = Cut(Radius, Offset, 10);
        Assert.Equal(0, Gaps(made));
        Assert.True(made.Validate().IsValid);
        Assert.Equal(expected, AsOcct(made), 1e-9 * expected);
    }

    // At radius 5 the walk's own tolerance, 3e-4, is more than the crossings are apart, 1e-4 at 1e-9: one vertex covers them
    // whatever is held apart. The pieces of the end circle inside it, which OCCT drops, are taken into their neighbours, and
    // the sections' curves end where the circle does: closed, and right as OCCT reads it (decisions 2285 and 2289)
    [Fact]
    public void A_piece_dropped_inside_a_vertex_is_taken_into_its_neighbour()
    {
        const double Radius = 5, Offset = -1e-9;
        double expected = CutVolume(Radius);
        Shape occt = Cut(Radius, Offset, 0);
        Assert.True(Gaps(occt) > 0);

        Shape made = Cut(Radius, Offset, 10);
        Assert.Equal(0, Gaps(made));
        Assert.True(made.Validate().IsValid);
        Assert.Equal(expected, AsOcct(made), 1e-8 * expected);
        Assert.True(WidestVertex(made) > Math.Sqrt(2 * Radius * -Offset));
    }

    // With no crossing held apart at all the vertices are OCCT's, and the same two steps close the faces
    [Fact]
    public void OCCTs_vertices_are_closed_by_the_same_steps()
    {
        const double Radius = 5, Offset = -1e-9;
        double expected = CutVolume(Radius);
        Shape made = Cut(Radius, Offset, double.PositiveInfinity, touches: false);
        Assert.Equal(0, Gaps(made));
        Assert.True(made.Validate().IsValid);
        Assert.Equal(expected, AsOcct(made), 1e-8 * expected);
    }

    // Off by default: the engine's cut is OCCT's, open inside its vertex, whatever these steps would do
    [Fact]
    public void Off_the_cut_is_as_OCCT_makes_it()
    {
        Shape made = Cut(500, -3e-7, 0);
        Assert.True(Gaps(made) > 0);
        Assert.True(WidestVertex(made) > 0.017);
    }

    // The public Booleans, which make a result open inside a vertex again these ways and keep the one with the fewest gaps
    // (decision 2288), over both sides of the touch and three radii: closed, valid, and right as OCCT reads them
    [Theory]
    [InlineData(500, -1e-10)]
    [InlineData(500, 1e-10)]
    [InlineData(500, 5e-10)]
    [InlineData(500, 1e-12)]
    [InlineData(5, -1e-9)]
    [InlineData(5, 1e-11)]
    [InlineData(50, 0)]
    public void The_public_Booleans_near_a_touch_are_closed_in_their_parameters(double radius, double offset)
    {
        (Shape cylinder, Shape tool) = Inputs(radius, offset);
        double one = Math.PI * radius * radius * 2 * radius, common = 8.0 / 3 * radius * radius * radius;
        foreach ((Shape made, double expected) in new[]
                 {
                     (cylinder.Cut(tool).Value.Shape, one - common),
                     (cylinder.Intersect(tool).Value.Shape, common),
                     (cylinder.Fuse(tool).Value.Shape, 3 * one - common),
                 })
        {
            Assert.Equal(0, Gaps(made));
            Assert.True(made.Validate().IsValid);
            Assert.Equal(expected, AsOcct(made), 1e-8 * expected);
        }
    }

    // Decision 3022 (the owner's perf decision 5): a result made again to close its faces' gaps says so, with how many there
    // were and whether that closed them, as it's slow; a Boolean whose first result had none says nothing of it
    [Fact]
    public void A_result_made_again_to_close_its_gaps_says_so()
    {
        (Shape cylinder, Shape tool) = Inputs(500, 1e-10);
        Assert.True(Gaps(Cut(500, 1e-10, 0)) > 0);
        Result<ShapeWithHistory<Shape>> cut = cylinder.Cut(tool);
        Assert.True(cut.IsSuccess);
        Diagnostic said = Assert.Single(cut.Diagnostics, static d => d.Code == BooleanDiagnostics.MadeAgainClosed);
        Assert.False(said.IsError);
        Assert.Contains("made again with its crossings held apart", said.Message);
        Assert.Contains("and is the result", said.Message);
        Assert.Equal(0, Gaps(cut.Value.Shape));

        Shape plain = Solid.Box(10, 10, 10).Value.Shape.Cut(Solid.Cylinder(2, 20).Value.Shape.Transformed(Transform3D.Translation(new Vector3D(5, 5, -5))).Value.Shape).Value.Shape;
        Assert.DoesNotContain(Solid.Box(10, 10, 10).Value.Shape.Cut(plain).Diagnostics, static d => d.Code == BooleanDiagnostics.MadeAgainClosed);
    }

    private static (double Exact, double Gaps, double InputGaps, double GapsLeft) Values(Diagnostic said)
    {
        Assert.True(said.TryGetValue("exact", out double exact));
        Assert.True(said.TryGetValue("gaps", out double gaps));
        Assert.True(said.TryGetValue("input-gaps", out double inputGaps));
        Assert.True(said.TryGetValue("gaps-left", out double gapsLeft));
        return (exact, gaps, inputGaps, gapsLeft);
    }

    // Decision 3088: a result made again and closed says it's exact, and is: closed, valid, passing the check, the geometry's
    // volume to 1e-9 for each rule, and the cut the same volume as the first result OCCT made, read across its gaps
    [Fact]
    public void A_result_made_again_exact_is_the_geometrys_and_says_so()
    {
        const double Radius = 500, Offset = 1e-10;
        (Shape cylinder, Shape tool) = Inputs(Radius, Offset);
        double one = Math.PI * Radius * Radius * 2 * Radius, common = 8.0 / 3 * Radius * Radius * Radius;
        foreach ((Result<ShapeWithHistory<Shape>> made, BooleanKind kind, double expected) in new[]
                 {
                     (cylinder.Cut(tool), BooleanKind.Cut, one - common),
                     (cylinder.Intersect(tool), BooleanKind.Intersect, common),
                     (cylinder.Fuse(tool), BooleanKind.Fuse, 3 * one - common),
                 })
        {
            Assert.True(made.IsSuccess);
            (double exact, double gaps, double inputGaps, double gapsLeft) = Values(Assert.Single(made.Diagnostics, static d => d.Code == BooleanDiagnostics.MadeAgainClosed));
            Assert.Equal(1, exact);
            Assert.True(gaps > 0);
            Assert.Equal(0, inputGaps);
            Assert.Equal(0, gapsLeft);

            Shape shape = made.Value.Shape;
            Assert.Equal(0, Gaps(shape));
            Assert.True(shape.Validate().IsValid);
            Assert.Null(BooleanVolumes.Check(kind, [cylinder], [tool], shape, 0));
            Assert.Equal(expected, shape.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value, 1e-9 * expected);
        }

        Shape first = Cut(Radius, Offset, 0);
        Assert.True(Gaps(first) > 0);
        double firstVolume = first.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value;
        Assert.Equal(firstVolume, cylinder.Cut(tool).Value.Shape.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value, 1e-9 * firstVolume);
    }

    // Decision 3088: where none of the ways made again leaves fewer gaps, the first result stands with its gaps and says it
    // isn't exact: radius 5000, 1e-12 past crossing, each rule. Lane MADEAGAIN's sweep of this family (6 radii, 13 offsets, the
    // tool turned either way, 468 Booleans) made 407 again, 401 exact; these 6 were the rest
    [Fact]
    public void A_result_whose_gaps_stay_says_it_isnt_exact()
    {
        (Shape cylinder, Shape tool) = Inputs(5000, 1e-12);
        foreach (Result<ShapeWithHistory<Shape>> made in new[] { cylinder.Cut(tool), cylinder.Intersect(tool), cylinder.Fuse(tool) })
        {
            Assert.True(made.IsSuccess);
            Diagnostic said = Assert.Single(made.Diagnostics, static d => d.Code == BooleanDiagnostics.MadeAgainClosed);
            Assert.Contains("the first stands", said.Message);
            (double exact, double gaps, double inputGaps, double gapsLeft) = Values(said);
            Assert.Equal(0, exact);
            Assert.True(gaps > 0);
            Assert.Equal(0, inputGaps);
            Assert.Equal(gaps, gapsLeft);
            Assert.Equal(gapsLeft, Gaps(made.Value.Shape));
        }
    }

    // Decision 3088 (review 1, finding 1): a way made again is kept with gaps still in it, so it isn't exact. The cylinder of
    // radius 5000 cut at its top as above keeps 2 gaps of its own; a second tool whose axis lies in its bottom end plane makes
    // more, and the way kept closes some: leaving as many as its inputs had (along Y, 1e-10 off, a cut), more (along Y,
    // 5e-10 off, a cut: 10). Each says the way is the result, and exact 0, which it would say as 1 if the value asked only
    // whether a way was kept. Along X, 5e-10 off, a common left 1 until its glued edges took their chains' curves on their
    // faces (decision 91102), and now leaves none, so it is exact
    [Theory]
    [InlineData(false, 1e-10, BooleanKind.Cut, 2)]
    [InlineData(false, 5e-10, BooleanKind.Cut, 10)]
    [InlineData(true, 5e-10, BooleanKind.Intersect, 0)]
    public void A_result_made_again_with_gaps_left_isnt_exact(bool alongX, double offset, BooleanKind kind, int left)
    {
        const double Radius = 5000;
        (Shape cylinder, Shape top) = Inputs(Radius, 1e-12);
        Shape gapped = cylinder.Cut(top).Value.Shape;
        Assert.Equal(2, Gaps(gapped));
        // The second tool's axis lies in the bottom end plane, along X or Y, the given distance off the cylinder's axis
        Transform3D turn = alongX
            ? Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), Direction3D.UnitY), Angle.FromRadians(Math.PI / 2))
            : Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), Direction3D.UnitX), Angle.FromRadians(Math.PI / 2));
        Shape bottom = Solid.Cylinder(Radius, 4 * Radius).Value.Shape.Transformed(turn).Value.Shape
            .Transformed(Transform3D.Translation(alongX ? new Vector3D(-2 * Radius, offset, -Radius) : new Vector3D(offset, 2 * Radius, -Radius))).Value.Shape;

        Result<ShapeWithHistory<Shape>> made = kind == BooleanKind.Cut ? gapped.Cut(bottom) : gapped.Intersect(bottom);
        Assert.True(made.IsSuccess);
        Diagnostic said = Assert.Single(made.Diagnostics, static d => d.Code == BooleanDiagnostics.MadeAgainClosed);
        Assert.Contains("and is the result", said.Message);
        (double exact, double gaps, double inputGaps, double gapsLeft) = Values(said);
        Assert.Equal(left == 0 ? 1 : 0, exact);
        Assert.Equal(2, inputGaps);
        Assert.Equal(left, gapsLeft);
        Assert.True(gaps > gapsLeft);
        Assert.Equal(left, Gaps(made.Value.Shape));
        Assert.True(made.Value.Shape.Validate().IsValid);
    }

    // Decision 3088: each outcome's values, the words beside them. A way kept with no gap is exact and with any isn't; where
    // the first stands, whether a way that left fewer was turned away (review 1, finding 1: no input of the sweeps was) or
    // none left fewer, it isn't, and has the first's gaps left
    [Fact]
    public void Each_outcome_says_its_values()
    {
        foreach ((int gaps, int given, int left, bool remade, bool refused, double exact, string says) in new[]
                 {
                     (4, 0, 0, true, false, 1.0, "one of those ways left 0"),
                     (4, 0, 0, true, true, 1.0, "one of those ways left 0"),
                     (14, 2, 2, true, false, 0.0, "one of those ways left 2"),
                     (5, 2, 1, true, true, 0.0, "one of those ways left 1"),
                     (3, 0, 3, false, true, 0.0, "a way that left fewer wasn't valid, failed the check or hadn't the first's volume or area, so the first stands"),
                     (1, 0, 1, false, false, 0.0, "none of those ways left fewer, so the first stands"),
                 })
        {
            Diagnostic said = BooleanOperations.MadeAgainSaid(gaps, given, left, remade, refused);
            Assert.Equal(BooleanDiagnostics.MadeAgainClosed, said.Code);
            Assert.False(said.IsError);
            // An info where exact, as sure as a Boolean never made again; a warning to act on otherwise (decision 91055)
            Assert.Equal(exact == 1 ? Severity.Info : Severity.Warning, said.Severity);
            Assert.Contains(says, said.Message);
            Assert.Equal((exact, (double)gaps, (double)given, (double)left), Values(said));
        }
    }

    // Decision 91057, the owner's rule on Swarf's request 75: an info where exact is 1, or where gaps are left and every one
    // is within tolerance (gaps-left-within-tolerance equal to gaps-left); a warning otherwise. Each case is read from the
    // values a program sees, so the severity and the values can't disagree
    [Fact]
    public void Made_again_is_an_info_where_exact_or_every_gap_left_is_within_tolerance()
    {
        foreach ((int left, bool remade, bool within, Severity expected) in new[]
                 {
                     (0, true, false, Severity.Info),   // exact: no gap at all
                     (0, true, true, Severity.Info),    // exact, vouched for is moot
                     (2, true, true, Severity.Info),    // the centred bowl: 2 gaps left, both within tolerance, exact-valid
                     (2, true, false, Severity.Warning), // bowl sweep placement 5: within a tenth, but fails the exact check
                     (1, false, false, Severity.Warning), // the first stands
                 })
        {
            Diagnostic said = BooleanOperations.MadeAgainSaid(4, 0, left, remade, refused: false, within);
            Assert.True(said.TryGetValue("exact", out double exact));
            Assert.True(said.TryGetValue("gaps-left", out double gapsLeft));
            Assert.True(said.TryGetValue("gaps-left-within-tolerance", out double gapsWithin));
            Assert.Equal(exact == 1 || (gapsLeft > 0 && gapsWithin == gapsLeft) ? Severity.Info : Severity.Warning, said.Severity);
            Assert.Equal(expected, said.Severity);
        }
    }

    // The cut of radius 0.1, 2e-7 off, which decision 2228 failed and decision 2258 passed as right read through its vertex:
    // five gaps, 2.8e-4 apart as OCCT read it. The cylinders' sections there are the ellipses of crossing axes, a little off
    // the faces' edges; their curves on the faces now end where the edges do, and it's closed, OCCT's reading within 2e-9 of the public one
    [Fact]
    public void The_cut_of_radius_a_tenth_nearly_crossing_is_closed()
    {
        const double Radius = 0.1;
        Shape cylinder = Solid.Cylinder(Radius, 2 * Radius).Value.Shape.Transformed(Transform3D.Translation(new Vector3D(0, 0, -Radius))).Value.Shape;
        var turn = Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), Direction3D.UnitX), Angle.FromRadians(-Math.PI / 2));
        Shape tool = Solid.Cylinder(Radius, 4 * Radius).Value.Shape.Transformed(turn).Value.Shape
            .Transformed(Transform3D.Translation(new Vector3D(-2e-7, -2 * Radius, 0.5 * Radius))).Value.Shape;
        Shape made = cylinder.Cut(tool).Value.Shape;
        Assert.Equal(0, Gaps(made));
        Assert.True(made.Validate().IsValid);
        double read = made.IntegrateVolume(new MassOptions { Tolerance = 1e-9 }).Value;
        // The cylinder less the tool's part in it, integrated across x by hand (the tool's chord, clipped by the cylinder's top,
        // times the cylinder's): 0.00206771793222475. Its six section edges grew to 2.0e-7 and 2.6e-7, and OCCT's faces'
        // figure, 0.0020677179295740, moves by 3.4e-12 (1.7e-9 of it) with the point it is taken about: 1.27e-9 short.
        // Closed on the edges' curves (decision 90401, placeholder), 0.0020677179321119 about every point, 5.5e-11 short
        Assert.Equal(0.00206771793222475, read, 1e-10 * read);
        Assert.Equal(read, AsOcct(made), 2e-9 * read);
    }

    // The five results made again that decision 2291 counted wrong, valid and passing the check, 14% and 42% out: each is right,
    // to 1e-10 of the geometry's volume, and the check is right to pass it. They were measured against the first result, which
    // Kerf.Modeling's Boolean makes unchecked, and there the first was the wrong one: a fuse as large as its inputs together, or
    // a cut that removed nothing (unit 15AM)
    [Theory]
    [InlineData(500, 3e-12, true, 10, true)]
    [InlineData(500, 2e-12, false, 10, true)]
    [InlineData(5000, 3e-11, false, 10, true)]
    [InlineData(50000, -1e-7, false, 10, false)]
    [InlineData(50000, -1e-7, false, double.PositiveInfinity, false)]
    public void The_results_made_again_that_were_counted_wrong_are_right(double radius, double offset, bool fuse, double apart, bool touches)
    {
        (Shape cylinder, Shape tool) = Inputs(radius, offset);
        BooleanOperation operation = fuse ? new Fuse() : new Cut();
        var arguments = new NCollection_List<Shape>();
        arguments.Append(cylinder);
        var tools = new NCollection_List<Shape>();
        tools.Append(tool);
        operation.SetArguments(arguments);
        operation.SetTools(tools);
        operation.SetNonDestructive(true);
        operation.SetCrossingsApart(apart, touches);
        operation.Build();
        Assert.True(operation.IsDone);
        Shape made = operation.Shape();

        double one = Math.PI * radius * radius * 2 * radius, common = 8.0 / 3 * radius * radius * radius;
        double expected = fuse ? 3 * one - common : one - common;
        Assert.True(made.Validate().IsValid);
        Assert.Null(BooleanVolumes.Check(fuse ? BooleanKind.Fuse : BooleanKind.Cut, [cylinder], [tool], made, 0));
        Assert.Equal(expected, made.IntegrateVolume(new MassOptions { Tolerance = 1e-8 }).Value, 1e-10 * expected);
    }
}
