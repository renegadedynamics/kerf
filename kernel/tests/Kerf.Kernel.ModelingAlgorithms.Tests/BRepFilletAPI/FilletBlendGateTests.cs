// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>What a fillet of one radius or a chamfer takes past the ends of its edges (decision 88401): right, said or refused, never silent; and what is
/// right isn't refused.</summary>
public class FilletBlendGateTests(ITestOutputHelper output)
{
    // Told to go on past a face too narrow for it, which a chamfer is refused for otherwise (decision 89624)
    private static readonly ChamferOptions GoOn = new() { NarrowFaces = NarrowFaceChamfer.Continue };

    private static readonly string[] Ways = ["fillet", "chamfer"];

    private static Shape Block(double x0, double y0, double z0, double x1, double y1, double z1) =>
        Solid.Box(x1 - x0, y1 - y0, z1 - z0, new Frame3D(new Point3D(x0, y0, z0), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    private static Shape Rod(Point3D at, Vector3D way, double radius, double length) =>
        Solid.Cylinder(radius, length, new Frame3D(at, new Direction3D(way), new Direction3D(way.Cross(Math.Abs(way.Z) > 0.5 ? new Vector3D(1, 0, 0) : new Vector3D(0, 0, 1))))).Value.Shape;

    // An outline in x and z, 60 along y
    private static Shape Outline(params (double X, double Z)[] corners) =>
        Face.FromWire(Wire.Polygon([.. corners.Select(static c => new Point3D(c.X, 0, c.Z))], closed: true).Value).Value.Extrude(new Vector3D(0, 60, 0)).Value.Shape;

    private static double Volume(Shape shape) => shape.IntegrateVolume().Value;

    private static Edge EdgeAt(Shape shape, Point3D at) => shape.AllEdges().Where(static e => !Kerf.Engine.Topology.Brep.Tool.Degenerated(e)).MinBy(e =>
    {
        var curve = new EdgeCurveAdaptor(e);
        double first = curve.FirstParameter(), last = curve.LastParameter();
        return Enumerable.Range(0, 201).Min(i => curve.Value(first + (last - first) * i / 200).DistanceTo(at));
    });

    private static Result<ShapeWithHistory<Shape>> Blended(Shape part, Point3D at, double size, string how, ChamferOptions? options = null) => how == "fillet"
        ? part.Fillet([new EdgeFillet(EdgeAt(part, at), size)])
        : part.Chamfer([EdgeChamfer.Symmetric(EdgeAt(part, at), size)], options);

    private static Shape Ended(string end) => end switch
    {
        "square" => Outline((0, 0), (80, 0), (80, 40), (0, 40)),
        "leaning in" => Outline((0, 0), (74, 0), (80, 40), (0, 40)),
        "leaning out" => Outline((0, 0), (90, 0), (80, 40), (0, 40)),
        "step" => Outline((0, 0), (90, 0), (90, 38), (80, 38), (80, 40), (0, 40)),
        _ => throw new ArgumentOutOfRangeException(nameof(end)),
    };

    /// <summary>What is sunk in the face at the edge's end, wholly or partly in the blend: cut from the plain part's blend, whichever way it goes in. Some the
    /// algorithm itself can't build, and says so; none is refused as reached. One that breaks the edge in two leaves a piece by the end, which the blend of the
    /// long one takes too: said (decision 95008), and nothing is of the others.</summary>
    [Theory]
    [InlineData("square", 1, 0, 0, 0)]
    [InlineData("square", 1, 0.4, -0.3, 3)]
    [InlineData("leaning in", 1, 0, 0, 0)]
    [InlineData("leaning out", 1, 0, 0, 0)]
    [InlineData("leaning out", 1, 0.5, 0.2, 0)]
    public void A_dimple_at_an_edges_end_is_cut_from_the_blend(string end, double x, double y, double z, int broken)
    {
        Vector3D way = new(x, y, z);
        way *= 1 / way.Magnitude;
        int built = 0, said = 0;
        foreach (double depth in new[] { 0.4, 12 })
        {
            foreach ((double from, double down) in new[] { (1.0, 1.0), (2.5, 1.5), (0.8, 4) })
            {
                Shape plain = Ended(end), tool = Rod(new Point3D(80, from, 40 - down) - depth * way, way, 0.4, 40), part = plain.Cut(tool).Value.Shape;
                // The pieces the edge along y = 0, z = 40 is in
                int pieces = part.AllEdges().Count(static e => new EdgeCurveAdaptor(e) is var c && new[] { c.FirstParameter(), (c.FirstParameter() + c.LastParameter()) / 2, c.LastParameter() }
                    .All(t => Math.Abs(c.Value(t).Y) + Math.Abs(c.Value(t).Z - 40) < 1e-6));
                Assert.InRange(pieces, 1, 2);
                foreach (string how in Ways)
                {
                    Result<ShapeWithHistory<Shape>> made = Blended(part, new Point3D(40, 0, 40), 5, how), alone = Blended(plain, new Point3D(40, 0, 40), 5, how);
                    if (made.IsFailure)
                    {
                        output.WriteLine($"{how} {depth} {from}: {made.Error!.Code}: {made.Error.Message}");
                        Assert.NotEqual(FilletDiagnostics.ReachesFeature, made.Error.Code);
                        continue;
                    }
                    built++;
                    Assert.Equal(Volume(alone.Value.Shape.Cut(tool).Value.Shape), Volume(made.Value.Shape), 1e-5);
                    Diagnostic[] past = [.. made.Diagnostics.Where(static d => d.Code == FilletDiagnostics.PastEdgeEnd)];
                    if (pieces == 2)
                    {
                        said++;
                        Assert.Contains("the rest of that edge too", Assert.Single(past).Message, StringComparison.Ordinal);
                    }
                    else
                    {
                        Assert.Empty(past);
                    }
                }
            }
        }
        Assert.Equal(broken, said);
        output.WriteLine($"{built} of 12 built");
        Assert.True(built >= 10, $"{built} built");
    }

    /// <summary>What stands at the edge's end: whole, refused, or cut along with the edge and said.</summary>
    [Theory]
    [InlineData("square")]
    [InlineData("leaning in")] // The way back to the edge crossed the end face at its top corner, and a lug went without a word
    [InlineData("leaning out")]
    [InlineData("step")]
    public void What_stands_at_an_edges_end_is_never_lost_in_silence(string end)
    {
        foreach ((string what, Shape tool) in new[]
        {
            ("lug flush with the wall", Block(70, 0, 34, 95, 3, 37)), ("lug in the blend", Block(70, 0, 36.5, 95, 1, 37.5)), ("lug set back", Block(70, 0.5, 35, 95, 2, 37.4)),
            ("pin", Rod(new(70, 1, 37), new(1, 0, 0), 0.5, 25)), ("plate", Block(70, 0, 36, 95, 60, 37.5)),
        })
        {
            Shape plain = Ended(end), part = plain.Fuse(tool).Value.Shape.Simplify().Value.Shape;
            foreach (string how in Ways)
            {
                Result<ShapeWithHistory<Shape>> made = Blended(part, new Point3D(40, 0, 40), 6, how, GoOn), alone = Blended(plain, new Point3D(40, 0, 40), 6, how, GoOn);
                if (made.IsFailure)
                {
                    output.WriteLine($"{what}, {how}: {made.Error!.Code}: {made.Error.Message}");
                    continue;
                }
                double off = Volume(made.Value.Shape) - Volume(alone.Value.Shape.Fuse(tool).Value.Shape);
                output.WriteLine($"{what}, {how}: built, {off:G4} from the plain part's with it");
                Assert.True(Math.Abs(off) < 1e-5 || made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastEdgeEnd), $"{what}, {how}: {off} gone without a word");
            }
        }
    }

    /// <summary>A round or a chamfer deeper than the step past the edge's end goes on over the step's lower part, and says so; a shallower one stops at the riser.</summary>
    [Theory]
    [InlineData("fillet")]
    [InlineData("chamfer")]
    public void One_deeper_than_a_step_says_that_it_goes_on(string how)
    {
        Shape step = Ended("step"), dimpled = step.Cut(Rod(new(84, 3, 37), new(0, 0, 1), 0.3, 2)).Value.Shape;
        Result<ShapeWithHistory<Shape>> deep = Blended(step, new Point3D(40, 0, 40), 5, how), shallow = Blended(step, new Point3D(40, 0, 40), 1.5, how), whole = Blended(dimpled, new Point3D(40, 0, 40), 5, how);
        Assert.Equal(Severity.Warning, Assert.Single(deep.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd).Severity);
        Assert.True(shallow.IsSuccess);
        Assert.DoesNotContain(shallow.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);

        // A dimple in the lower part is no reason to refuse it. The chamfer's border runs through this one, which the algorithm can't build
        if (how == "fillet")
        {
            Assert.True(whole.IsSuccess, whole.Error?.Message);
            Assert.Equal(Volume(deep.Value.Shape) - Math.PI * 0.09, Volume(whole.Value.Shape), 1e-5);
        }
    }

    /// <summary>A hole slanting out through the edge's end, most of whose wall the blend takes: what is left of it isn't filled in without a word.</summary>
    [Theory]
    [InlineData(1)]
    [InlineData(-1)]
    public void A_slanted_hole_by_the_end_isnt_filled_in(int lean)
    {
        Shape plain = Face.FromWire(Wire.Polygon([new Point3D(0, 0, 0), new Point3D(80, 0, 0), new Point3D(80 + lean * 28.11, 60, 0), new Point3D(0, 60, 0)], closed: true).Value).Value.Extrude(new Vector3D(0, 0, 40)).Value.Shape;
        var way = new Vector3D(0.46, -0.07, -0.34);
        Shape tool = Rod(new Point3D(76.95, 0, 40) - 4 * way, way, 1.23, 100), part = plain.Cut(tool).Value.Shape;
        foreach (string how in Ways)
        {
            Result<ShapeWithHistory<Shape>> made = Blended(part, new Point3D(40, 0, 40), 3.98, how), alone = Blended(plain, new Point3D(40, 0, 40), 3.98, how);
            output.WriteLine($"{how}: {(made.IsFailure ? made.Error!.Message : $"{Volume(made.Value.Shape):F5}, plain {Volume(alone.Value.Shape):F5}")}");
            if (made.IsSuccess)
            {
                Assert.Equal(Volume(alone.Value.Shape.Cut(tool).Value.Shape), Volume(made.Value.Shape), 1e-5);
            }
            else
            {
                Assert.Equal(FilletDiagnostics.ReachesFeature, made.Error!.Code);
            }
        }
    }

    /// <summary>One run of an edge that a nick cuts in two: the nick is no reason to refuse it.</summary>
    [Theory]
    [InlineData(4)]
    [InlineData(8)]
    public void A_nick_in_the_edge_is_no_reason_to_refuse_it(double deep)
    {
        Shape plain = Ended("square"), tool = Block(50, -1, 40 - deep, 56, deep, 41), part = plain.Cut(tool).Value.Shape;
        foreach (string how in Ways)
        {
            Result<ShapeWithHistory<Shape>> made = Blended(part, new Point3D(20, 0, 40), 2, how);
            Assert.True(made.IsSuccess, $"{how}: {made.Error?.Message}");
            output.WriteLine($"{how} {deep}: {Volume(part) - Volume(made.Value.Shape):F5} taken; {string.Join(", ", made.Diagnostics.Select(static d => d.Code))}");
        }
    }

    /// <summary>Round corners of a chain: each edge's end is where the next one goes on, not something passed.</summary>
    [Fact]
    public void A_chain_round_corners_says_nothing()
    {
        Shape part = Face.FromWire(Wire.Polygon([new(0, 0, 0), new(60, 0, 0), new(60, 25, 0), new(25, 25, 0), new(25, 60, 0), new(0, 60, 0)], closed: true).Value).Value.Extrude(new Vector3D(0, 0, 20)).Value.Shape;
        Edge[] top = [.. part.AllEdges().Distinct().Where(static e => e.AllVertices().All(static v => Math.Abs(Kerf.Engine.Topology.Brep.Tool.Pnt(v).Z - 20) < 1e-9))];
        Assert.Equal(6, top.Length);
        foreach (double size in new[] { 1.0, 6 })
        {
            foreach (Result<ShapeWithHistory<Shape>> made in new[] { part.Fillet([.. top.Select(e => new EdgeFillet(e, size))]), part.Chamfer([.. top.Select(e => EdgeChamfer.Symmetric(e, size))]) })
            {
                Assert.True(made.IsSuccess, made.Error?.Message);
                Assert.DoesNotContain(made.Diagnostics, static d => d.Code == FilletDiagnostics.PastEdgeEnd);
            }
        }
    }

    /// <summary>A narrow strip beside the edge that runs on smoothly into a face curving up from it: a round wider than the strip rests on that face, and what it
    /// takes there isn't behind the strip's plane.</summary>
    [Theory]
    [InlineData("fillet")]
    [InlineData("chamfer")]
    public void One_wider_than_a_strip_that_curves_up_is_built(string how)
    {
        var up = new Circle3D(new Frame3D(new Point3D(2, 0, 70), new Direction3D(0, -1, 0), Direction3D.UnitX), 30);
        Point3D top = new(2 + 30 * Math.Sin(0.6), 0, 70 - 30 * Math.Cos(0.6));
        Shape part = Face.FromWire(Wire.FromEdges([Edge.Line(new(0, 0, 0), new(0, 0, 40)).Value, Edge.Line(new(0, 0, 40), new(2, 0, 40)).Value,
            Edge.Arc(up, Angle.FromRadians(-Math.PI / 2), Angle.FromRadians(0.6 - Math.PI / 2)).Value, Edge.Line(top, new(top.X, 0, 0)).Value, Edge.Line(new(top.X, 0, 0), new(0, 0, 0)).Value]).Value).Value.Extrude(new Vector3D(0, 60, 0)).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = Blended(part, new Point3D(0, 30, 40), 5, how);
        output.WriteLine($"{how}: {made.Error?.Message ?? $"{Volume(part) - Volume(made.Value.Shape):F4} taken"}");
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.InRange(Volume(part) - Volume(made.Value.Shape), 100, 1500);
    }

    /// <summary>Solids of a compound that overlap: a face of one that lay inside the other all along wasn't buried by the blend.</summary>
    [Theory]
    [InlineData("fillet")]
    [InlineData("chamfer")]
    public void One_on_a_solid_that_overlaps_another_is_built(string how)
    {
        Shape first = Block(0, 0, 0, 40, 40, 40), second = Block(25, 10, 10, 70, 30, 60), both = Compound.Create([first, second]);
        Result<ShapeWithHistory<Shape>> alone = Blended(first, new Point3D(0, 20, 40), 4, how), made = Blended(both, new Point3D(0, 20, 40), 4, how);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Volume(alone.Value.Shape) + Volume(second), Volume(made.Value.Shape), 1e-5);

        // One over the edge itself: what the blend takes is inside it
        Shape over = Block(-5, -5, 34, 45, 45, 46);
        made = Blended(Compound.Create([first, over]), new Point3D(0, 20, 40), 4, how);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Volume(alone.Value.Shape) + Volume(over), Volume(made.Value.Shape), 1e-5);
    }

    /// <summary>The same compound, but where the blend adds: a fill that goes into another solid that stood clear of the first is a new crossing (decision 88711), and one of a solid that lay in it all along isn't.</summary>
    [Theory]
    [InlineData(2.3, true)]
    [InlineData(-3, false)]
    public void A_fill_into_another_solid_of_the_compound_is_refused(double gap, bool refused)
    {
        // An L, and a rod along the round of its inside edge's fill; or the rod down in the L's foot
        Shape ell = Block(0, 0, 0, 60, 40, 10).Fuse(Block(0, 0, 9, 10, 40, 40)).Value.Shape;
        Shape rod = Solid.Cylinder(0.8, 20, new Frame3D(new Point3D(10 + gap, 10, 10 + gap), Direction3D.UnitY, Direction3D.UnitX)).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = Blended(Compound.Create([ell, rod]), new Point3D(10, 20, 10), 8, "fillet");
        if (refused)
        {
            Assert.True(made.IsFailure || made.Diagnostics.Any(), "the fill went into the rod without a word");
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Volume(ell) + Volume(rod) + (1 - Math.PI / 4) * 64 * 40, Volume(made.Value.Shape), 1e-5);
    }

    /// <summary>OCCT's own parts. The first's fillet leaves a tolerance of 7.5: the Boolean that puts the bore back was tried with a fuzzy value of 75, on a part 7 thick, and didn't end
    /// (decision 88405). The second's ends where six edges meet, in a loose patch, which is said (it was refused, for a face made again as it was; decision 88404).</summary>
    [Theory]
    [InlineData("buc60127-part.rle", 5, 1.1312, true)]
    [InlineData("CFI_13_g1ffo.rle", 14, 2.5398, false)]
    public void One_that_leaves_a_great_tolerance_ends_and_is_said(string file, int edge, double radius, bool refused)
    {
        string path = Path.Combine(typeof(FilletBlendGateTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                       .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(static a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", file);
        if (!File.Exists(path))
        {
            return;
        }
        Assert.True(Kerf.Engine.Topology.Tools.BrepTools.Read(out Shape part, path));
        // About 3 s. One that doesn't end is stopped, and fails the test
        using var stop = new CancellationTokenSource(TimeSpan.FromMinutes(3));
        Result<ShapeWithHistory<Shape>> made = part.Fillet([new EdgeFillet(part.AllEdges()[edge], radius)], cancellationToken: stop.Token);
        output.WriteLine(made.Error?.Message ?? "built");
        if (refused)
        {
            Assert.Equal(FilletDiagnostics.ReachesFeature, made.Error?.Code);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.CornerPatched);
    }
}
