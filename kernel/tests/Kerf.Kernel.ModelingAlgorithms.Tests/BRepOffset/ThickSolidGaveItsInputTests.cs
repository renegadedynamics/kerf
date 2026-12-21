// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Measurement;
using Kerf.Engine.Offsets;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// A thick solid that came out as its input is refused, never a success (decision 98501), and made again with the arc join's
/// pipes fitted more closely (decision 98502). OCCT's CHE900 part (offset/shape/A1, <c>offsetshape result s -5 s_1</c>) came
/// out of the 3D offset as the restored solid itself, 9 faces and 2.80312e7, "performed successfully" (OCCT's own script holds
/// that volume): with the pipes at OCCT's 1e-4 the offset's twelve faces made four shells with free edges, the 3D unwinding
/// kept only the opening's face, and glued to the kept faces it closed the input again; OCCT took the count of faces equal to
/// the input's for a null offset.
/// </summary>
public class ThickSolidGaveItsInputTests(Xunit.Abstractions.ITestOutputHelper output)
{
    private static Shape? Dataset(string file)
    {
        string path = Path.Combine(typeof(ThickSolidGaveItsInputTests).Assembly.GetCustomAttributes(typeof(System.Reflection.AssemblyMetadataAttribute), false)
                                       .Cast<System.Reflection.AssemblyMetadataAttribute>().Single(a => a.Key == "OcctTestDataDir").Value.InThisCheckout()!, "brep", file);
        if (!File.Exists(path))
        {
            return null;
        }
        return BrepTools.Read(out Shape shape, path) ? shape : null;
    }

    // The part and its first face, as Draw's explode numbers it (s_1, the opening)
    private static (Shape Part, Face Opening) Part()
    {
        Shape part = Dataset("CHE900_hkg60iob.rle") ?? throw new InvalidOperationException("OCCT's test data is missing: run tools/get-occt-testdata.ps1");
        return (part, ShapeCasts.Face(new Explorer(part, ShapeKind.Face).Current()));
    }

    private static double Area(in Shape shape)
    {
        var properties = new Properties();
        MassPropertiesBuilder.SurfaceProperties(shape, properties);
        return properties.Mass();
    }

    // At OCCT's (and the public API's default) 1e-4 the pipes' first fit is 1e-4 (decision 97811), which gives the part back
    private static MakeOffset ThickSolid(Shape part, Face opening, bool triesTighterPipes, double tolerance = 1.0e-4, double distance = -5)
    {
        var maker = new MakeOffset { TriesTighterPipes = triesTighterPipes };
        maker.Initialize(part, distance, tolerance, global::Kerf.Engine.Offsets.OffsetMode.Skin, false, false, JoinKind.Arc);
        maker.AddFace(opening);
        maker.MakeThickSolid();
        return maker;
    }

    // The wall is the one asked for: valid, inside the part, and holding between 5 times its inner faces' area and 5 times the
    // part's kept faces' (the faces it is moved from sweep at most that, and at least the faces it reaches)
    private static void AssertTheWall(Shape part, Face opening, Shape wall, double scale = 1)
    {
        Assert.Equal(ShapeKind.Solid, wall.Type);
        Assert.True(new Analyzer(wall).IsValid());
        double volume = BRepOffset_MakeOffsetTests.Volume(wall);
        double kept = Area(part) - Area(opening);
        // the inner faces: all the wall's but the kept ones (their area is the part's less the opening's) and the rim, the new face
        // in the opening's plane (z = 0)
        double rim = BRepOffset_MakeOffsetTests.SubShapes(wall, ShapeKind.Face)
                                               .Where(f => f.BoundsOrThrow(optimal: true) is var box && box.Maximum.Z - box.Minimum.Z < 1e-6 && Math.Abs(box.Maximum.Z) < 1e-6)
                                               .Sum(f => Area(f));
        double inner = Area(wall) - kept - rim;
        Assert.InRange(rim, scale * scale, Area(opening));
        Assert.InRange(volume, 5 * scale * inner * (1 - 1e-4), 5 * scale * kept * (1 + 1e-4));
        // the 5 mm wall, nothing like the part's 2.80312e7
        double cube = scale * scale * scale;
        Assert.Equal(2.12816e6 * cube, volume, 2.12816e6 * cube * 1e-5);
        double common = BRepOffset_MakeOffsetTests.Volume(((Solid)part.AllSolids()[0]).Intersect(wall).Value.Shape);
        Assert.Equal(volume, common, volume * 1e-4);
    }

    [Fact]
    public void The_CHE900_parts_wall_is_made_with_closer_pipes()
    {
        (Shape part, Face opening) = Part();
        MakeOffset maker = ThickSolid(part, opening, triesTighterPipes: true);
        Assert.True(maker.IsDone, maker.Error().ToString());
        Assert.False(maker.GaveItsInput);
        Assert.Equal(1.0e-5, maker.LastPipeFit, 1e-12);
        Assert.Equal(20, BRepOffset_MakeOffsetTests.SubShapes(maker.Shape(), ShapeKind.Face).Count);
        AssertTheWall(part, opening, maker.Shape());
    }

    [Fact]
    public void The_CHE900_part_given_back_at_OCCTs_fit_is_refused()
    {
        (Shape part, Face opening) = Part();
        MakeOffset maker = ThickSolid(part, opening, triesTighterPipes: false);
        Assert.False(maker.IsDone);
        Assert.True(maker.GaveItsInput);
        Assert.Equal(global::Kerf.Engine.Offsets.Error.UnknownError, maker.Error());
        Assert.Equal(1.0e-4, maker.LastPipeFit, 1e-12);
    }

    // At Draw's 1e-7, raised to the part's own largest vertex tolerance (EvalMax, 1.73e-6), the first fit is that, and builds
    // the wall with no retry (decision 97811's result for offset/shape/A1)
    [Fact]
    public void At_the_parts_own_tolerance_the_first_fit_builds_the_wall()
    {
        (Shape part, Face opening) = Part();
        MakeOffset maker = ThickSolid(part, opening, triesTighterPipes: false, tolerance: 1.0e-7);
        Assert.True(maker.IsDone, maker.Error().ToString());
        Assert.InRange(maker.LastPipeFit, 1.0e-6, 2.0e-6);
        AssertTheWall(part, opening, maker.Shape());
    }

    // The retry starts again from the faces' own offsets (offsetonface): moved -4 but every kept face -5 of its own, the wall
    // is the 5 mm one, made at the second fit; were the faces' offsets lost on the retry it would be 4 mm
    [Fact]
    public void The_retry_keeps_the_faces_own_offsets()
    {
        (Shape part, Face opening) = Part();
        var maker = new MakeOffset();
        maker.Initialize(part, -4, 1.0e-4, global::Kerf.Engine.Offsets.OffsetMode.Skin, false, false, JoinKind.Arc);
        maker.AddFace(opening);
        foreach (Shape face in BRepOffset_MakeOffsetTests.SubShapes(part, ShapeKind.Face).Where(f => !f.IsSame(opening)))
        {
            maker.SetOffsetOnFace(ShapeCasts.Face(face), -5);
        }
        maker.MakeThickSolid();
        Assert.True(maker.IsDone, $"{maker.Error()} {maker.GaveItsInput}");
        Assert.Equal(1.0e-5, maker.LastPipeFit, 1e-12);
        AssertTheWall(part, opening, maker.Shape());
    }

    // Scaled a thousand times down or up, with the absolute 1e-4 or the offset rule's 1e-5 of the thickness (Kerf.Modeling's,
    // decision 97805), the part is cured or refused, never given back as a success
    [Theory]
    [InlineData(1e-3, 1e-4)]
    [InlineData(1e-3, 5e-8)]
    [InlineData(1e3, 1e-4)]
    [InlineData(1e3, 5e-2)]
    public void Scaled_the_part_is_never_given_back(double scale, double tolerance)
    {
        (Shape part, Face opening) = Part();
        var transform = new Kerf.Engine.Construction.Api.Transform(part, Transform3D.Scale(new Point3D(0, 0, 0), scale), copyGeom: true);
        Shape scaled = transform.Shape();
        Face scaledOpening = ShapeCasts.Face(new Explorer(scaled, ShapeKind.Face).Current());
        double input = BRepOffset_MakeOffsetTests.Volume(scaled);
        Assert.Equal(2.80312e7 * scale * scale * scale, input, 2.80312e7 * scale * scale * scale * 1e-5);
        MakeOffset maker = ThickSolid(scaled, scaledOpening, triesTighterPipes: true, tolerance, distance: -5 * scale);
        bool valid = false;
        double volume = double.NaN;
        if (scale < 1)
        {
            // Scaled down, the engine makes one solid of two shells, not valid (0.0107 where the wall is 0.00213), not the part
            // given back (a known limit, decision 98502); the public Hollow, checked or not, makes it again on a copy scaled by
            // 2^8 (decision 99201), which at 1e-4 (2.56e-2 there) gives the wall, and at 5e-8 (1.28e-5 there) isn't valid
            // either: unchecked, the first invalid solid is given as before, now with the warning that it isn't valid
            Result<ShapeWithHistory<Solid>> unchecked_ = ((Solid)scaled.AllSolids()[0]).Hollow([scaledOpening], -5 * scale,
                                                                                               new OffsetOptions { Tolerance = tolerance, CheckResult = false });
            Assert.True(unchecked_.IsSuccess);
            if (tolerance > 1e-6)
            {
                Assert.Equal(OffsetDiagnostics.Scaled, unchecked_.Diagnostics[0].Code);
                AssertTheWall(scaled, scaledOpening, unchecked_.Value.Shape, scale);
            }
            else
            {
                Assert.False(new Analyzer(unchecked_.Value.Shape).IsValid());
                Assert.Equal(OffsetDiagnostics.Scaled, unchecked_.Diagnostics[^1].Code);
                Assert.Equal(Severity.Warning, unchecked_.Diagnostics[^1].Severity);
            }
        }
        if (maker.IsDone)
        {
            // never the part given back
            Assert.False(maker.GaveItsInput);
            volume = BRepOffset_MakeOffsetTests.Volume(maker.Shape());
            Assert.True(Math.Abs(volume - input) > 1e-3 * input, $"{volume} from {input}");
            // the engine doesn't promise a valid result (the public API checks it); a valid one is the wall
            valid = new Analyzer(maker.Shape()).IsValid();
            if (valid)
            {
                AssertTheWall(scaled, scaledOpening, maker.Shape(), scale);
            }
        }
        else
        {
            Assert.NotEqual(global::Kerf.Engine.Offsets.Error.NoError, maker.Error());
        }
        // The public hollow at that tolerance, checked: the wall or a failure, never anything else
        Result<ShapeWithHistory<Solid>> hollow = ((Solid)scaled.AllSolids()[0]).Hollow([scaledOpening], -5 * scale, new OffsetOptions { Tolerance = tolerance });
        if (hollow.IsSuccess)
        {
            AssertTheWall(scaled, scaledOpening, hollow.Value.Shape, scale);
        }
        output.WriteLine(FormattableString.Invariant(
            $"OFS scaled {scale:G3} tol {tolerance:G3}: engine done {maker.IsDone} (valid {valid}, volume {volume:G6} of {input:G6}), given back {maker.GaveItsInput}, last fit {maker.LastPipeFit:G3}; public hollow {(hollow.IsSuccess ? "the wall" : hollow.Error!.Code.ToString())}"));
    }

    [Fact]
    public void The_public_hollow_makes_the_CHE900_parts_wall_checked_or_not()
    {
        (Shape part, Face opening) = Part();
        Solid solid = (Solid)part.AllSolids()[0];
        foreach (bool check in new[] { true, false })
        {
            Result<ShapeWithHistory<Solid>> wall = solid.Hollow([opening], -5, new OffsetOptions { CheckResult = check });
            Assert.True(wall.IsSuccess, string.Join("; ", wall.Diagnostics.Select(d => d.Message)));
            AssertTheWall(part, opening, wall.Value.Shape);
        }
    }

    // Near misses outwards (review of OFS): a box 10 × 10 × h, every face but its bottom open, made a wall outwards by t is a
    // slab under the bottom, t thick, as many faces as the box (the bottom, its offset, four rims). OCCT zeroed such a wall's
    // offset and left it inside out (+3 gave -300); at t = h it holds the box's own volume, and was refused as the box given
    // back when only the volume's size was compared. Now: the slab, valid, 100 t, its centre t / 2 under the bottom
    [Theory]
    [InlineData(10.0, 3.0, JoinKind.Arc)]
    [InlineData(10.0, 3.0, JoinKind.Intersection)]
    [InlineData(10.0, 10.0, JoinKind.Arc)]
    [InlineData(10.0, 10.0, JoinKind.Intersection)]
    [InlineData(2.0, 2.0, JoinKind.Arc)]
    [InlineData(2.0, 2.0, JoinKind.Intersection)]
    public void A_boxs_bottom_made_a_wall_outwards_is_the_slab_under_it(double h, double t, JoinKind join)
    {
        Shape box = new MakeBox(10, 10, h).Shape();
        var maker = new MakeOffset();
        maker.Initialize(box, t, 1.0e-7, global::Kerf.Engine.Offsets.OffsetMode.Skin, false, false, join);
        foreach (Shape face in BRepOffset_MakeOffsetTests.SubShapes(box, ShapeKind.Face).Where(f => f.BoundsOrThrow(optimal: true).Maximum.Z > 1e-6))
        {
            maker.AddFace(ShapeCasts.Face(face));
        }
        maker.MakeThickSolid();
        Assert.True(maker.IsDone, $"{maker.Error()} {maker.GaveItsInput}");
        Shape slab = maker.Shape();
        Assert.True(new Analyzer(slab).IsValid());
        var properties = new Properties();
        MassPropertiesBuilder.VolumeProperties(slab, properties);
        Assert.Equal(100 * t, properties.Mass(), 1e-6);
        Assert.Equal(-t / 2, properties.CentreOfMass().Z, 1e-6);
        Assert.Equal(6, BRepOffset_MakeOffsetTests.SubShapes(slab, ShapeKind.Face).Count);
        // and through the public API, checked
        Face[] open = [.. BRepOffset_MakeOffsetTests.SubShapes(box, ShapeKind.Face).Where(f => f.BoundsOrThrow(optimal: true).Maximum.Z > 1e-6).Select(f => ShapeCasts.Face(f))];
        Result<ShapeWithHistory<Solid>> wall = ((Solid)box.AllSolids()[0]).Hollow(open, t, new OffsetOptions { Join = join });
        Assert.True(wall.IsSuccess, string.Join("; ", wall.Diagnostics.Select(d => d.Message)));
        Assert.Equal(100 * t, BRepOffset_MakeOffsetTests.Volume(wall.Value.Shape), 1e-6);
    }

    // Near misses: thick solids whose faces were never given back, with no pipes to fit, keep OCCT's first run and their
    // closed-form volumes, as many faces open as kept and more
    [Theory]
    [InlineData(1, 1000 - 8 * 8 * 9)]
    [InlineData(3, 1000 - 9 * 9 * 9)]
    [InlineData(5, 1000 - 10 * 10 * 9)]
    public void A_boxs_thick_solid_is_made_at_the_first_fit(int open, double expected)
    {
        Shape box = new MakeBox(10, 10, 10).Shape();
        // the faces at z = 10, y = 0, x = 10, x = 0, y = 10, in that order: the first open, then a side at a time
        Func<Shape, bool>[] which =
        [
            f => Min(f).Z > 9.5, f => Max(f).Y < 0.5, f => Min(f).X > 9.5, f => Max(f).X < 0.5, f => Min(f).Y > 9.5,
        ];
        var faces = BRepOffset_MakeOffsetTests.SubShapes(box, ShapeKind.Face);
        var maker = new MakeOffset();
        maker.Initialize(box, -1, 1.0e-7, global::Kerf.Engine.Offsets.OffsetMode.Skin, false, false, JoinKind.Arc);
        for (int i = 0; i < open; i++)
        {
            maker.AddFace(ShapeCasts.Face(faces.Single(which[i])));
        }
        maker.MakeThickSolid();
        Assert.True(maker.IsDone, $"{maker.Error()} {maker.GaveItsInput}");
        Assert.False(maker.GaveItsInput);
        Assert.Equal(0, maker.LastPipeFit); // no pipe: a box's edges are convex, moved inwards
        Assert.Equal(expected, BRepOffset_MakeOffsetTests.Volume(maker.Shape()), 1e-6);
        Assert.True(new Analyzer(maker.Shape()).IsValid());

        static Point3D Min(Shape f) => f.BoundsOrThrow(optimal: true).Minimum;
        static Point3D Max(Shape f) => f.BoundsOrThrow(optimal: true).Maximum;
    }
}
