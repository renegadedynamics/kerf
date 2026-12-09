// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Members no test named until unit 12R (direct-members.md): the STEP and BREP options and read limits, as documented
/// and by what they do to what's written or read; a box's equality; and the offset options that change nothing for a
/// box, which must then give the box's own offset.
/// </summary>
public class OptionsDirectTests
{
    // Reports in the order they come, on the caller's thread (Progress<T> posts them elsewhere)
    private sealed class Recorder : IProgress<double>
    {
        public List<double> Values { get; } = [];

        public void Report(double value) => Values.Add(value);
    }

    private static string StepText(Shape theShape, StepWriteOptions? theOptions = null)
    {
        var aStream = new MemoryStream();
        Assert.True(Step.Write(theShape, aStream, theOptions).IsSuccess);
        return Encoding.ASCII.GetString(aStream.ToArray());
    }

    private static MemoryStream Stream(string theText) => new(Encoding.ASCII.GetBytes(theText));

    [Fact]
    public void Read_limits_default_as_documented_and_refuse_what_passes_them()
    {
        ReadLimits d = ReadLimits.Default;
        Assert.Equal(1L << 30, d.MaxBytes);
        Assert.Equal(20_000_000, d.MaxEntities);
        Assert.Equal(1_000, d.MaxDepth);
        Assert.Equal(50_000_000, d.MaxTriangles);
        Assert.Equal(1_000_000, d.MaxNodes);
        var aTight = new ReadLimits { MaxEntities = 10, MaxDepth = 4, MaxNodes = 2, MaxTriangles = 12 };
        Assert.Equal((10, 4, 2, 12L), (aTight.MaxEntities, aTight.MaxDepth, aTight.MaxNodes, aTight.MaxTriangles));

        // a box's STEP has hundreds of entities
        string aText = StepText(Fixtures.Box());
        Result<ModelNode> aRefused = Step.Read(Stream(aText), new StepReadOptions { Limits = new ReadLimits { MaxEntities = 10 } });
        Assert.False(aRefused.IsSuccess);
        Assert.Equal("exchange.limit-exceeded", aRefused.Error!.Code.Value);
        Assert.True(Step.Read(Stream(aText), new StepReadOptions { Limits = new ReadLimits { MaxEntities = 10_000 } }).IsSuccess);
    }

    [Fact]
    public void Step_read_options_default_as_documented()
    {
        StepReadOptions d = StepReadOptions.Default;
        Assert.True(d.Heal);
        Assert.True(d.ReadProductNames);
        Assert.False(d.ReadExternalReferences);
        Assert.Equal(ReadLimits.Default, d.Limits);
        var aSet = new StepReadOptions { ReadExternalReferences = true, Limits = new ReadLimits { MaxDepth = 7 } };
        Assert.True(aSet.ReadExternalReferences);
        Assert.Equal(7, aSet.Limits.MaxDepth);
    }

    [Fact]
    public void A_file_reads_with_its_progress_reported_and_its_references_followed_or_not()
    {
        string aPath = Path.Combine(Path.GetTempPath(), $"kerf-12r-{Guid.NewGuid():N}.stp");
        try
        {
            File.WriteAllText(aPath, StepText(Fixtures.Box()), Encoding.ASCII);
            foreach (bool aReferences in new[] { false, true })
            {
                var aRecorder = new Recorder();
                Result<ModelNode> aRead = Step.Read(aPath, new StepReadOptions { ReadExternalReferences = aReferences }, aRecorder, CancellationToken.None);
                Assert.True(aRead.IsSuccess, aRead.Error?.Message);
                // a file with no references reads the same either way
                Assert.Equal(6000, aRead.Value.Shape!.Value.IntegrateVolume().Value, 1e-6);
                Assert.NotEmpty(aRecorder.Values);
                Assert.All(aRecorder.Values, v => Assert.InRange(v, 0, 1));
                Assert.Equal(1, aRecorder.Values[^1], 9);
            }
            using var aCancelled = new CancellationTokenSource();
            aCancelled.Cancel();
            Assert.ThrowsAny<OperationCanceledException>(() => Step.Read(aPath, null, null, aCancelled.Token));
        }
        finally
        {
            File.Delete(aPath);
        }
    }

    [Fact]
    public void Step_write_options_default_as_documented_and_pcurves_can_be_left_out()
    {
        StepWriteOptions d = StepWriteOptions.Default;
        Assert.Equal(LengthUnit.Millimeter, d.Unit);
        Assert.True(d.WriteParametricCurves);
        Assert.Equal(StepUncertainty.Average, d.Uncertainty);
        Assert.Equal(StepSchema.Ap214, d.Schema);

        // a box's edges have their curves on both faces, which are written unless asked not to be
        string aWith = StepText(Fixtures.Box()), aWithout = StepText(Fixtures.Box(), new StepWriteOptions { WriteParametricCurves = false });
        Assert.False(new StepWriteOptions { WriteParametricCurves = false }.WriteParametricCurves);
        Assert.Contains("PCURVE", aWith);
        Assert.DoesNotContain("PCURVE", aWithout);
        Assert.True(aWithout.Length < aWith.Length);
        Result<ModelNode> aRead = Step.Read(Stream(aWithout));
        Assert.True(aRead.IsSuccess);
        Assert.Equal(6000, aRead.Value.Shape!.Value.IntegrateVolume().Value, 1e-6);
    }

    [Fact]
    public void Brep_write_options_default_as_documented()
    {
        BrepWriteOptions d = BrepWriteOptions.Default;
        Assert.False(d.Binary);
        Assert.True(d.WithTriangles);
        Assert.False(d.WithNormals);
        var aSet = new BrepWriteOptions { Binary = true, WithTriangles = false, WithNormals = true };
        Assert.Equal((true, false, true), (aSet.Binary, aSet.WithTriangles, aSet.WithNormals));
    }

    [Fact]
    public void Boxes_are_equal_by_their_corners()
    {
        BoundingBox a = BoundingBox.Of(new Point3D(0, 0, 0), new Point3D(1, 2, 3));
        BoundingBox b = new(new Point3D(0, 0, 0), new Point3D(1, 2, 3));
        BoundingBox c = a.Including(new Point3D(4, 0, 0));
        Assert.True(a.Equals(b));
        Assert.True(a == b);
        Assert.False(a != b);
        Assert.False(a.Equals(c));
        Assert.True(a != c);
        Assert.False(a == c);
        // empty boxes are equal to each other and to nothing else
        Assert.True(BoundingBox.Empty == default);
        Assert.True(BoundingBox.Empty != a);
        // a solid's box, asked twice, is the same box
        Solid aBox = Fixtures.Box();
        Assert.True(aBox.Bounds(optimal: false).Value == aBox.Bounds(optimal: false).Value);
    }

    [Fact]
    public void Offset_options_that_change_nothing_for_a_box_give_its_own_offset()
    {
        // a box of 4 grown by 1 with arcs: the box, its slabs, quarter cylinders on its edges and spheres at its corners
        Solid aBox = Solid.Box(4, 4, 4).Value;
        double aRounded = 64 + (6 * 16) + (12 * 4 * Math.PI / 4) + (4.0 / 3 * Math.PI);
        foreach (OffsetOptions anOptions in new[]
        {
            new OffsetOptions { Tolerance = 1e-5 },
            new OffsetOptions { IntersectAllFaces = true },
            new OffsetOptions { RemoveInternalEdges = true },
        })
        {
            Result<ShapeWithHistory<Shape>> aGrown = aBox.Offset(1, anOptions);
            Assert.True(aGrown.IsSuccess, aGrown.Error?.Message);
            Assert.Equal(aRounded, aGrown.Value.Shape.IntegrateVolume().Value, 5);
        }
        Assert.Equal(1e-5, new OffsetOptions { Tolerance = 1e-5 }.Tolerance);
        Assert.True(new OffsetOptions { IntersectAllFaces = true, RemoveInternalEdges = true } is { IntersectAllFaces: true, RemoveInternalEdges: true });
    }

    [Theory]
    [InlineData(LengthUnit.Millimeter, ".MILLI.")]
    [InlineData(LengthUnit.Micrometer, ".MICRO.")]
    [InlineData(LengthUnit.Centimeter, ".CENTI.")]
    [InlineData(LengthUnit.Meter, "SI_UNIT($,.METRE.)")]
    [InlineData(LengthUnit.Inch, "INCH")]
    [InlineData(LengthUnit.Foot, "FOOT")]
    public void A_shape_written_in_a_unit_reads_back_in_millimetres_by_its_factor(LengthUnit theUnit, string theMarker)
    {
        // the unit is the shape's: the box's 10 by 20 by 30 are written as so many of it, and read back in millimetres,
        // so its volume grows by the cube of the unit's millimetres
        string aText = StepText(Fixtures.Box(), new StepWriteOptions { Unit = theUnit });
        Assert.Equal(theUnit, new StepWriteOptions { Unit = theUnit }.Unit);
        Assert.Contains(theMarker, aText);
        Result<ModelNode> aRead = Step.Read(Stream(aText));
        Assert.True(aRead.IsSuccess, aRead.Error?.Message);
        double k = theUnit.MillimetersPerUnit(), aVolume = 6000 * k * k * k;
        Assert.Equal(aVolume, aRead.Value.Shape!.Value.IntegrateVolume().Value, aVolume * 1e-9);
    }

    public static TheoryData<string> Solids() => ["cone", "sphere", "torus", "half cone", "ring", "lofted", "holed"];

    private static (Shape Shape, double Volume) SolidOf(string theName)
    {
        switch (theName)
        {
            case "cone":
                return (Solid.Cone(5, 0, 12).Value.Shape, Math.PI * 25 * 12 / 3);
            case "sphere":
                return (Solid.Sphere(3).Value.Shape, 4.0 / 3 * Math.PI * 27);
            case "torus":
                return (Solid.Torus(10, 2).Value.Shape, 2 * Math.PI * Math.PI * 10 * 4);
            case "half cone":
                return (Solid.Cone(5, 2, 10, Angle.FromRadians(Math.PI)).Value.Shape, Math.PI * 10 / 3 * (25 + 10 + 4) / 2);
            case "ring":
            {
                // a square section 1 by 1 at radius 5 to 6, turned all the way round: Pappus at 5.5
                Face aSection = Face.FromWire(Wire.Polygon([new(5, 0, 0), new(6, 0, 0), new(6, 0, 1), new(5, 0, 1)], closed: true).Value).Value;
                return (aSection.Revolve(Axis3D.ZAxis).Value.Shape, 2 * Math.PI * 5.5);
            }
            case "lofted":
            {
                // squares of 4 and 2, 6 apart: a frustum of a pyramid
                Wire aBottom = Wire.Polygon([new(0, 0, 0), new(4, 0, 0), new(4, 4, 0), new(0, 4, 0)], closed: true).Value;
                Wire aTop = Wire.Polygon([new(1, 1, 6), new(3, 1, 6), new(3, 3, 6), new(1, 3, 6)], closed: true).Value;
                return (Sweeps.Loft([aBottom, aTop], new LoftOptions { MakeSolid = true, Ruled = true }).Value.Shape, 6.0 / 3 * (16 + 8 + 4));
            }
            default:
            {
                Solid aBlock = Solid.Box(10, 10, 10).Value;
                Solid aHole = Solid.Cylinder(2, 20, new Frame3D(new Point3D(5, 5, -5), Direction3D.UnitZ)).Value;
                return (aBlock.Cut(aHole).Value.Shape, 1000 - (Math.PI * 4 * 10));
            }
        }
    }

    [Theory]
    [MemberData(nameof(Solids))]
    public void A_solid_written_and_read_keeps_its_volume(string theName)
    {
        // apexes, poles, seams and holes go through STEP's degenerate edges, vertex loops and inner loops
        (Shape aShape, double aVolume) = SolidOf(theName);
        Assert.Equal(aVolume, aShape.IntegrateVolume().Value, aVolume * 1e-6);
        Result<ModelNode> aRead = Step.Read(Stream(StepText(aShape)));
        Assert.True(aRead.IsSuccess, aRead.Error?.Message);
        Assert.Equal(aVolume, aRead.Value.Shape!.Value.IntegrateVolume().Value, aVolume * 1e-6);
    }

    [Fact]
    public void A_model_built_by_its_properties_is_written_and_read_as_built()
    {
        // an assembly, made field by field, 100 along X, of a red box and a cylinder: STEP keeps the names, the colour,
        // where each is, and their volumes
        var aRed = new Color(1, 0, 0);
        var aBody = new ModelNode { Name = "Body", Color = aRed, Shape = Fixtures.Box() };
        var aLid = new ModelNode { Name = "Lid", Shape = Fixtures.Cylinder() };
        var aPlacement = new Placement(Transform3D.Translation(new Vector3D(100, 0, 0)));
        var anAssembly = new ModelNode { Name = "Pair", Placement = aPlacement, Children = [aBody, aLid] };
        Assert.Equal(aPlacement, anAssembly.Placement);
        Assert.Equal(new Placement(), aBody.Placement);
        Assert.Null(aBody.Mesh);
        Assert.False(anAssembly.IsPart);
        var aStream = new MemoryStream();
        Assert.True(Step.Write(anAssembly, aStream).IsSuccess);
        aStream.Position = 0;
        ModelNode aRead = Step.Read(aStream).Value;
        // a placed root goes in a product of its own, as STEP places a component in its parent; within it, the pair
        ModelNode aPair = aRead.Name == "Pair" ? aRead : Assert.Single(aRead.Children);
        Assert.Equal("Pair", aPair.Name);
        Assert.Equal(2, aPair.Children.Length);
        ModelNode aReadBody = aPair.Children.Single(c => c.Name == "Body");
        Assert.Equal(aRed, aReadBody.Color);
        Shape aAll = aRead.ToShape().Value;
        Assert.Equal(6000 + Fixtures.Cylinder().IntegrateVolume().Value, aAll.IntegrateVolume().Value, 1e-3);
        // the cylinder of radius 5 about the origin, moved 100 along X, is the leftmost
        Assert.Equal(95, aAll.Bounds(optimal: true).Value.Minimum.X, 1e-6);
        // a node changed by `with` is another node
        ModelNode aRenamed = aBody with { Name = "Frame" };
        Assert.Equal("Frame", aRenamed.Name);
        Assert.Equal("Body", aBody.Name);
    }

    public static TheoryData<string> Built() => ["swept", "filleted", "varying fillet", "fused"];

    private static Shape BuiltOf(string theName)
    {
        switch (theName)
        {
            case "swept":
            {
                // a circle swept along a helix: B-spline faces throughout
                Wire aProfile = Wire.FromEdges([Edge.Circle(new Circle3D(new Frame3D(new Point3D(5, 0, 0), Direction3D.UnitY), 0.5)).Value]).Value;
                return Sweeps.Sweep(aProfile, Sweeps.Helix(5, 4, 8).Value).Value.Shape;
            }
            case "filleted":
            {
                Solid aBox = Solid.Box(10, 10, 10).Value;
                return aBox.Fillet([.. aBox.AllEdges()], 1).Value.Shape;
            }
            case "varying fillet":
            {
                Solid aBox = Solid.Box(10, 10, 10).Value;
                return FilletOperations.Fillet(aBox, [new EdgeFillet(aBox.AllEdges()[0], 1, EndRadius: 2)]).Value.Shape;
            }
            default:
            {
                Solid aBox = Solid.Box(10, 10, 10).Value;
                Solid aRod = Solid.Cylinder(2, 20, new Frame3D(new Point3D(5, 5, 5), Direction3D.UnitX)).Value;
                return aBox.Fuse(aRod).Value.Shape;
            }
        }
    }

    [Theory]
    [MemberData(nameof(Built))]
    public void A_built_solid_written_and_read_keeps_its_volume_and_area(string theName)
    {
        Shape aShape = BuiltOf(theName);
        double aVolume = aShape.IntegrateVolume().Value, anArea = aShape.IntegrateArea().Value;
        Result<ModelNode> aRead = Step.Read(Stream(StepText(aShape)));
        Assert.True(aRead.IsSuccess, aRead.Error?.Message);
        Assert.Equal(aVolume, aRead.Value.Shape!.Value.IntegrateVolume().Value, Math.Abs(aVolume) * 1e-6);
        Assert.Equal(anArea, aRead.Value.Shape!.Value.IntegrateArea().Value, anArea * 1e-6);
    }
}
