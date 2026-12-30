// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Features;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>Offsets and features (docs/api/offsets-features.md; unit 10L2).</summary>
public class OffsetFeatureTests
{
    private static Face Top(Solid box) => box.AllFaces().MaxBy(f => f.AllVertices().Min(v => v.Point.Z));

    private static double MaxX(Shape shape) => shape.AllVertices().Max(v => v.Point.X);

    [Fact]
    public void A_box_offset_outwards_grows_with_its_history()
    {
        Solid box = Solid.Box(10, 10, 10).Value;
        ShapeWithHistory<Shape> grown = box.Offset(1, new OffsetOptions { Join = JoinKind.Intersection }).Value;
        Assert.Equal(11, MaxX(grown.Shape), 6);
        Assert.Equal(6, grown.Shape.AllFaces().Length);
        Assert.Single(grown.History.Generated(box.AllFaces()[0]));
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => box.Offset(0));
    }

    [Fact]
    public void A_hollow_box_has_an_opening_and_walls()
    {
        Solid box = Solid.Box(10, 10, 10).Value;
        ShapeWithHistory<Solid> shelled = box.Hollow([Top(box)], -1).Value;
        Assert.Equal(11, shelled.Shape.AllFaces().Length);
        Assert.NotEmpty(shelled.History.Generated(box.AllFaces()[0]));
        KernelAssert.Throws<ArgumentException>(() => box.Hollow([Face.FromWire(ConstructionTests.Square(1, 50)).Value], -1));
    }

    [Fact]
    public void An_offset_in_the_plane_of_a_skew_wire_fails()
    {
        Wire skew = Wire.Polygon([new(0, 0, 0), new(1, 0, 0), new(1, 1, 1), new(0, 1, 0)], closed: true).Value;
        var outline = skew.Offset2D(0.1);
        Assert.False(outline.IsSuccess);
        Assert.StartsWith("offset.", outline.Error!.Code.Value, StringComparison.Ordinal);
    }

    [Fact]
    public void A_face_thickens_into_a_solid_and_a_wire_offsets_in_its_plane()
    {
        Face square = Face.FromWire(ConstructionTests.Square(10)).Value;
        ShapeWithHistory<Solid> slab = square.Thicken(2).Value;
        Assert.Equal(6, slab.Shape.AllFaces().Length);
        Shape outline = square.Offset2D(1, new Offset2DOptions { Join = JoinKind.Intersection }).Value.Shape;
        Assert.Equal(11, MaxX(outline), 6);
        KernelAssert.Throws<ArgumentException>(() => Solid.Box(1, 1, 1).Value.Shape.Thicken(1));
    }

    [Fact]
    public void Offsets_are_cancelled_by_their_token()
    {
        using var source = new CancellationTokenSource();
        source.Cancel();
        Solid box = Solid.Box(10, 10, 10).Value;
        Assert.Throws<OperationCanceledException>(() => box.Offset(1, cancellationToken: source.Token));
    }

    [Fact]
    public void A_draft_tilts_side_faces_and_names_the_face_it_cant()
    {
        Solid box = Solid.Box(10, 10, 10).Value;
        Face side = box.AllFaces().First(f => f.AllVertices().All(v => Math.Abs(v.Point.X) < 1e-9));
        var basePlane = new Plane3D(Point3D.Origin, Direction3D.UnitZ);
        ShapeWithHistory<Shape> drafted = box.Draft([side], Direction3D.UnitZ, Angle.FromRadians(5 * Math.PI / 180), basePlane).Value;
        Assert.Equal(6, drafted.Shape.AllFaces().Length);
        Assert.Single(drafted.History.Generated(side));
        Assert.Contains(drafted.Shape.AllVertices(), v => Math.Abs(Math.Abs(v.Point.X) - 10 * Math.Tan(5 * Math.PI / 180)) < 1e-6);

        Face top = Top(box);
        var cant = box.Draft([top], Direction3D.UnitZ, Angle.FromRadians(5 * Math.PI / 180), basePlane);
        Assert.False(cant.IsSuccess);
        Assert.Equal(FeatureDiagnostics.DraftFaceFailed, cant.Error!.Code);
    }

    [Fact]
    public void A_draft_tilted_past_the_far_side_is_a_wedge()
    {
        // 60 degrees about the foot of a side of a 10 box takes its top 17.3 in, past the opposite side: a triangle is left standing on the
        // foot (decision 88302), where OCCT's draft fails
        Solid box = Solid.Box(10, 10, 10).Value;
        Face side = box.AllFaces().First(f => f.AllVertices().All(v => Math.Abs(v.Point.X) < 1e-9));
        Shape wedge = box.Draft([side], Direction3D.UnitZ, Angle.FromRadians(60 * Math.PI / 180), new Plane3D(Point3D.Origin, Direction3D.UnitZ)).Value.Shape;
        Assert.Equal(500 / Math.Tan(Math.PI / 3), wedge.IntegrateVolume().Value, 1e-6);
        Assert.Equal(5, wedge.AllFaces().Length);
        Assert.True(Kerf.Healing.HealingOperations.Validate(wedge).IsValid);
    }

    [Fact]
    public void A_draft_of_a_compound_tilted_past_the_far_side_fails_in_plain_words()
    {
        // Only one solid's draft is made past that (above). 60 degrees about the foot of a side of a 10 box takes its top 17.3 in, past the opposite side: the failure was
        // OCCT's status name, "The draft failed (EdgeRecomputation)." (decision 2883)
        Solid box = Solid.Box(10, 10, 10).Value;
        Face side = box.AllFaces().First(f => f.AllVertices().All(v => Math.Abs(v.Point.X) < 1e-9));
        var tooFar = Compound.Create([box, Solid.Box(new Point3D(20, 0, 0), new Point3D(30, 10, 10)).Value.Shape]).Draft([side], Direction3D.UnitZ, Angle.FromRadians(60 * Math.PI / 180), new Plane3D(Point3D.Origin, Direction3D.UnitZ));
        Assert.True(tooFar.IsFailure);
        Assert.Equal(FeatureDiagnostics.DraftFaceFailed, tooFar.Error!.Code);
        Assert.Equal("The draft couldn't be built: where a drafted face meets a face beside it, the new edge between them couldn't be computed. This "
                     + "happens most often when the angle tilts a face so far that it would reach a face of the shape across from it; a smaller angle, or "
                     + "a neutral plane about which the faces are drafted less far, may build.", tooFar.Error.Message);
        Assert.DoesNotContain("Recomputation", tooFar.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_boss_extruded_up_to_a_height_and_a_split_face()
    {
        Solid box = Solid.Box(10, 10, 10).Value;
        Face top = Top(box);
        Face profile = Face.FromWire(Wire.Polygon([new(3, 3, 10), new(6, 3, 10), new(6, 6, 10), new(3, 6, 10)], closed: true).Value).Value;
        ShapeWithHistory<Shape> boss = box.ExtrudeUntil(profile, top, Angle.FromRadians(0), new ExtrudeUntilOptions { Until = ExtrudeExtent.Height, Height = 5 }).Value;
        Assert.Equal(15, boss.Shape.AllVertices().Max(v => v.Point.Z), 6);
        KernelAssert.Throws<ArgumentException>(() => box.ExtrudeUntil(profile, top, Angle.FromRadians(0), new ExtrudeUntilOptions { Until = ExtrudeExtent.Face }));

        Edge across = Edge.Line(new(5, 0, 10), new(5, 10, 10)).Value;
        ShapeWithHistory<Shape> split = box.SplitFaces([(top, (Shape)across)]).Value;
        Assert.Equal(7, split.Shape.AllFaces().Length);
        Assert.Equal(2, split.History.Modified(top).Count);
    }
}
