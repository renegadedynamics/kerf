// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Row 18 of the 0.11 API review (OPS-A, decision 3112): values typed where they were objects or strings.
using Kerf.Construction;
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Objects;

public class TypedValuesTests
{
    public static TheoryData<string> Extents => ["shape", "vertex", "edge", "wire", "face", "shell", "solid", "compound", "object", "axis", "placement", "frame", "point"];

    [Theory]
    [MemberData(nameof(Extents))]
    public void A_curve_extent_says_what_it_holds_and_gives_it_by_its_type(string kind)
    {
        var box = new Box(2, 2, 2);
        Solid solid = box.Solids()[0];
        CurveExtent extent = kind switch
        {
            "shape" => box.Shape,
            "vertex" => box.Vertices()[0],
            "edge" => box.Edges()[0],
            "wire" => box.Faces()[0].OuterWire().Value,
            "face" => box.Faces()[0],
            "shell" => solid.Shells()[0],
            "solid" => solid,
            "compound" => (Compound)TopoUtil.MakeCompound([box.Shape]),
            "object" => box,
            "axis" => Axis3D.XAxis,
            "placement" => Placement.Translation(1, 2, 3),
            "frame" => Frame3D.XZ,
            _ => new Point3D(1, 2, 3),
        };
        var expected = kind switch
        {
            "axis" => CurveExtentKind.Axis,
            "placement" => CurveExtentKind.Placement,
            "frame" => CurveExtentKind.Frame,
            "point" => CurveExtentKind.Point,
            _ => CurveExtentKind.Shape,
        };
        Assert.Equal(expected, extent.Kind);
        Assert.Equal(expected == CurveExtentKind.Shape, extent.TryGet(out Shape shape));
        Assert.Equal(expected == CurveExtentKind.Point, extent.TryGet(out Point3D point));
        Assert.Equal(expected == CurveExtentKind.Placement, extent.TryGet(out Placement placement));
        Assert.Equal(expected == CurveExtentKind.Frame, extent.TryGet(out Frame3D frame));
        Assert.Equal(expected == CurveExtentKind.Axis, extent.TryGet(out Axis3D axis));
        switch (expected)
        {
            case CurveExtentKind.Shape:
                Assert.False(shape.IsDefault);
                if (kind == "object")
                    Assert.True(shape.IsSame(box.Shape));
                break;
            case CurveExtentKind.Point:
                Assert.Equal(new Point3D(1, 2, 3), point);
                break;
            case CurveExtentKind.Placement:
                Assert.Equal(Placement.Translation(1, 2, 3), placement);
                break;
            case CurveExtentKind.Frame:
                Assert.Equal(Frame3D.XZ, frame);
                break;
            case CurveExtentKind.Axis:
                Assert.Equal(Axis3D.XAxis, axis);
                break;
        }
    }

    [Fact]
    public void A_default_curve_extent_holds_nothing_and_says_so()
    {
        Assert.Throws<InvalidOperationException>(() => default(CurveExtent).Kind);
        Assert.False(default(CurveExtent).TryGet(out Shape _));
        Assert.Equal("", default(CurveExtent).ToString());
    }

    [Fact]
    public void A_placement_list_is_made_from_one_kind_of_value_each_as_the_list_of_objects_made_it()
    {
        Point3D[] points = [new(1, 2, 3), new(-4, 5, 0)];
        Assert.Equal(points.Select(p => Placement.At(p)), new PlacementList(points[0], points[1]));
        Assert.Equal(points.Select(p => Placement.At(p)), new PlacementList(points.ToList()));
        var box = new Box(2, 4, 6);
        Assert.Equal(box.Vertices().Select(v => Placement.At(v.Point)), new PlacementList(box.Vertices()));
        Assert.Equal([Placement.FromFrame(Frame3D.XZ)], new PlacementList([Frame3D.XZ]));
        Assert.Equal([Placement.FromFrame(Frame3D.At(new Point3D(1, 0, 0), zDirection: new Vector3D(0, 1, 0)))],
                     new PlacementList([new Axis3D(new Point3D(1, 0, 0), Direction3D.UnitY)]));
        Assert.Equal(box.Faces().Select(f => Placement.FromFrame(Frame3D.Of(f))), new PlacementList(box.Faces()));
        Assert.Equal([Placement.Translation(1, 0, 0)], new PlacementList([Placement.Translation(1, 0, 0)]));
    }

    [Fact]
    public void A_placement_on_a_face_that_isnt_planar_is_a_failure_of_the_geometry()
    {
        var round = new Cylinder(1, 2).Faces().Where(GeometryKind.Cylinder);
        var thrown = Assert.Throws<ModelingException>(() => new PlacementList(round));
        var error = thrown.Diagnostics.Single(d => d.IsError);
        Assert.Equal(ModelingDiagnostics.NotPlanar, error.Code);
        Assert.True(error.Shapes.Single().IsSame(round[0]));
        KerfAssert.Throws<ArgumentNullException>(() => new PlacementList((IEnumerable<Face>)null!));
    }

    [Fact]
    public void A_face_that_isnt_planar_has_no_plane_and_gives_the_default_frame()
    {
        var cylinder = new Cylinder(1, 2);
        Assert.False(cylinder.Faces().Where(GeometryKind.Cylinder).Single().TryGetPlane(out var none));
        Assert.Equal(default, none);
        Assert.True(cylinder.Faces().Where(GeometryKind.Plane).OrderBy(Axis3D.ZAxis).Last().TryGetPlane(out var top));
        Assert.Equal(1, top.Origin.Z, 12);
        Assert.False(default(Face).TryGetPlane(out var empty));
        Assert.Equal(default, empty);
    }
}
