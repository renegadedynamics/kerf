using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

/// <summary>
/// An operation that makes something of faces, given something with none (a sketch of points, a curve), fails with
/// <c>modeling.no-faces</c>, where it gave an empty part as a success; a fillet or chamfer of a sketch whose faces have
/// loose points beside them fails with <c>modeling.mixed-dimensions</c>, where it threw (Swarf's request 12). Nothing
/// at all still gives nothing (<see cref="EmptyShapeOperationsTests"/>).
/// </summary>
public class NoFacesTests
{
    private static readonly Sketch s_points = new([(Shape)global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(2, 2, 0))]);
    private static readonly Curve s_curve = new([(Shape)global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value]);
    private static readonly Edge s_path = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10)).Value;

    private static Sketch Mixed() => new([.. new Rectangle(10, 10).Faces().Select(f => (Shape)f), global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(2, 2, 0))]);

    private static void NoFaces<T>(Result<T> result, string message, int shapes = 1)
    {
        Assert.True(result.IsFailure);
        Assert.Equal(ModelingDiagnostics.NoFaces, result.Error!.Code);
        Assert.Equal(message, result.Error.Message);
        Assert.Equal(shapes, result.Error.Shapes.Length);
    }

    [Fact]
    public void Swarfs_example_is_refused()
    {
        // On 0.8.0 a success holding nothing: volume 0, no diagnostics
        NoFaces(Extrude(s_points, 5), "There's nothing to extrude: no faces were given, only 1 vertex.");
        Assert.True(Extrude(s_points, 5).Error!.Shapes[0].IsVertex());
    }

    [Fact]
    public void Extruding_a_curve_or_points_is_refused()
    {
        NoFaces(Extrude((Shape)s_curve, 5), "There's nothing to extrude: no faces were given, only 1 edge.");
        NoFaces(Extrude(s_points, Until.Next, new Box(10, 10, 10)), "There's nothing to extrude: no faces were given, only 1 vertex.");
        var several = new Sketch([(Shape)global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(1, 1, 0)), global::Kerf.Construction.ShapeFactory.VertexAt(new Point3D(2, 2, 0)),
                                  global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(1, 0, 0)).Value]);
        NoFaces(Extrude(several, 5), "There's nothing to extrude: no faces were given, only 2 vertices and 1 edge.", 3);
    }

    [Fact]
    public void The_other_profile_operations_refuse_it_too()
    {
        NoFaces(Revolve(s_points, Axis3D.YAxis), "There's nothing to revolve: no faces were given, only 1 vertex.");
        NoFaces(Revolve([s_points, new Sketch()], Axis3D.YAxis), "There's nothing to revolve: no faces were given, only 1 vertex.");
        NoFaces(Sweep(s_points, s_path), "There's nothing to sweep: no faces or curves were given, only 1 vertex.");
        NoFaces(Thicken(s_points, 1), "There's nothing to thicken: no faces were given, only 1 vertex.");
        NoFaces(Thicken((Shape)s_curve, 1), "There's nothing to thicken: no faces were given, only 1 edge.");
        // A loft threw "More than one wire is required"
        var up = Placement.At(new Point3D(0, 0, 5));
        NoFaces(Loft([new Rectangle(4, 4), s_points.Moved(up)]), "There's nothing to loft through: section 2 of 2 has no faces, only 1 vertex.");
        NoFaces(Loft([new Rectangle(4, 4), s_curve.Moved(up)]), "There's nothing to loft through: section 2 of 2 has no faces, only 1 edge.");
    }

    [Fact]
    public void What_has_faces_is_made_as_before()
    {
        // The loose point beside the faces is left out, as build123d leaves it
        Assert.Equal(500, Extrude(Mixed(), 5).Value.Volume, 6);
        Assert.Equal(1000, Thicken(Mixed(), 10).Value.Volume, 6);
        Assert.Equal(1000, ((Part)Sweep(Mixed(), s_path).Value.Shape).Volume, 6);
        // A curve sweeps into a face, and nothing still gives nothing
        Assert.Equal(10, ((Sketch)Sweep((Shape)s_curve, s_path).Value.Shape).Area, 6);
        Assert.True(Extrude(new Sketch(), 5).Value.IsEmpty);
        Assert.True(Extrude(ShapeList<Face>.Empty, 5).Value.IsEmpty);
        Assert.True(Revolve([new Sketch()], Axis3D.YAxis).Value.IsEmpty);
    }

    [Fact]
    public void A_fillet_or_chamfer_of_a_sketch_with_loose_points_fails()
    {
        // Swarf's example threw ArgumentException "Invalid object dimension"
        var mixed = Mixed();
        var r = Fillet(mixed, mixed.Vertices(), 1);
        Assert.Equal(ModelingDiagnostics.MixedDimensions, r.Error!.Code);
        Assert.Equal("Can't fillet a shape that mixes 1 face with 1 vertex: a fillet works on shapes of one dimension. Fillet the faces on their own.",
                     r.Error.Message);
        Assert.True(r.Error.Shapes is [var loose] && loose.IsVertex());
        Assert.Equal(ModelingDiagnostics.MixedDimensions, Chamfer(mixed, mixed.Vertices(), 1).Error!.Code);
        // The faces on their own fillet as before
        var faces = new Sketch(mixed.Faces());
        Assert.True(Fillet(faces, faces.Vertices(), 1).IsSuccess);
    }

    [Fact]
    public void The_codes_are_stable()
    {
        Assert.Equal("modeling.no-faces", ModelingDiagnostics.NoFaces.Value);
        Assert.Equal("modeling.mixed-dimensions", ModelingDiagnostics.MixedDimensions.Value);
        Assert.Equal("modeling.foreign-selection", ModelingDiagnostics.ForeignSelection.Value);
    }

    [Fact]
    public void A_fillet_or_chamfer_of_points_alone_fails()
    {
        NoFaces(Fillet(s_points, s_points.Vertices(), 1), "There's nothing to fillet: no faces or curves were given, only 1 vertex.");
        NoFaces(Chamfer(s_points, s_points.Vertices(), 1), "There's nothing to chamfer: no faces or curves were given, only 1 vertex.");
    }
}
