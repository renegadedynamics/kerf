using Kerf.Meshing;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Construction;
using Kerf.Modeling;
using Ops = Kerf.Modeling.Operations;

/// <summary>
/// The kernel's decision 2798 at the modelling layer (the owner's ruling of 6 December 2026): where a part's box asked falls
/// back, it is measured from a fine mesh, a size to within a stated tolerance; <c>Operations.BoundingBox</c> builds it with
/// the note <c>measurement.box-measured</c> on its result, and refuses where only an enclosure or no finite box remains;
/// <c>Bounds()</c> gives it, raising the note; the meshing defaults take it, saying so.
/// </summary>
public class MeasuredBoundsTests
{
    private const string Measured = "measurement.box-measured";

    private static Surface OffsetCone() =>
        new OffsetSurface(new RevolutionSurface(new LineCurve3D(new Point3D(0, 0, 0), new Direction3D(1, 0, -1)),
                                                new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 1);

    // An offset by 1 of a cone, a whole turn from its apex (a thickened cone's tip): its box can't prove the apex off the
    // face, so the box asked falls back to the face's loose box, 2.58 by 2.58 by 2.29 where the face is 1.41 by 1.41 by 0.29
    private static Shape ApexOnItsEdge() =>
        ShapeFactory.FromSurface(OffsetCone(), (new Interval(0, 2 * Math.PI), new Interval(0, 0.4123)), checkResult: false).Value;

    // The offset across its apex, two sheets where the offset flips (the boxes review's case): its mesh is further from the
    // surface than the deflection at every deflection tried, so it can't be measured
    private static Shape AcrossTheApex() =>
        ShapeFactory.FromSurface(OffsetCone(), (new Interval(-0.5, 0.5), new Interval(-0.5877, 0.4123)), checkResult: false).Value;

    private static Shape Resource(string name)
    {
        using Stream stream = typeof(MeasuredBoundsTests).Assembly.GetManifestResourceStream("Topology.Issues." + name)!;
        return Importers.ImportBrep(stream).Value;
    }

    [Fact]
    public void A_box_solid_is_built_from_a_measured_box_with_its_note()
    {
        Shape face = ApexOnItsEdge();
        ShapeBox box = face.CheckedBounds();
        Assert.Equal(ShapeBoxKind.Measured, box.Kind);

        Result<ModelShape> built = Ops.BoundingBox(face);
        Assert.True(built.IsSuccess, string.Join("; ", built.Diagnostics.Select(d => d.Message)));
        Diagnostic note = Assert.Single(built.Diagnostics);
        Assert.Equal(Measured, note.Code.Value);
        Assert.False(note.IsError);
        Assert.True(note.TryGetValue("tolerance", out double tolerance) && tolerance == box.Tolerance);

        // The solid is the measured box: 1.414 by 1.414 by 0.2915 to within its tolerance, where the enclosure was 2.58 by
        // 2.58 by 2.29
        BoundingBox solid = built.Value.Bounds(optimal: false);
        BoundingBox measured = box.Box;
        Assert.Equal(measured.Size.X, solid.Size.X, 6);
        Assert.Equal(measured.Size.Y, solid.Size.Y, 6);
        Assert.Equal(measured.Size.Z, solid.Size.Z, 6);
        double sqrt2 = Math.Sqrt(2), height = (1 + 0.4123) / Math.Sqrt(2) - Math.Sqrt(0.5);
        Assert.InRange(measured.Size.X, sqrt2, sqrt2 + 2.5 * box.Tolerance);
        Assert.InRange(measured.Size.Y, sqrt2, sqrt2 + 2.5 * box.Tolerance);
        Assert.InRange(measured.Size.Z, height, height + 2.5 * box.Tolerance);
        Assert.InRange(box.Tolerance, 1e-6, 1e-3);
    }

    // Only an enclosure, which the mesh can't measure: refused, where a box 2.7 across was built of a face 2.1 tall
    [Fact]
    public void A_box_solid_isnt_built_from_an_enclosure()
    {
        Shape face = AcrossTheApex();
        Assert.Equal(ShapeBoxKind.Enclosure, face.CheckedBounds().Kind);
        Result<ModelShape> built = Ops.BoundingBox(face);
        Assert.True(built.IsFailure);
        Diagnostic error = Assert.Single(built.Diagnostics);
        Assert.Equal(ModelingDiagnostics.BoxNotKnown, error.Code);
        Assert.Contains("coarser enclosure", error.Message, StringComparison.Ordinal);
        Assert.Contains("couldn't be measured", error.Message, StringComparison.Ordinal);
        Assert.Equal(face, Assert.Single(error.Shapes));
    }

    // No finite box, which the mesh can't measure either (the damaged bowl's face has no triangles; the patch's edge has a
    // tolerance of 87,627): refused as before
    [Theory]
    [InlineData("damaged-bowl.brep")]
    [InlineData("past-a-zero-weight.brep")]
    public void A_box_solid_isnt_built_where_no_finite_box_is_known(string file)
    {
        Shape shape = Resource(file);
        Assert.Equal(ShapeBoxKind.Unknown, shape.CheckedBounds().Kind);
        Result<ModelShape> built = Ops.BoundingBox(shape);
        Assert.True(built.IsFailure);
        Assert.Equal(ModelingDiagnostics.BoxNotFinite, Assert.Single(built.Diagnostics).Code);
    }

    // A measured part beside a known one: both built, the note once
    [Fact]
    public void Several_objects_carry_a_note_for_each_measured_one()
    {
        Shape apex = ApexOnItsEdge();
        Result<ModelShape> built = Ops.BoundingBox([apex, new Box(1, 2, 3).Shape]);
        Assert.True(built.IsSuccess);
        Diagnostic note = Assert.Single(built.Diagnostics);
        Assert.Equal(Measured, note.Code.Value);
        // Naming its object (review 1, NIT 5)
        Assert.Equal(apex, Assert.Single(note.Shapes));
        Assert.Equal(2, built.Value.Solids().Count);
    }

    // Bounds() gives the measured box, a size, and raises its note each time it is asked
    [Fact]
    public void Bounds_gives_the_measured_box_and_raises_its_note()
    {
        Shape face = ApexOnItsEdge();
        for (int read = 0; read < 2; read++)
        {
            using var warnings = Warnings.Capture();
            BoundingBox bounds = face.Bounds();
            Assert.Equal(face.CheckedBounds().Box, bounds);
            Assert.Equal(Measured, Assert.Single(warnings.Diagnostics).Code.Value);
        }
    }

    // The defaults take the measured box's size, as the boxes lane's estimate took an enclosure's, and say so
    [Fact]
    public void The_default_tolerances_take_the_measured_box_and_say_so()
    {
        Shape face = ApexOnItsEdge();
        using var warnings = Warnings.Capture();
        MeshOptions tolerances = MeshOptions.For(face);
        Diagnostic said = Assert.Single(warnings.Diagnostics);
        Assert.Equal("mesh.deflection-estimated", said.Code.Value);
        Assert.Contains("measured from a mesh", said.Message, StringComparison.Ordinal);
        Assert.Equal(face.CheckedBounds().Box.Diagonal * 0.1 / 100, tolerances.LinearDeflection!.Value, 15);
        Assert.True(face.Triangulate().TriangleCount > 0);
    }
}
