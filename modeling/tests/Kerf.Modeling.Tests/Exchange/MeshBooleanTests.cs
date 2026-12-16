using Kerf.Exchange;
using System.Globalization;
using System.Text;
using Kerf.Meshing;

namespace Kerf.Modeling.Tests.Exchange;

using Kerf.Modeling;

/// <summary>
/// Swarf's request 38: an STL is cut, joined and measured as a solid is (the kernel's decisions 2803 to 2807), and a
/// mesh that bounds no solid is refused saying why, never quietly measured or cut.
/// </summary>
public class MeshBooleanTests
{
    // A 10 × 20 × 30 box from the origin, as STL text, each facet's corners in the given order
    private static readonly double[] BoxPoints = [0, 0, 0, 10, 0, 0, 10, 20, 0, 0, 20, 0, 0, 0, 30, 10, 0, 30, 10, 20, 30, 0, 20, 30];
    private static readonly int[] BoxCorners = [0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];

    private static Stream Stl(double[] points, int[] corners, double scale = 1)
    {
        var text = new StringBuilder("solid box\n");
        for (int t = 0; t < corners.Length; t += 3)
        {
            text.Append("facet normal 0 0 0\nouter loop\n");
            for (int k = 0; k < 3; k++)
            {
                int c = corners[t + k];
                text.Append(CultureInfo.InvariantCulture, $"vertex {points[3 * c] * scale:R} {points[3 * c + 1] * scale:R} {points[3 * c + 2] * scale:R}\n");
            }

            text.Append("endloop\nendfacet\n");
        }

        text.Append("endsolid box\n");
        return new MemoryStream(Encoding.ASCII.GetBytes(text.ToString()));
    }

    // A block holding the box, 40 on a side from (−5, −5, −5)
    private static Part Block() => new Box(40, 40, 40, align: Align.Minimum).Located(Placement.At(new Point3D(-5, -5, -5)));

    private static ModelShape BoxStl() => Importers.ImportStl(Stl(BoxPoints, BoxCorners)).Value;

    [Fact]
    public void Request_38s_box_measures_6000_and_is_cut_by_a_cylinder()
    {
        ModelShape box = BoxStl();
        Assert.Equal(6000, box.Volume, 9);
        Assert.Equal(2200, box.Area, 9);
        Assert.Equal(new Point3D(5, 10, 15), box.Center());
        Check.AlmostEqual(30, box.Bounds().Value.Size.Z, 6);

        Shape cut = box.Cut(global::Kerf.Construction.Primitives.Cylinder(2, 100, Frame3D.At(new Point3D(5, 10, -35))).Value.Shape);
        Assert.True(cut.IsValid);
        Assert.Equal(6000 - Math.PI * 4 * 30, cut.Volume, 5);

        // As a part, the hole cut by the algebra
        Part solid = Operations.MeshToSolid(box).Value;
        Assert.Equal(6, solid.Faces().Count);
        Result<Part> holed = solid.Subtract(new Cylinder(2, 100).Located(Placement.At(new Point3D(5, 10, 0))));
        Assert.Equal(6000 - Math.PI * 4 * 30, holed.Value.Volume, 5);
        // And the mesh as the tool: a part less the box
        Result<Part> less = Block().Subtract(box);
        Assert.Equal(64000 - 6000, less.Value.Volume, 5);
    }

    [Fact]
    public void A_mesh_face_to_face_with_a_part_joins_it()
    {
        // The B-rep box sits on the mesh's top, exactly: the join is one solid of both
        Part lid = new Box(10, 20, 5, align: Align.Minimum).Located(Placement.At(new Point3D(0, 0, 30)));
        Result<Part> joined = lid.Add(BoxStl());
        Assert.Equal(7000, joined.Value.Volume, 5);
        Assert.Single(joined.Value.Solids());
        // And cut flush with its top: the box's top 10 taken off
        Part top = new Box(10, 20, 10, align: Align.Minimum).Located(Placement.At(new Point3D(0, 0, 20)));
        Part lower = Operations.MeshToSolid(BoxStl()).Value.Subtract(top).Value;
        Assert.Equal(4000, lower.Volume, 5);
    }

    [Fact]
    public void An_open_stl_has_an_area_but_no_volume_and_can_t_be_cut()
    {
        ModelShape open = Importers.ImportStl(Stl(BoxPoints, BoxCorners[3..])).Value;
        Assert.Equal(2100, open.Area, 9);
        var volume = Assert.Throws<ModelingException>(() => open.Volume);
        Assert.Equal("mesh.open", volume.Error.Code.Value);
        var cut = Assert.Throws<ModelingException>(() => open.Cut(global::Kerf.Construction.Primitives.Cylinder(2, 100).Value.Shape));
        Assert.Contains(cut.Diagnostics, d => d.Code.Value == "mesh.open");
        Result<Part> subtracted = Block().Subtract(open);
        Assert.False(subtracted.IsSuccess);
        Assert.Contains(subtracted.Diagnostics, d => d.Code.Value == "mesh.open");
        Assert.Equal("mesh.open", Operations.MeshToSolid(open).Error!.Code.Value);
    }

    [Fact]
    public void A_flipped_facet_is_turned_round_and_the_warning_reaches_the_result()
    {
        int[] corners = (int[])BoxCorners.Clone();
        (corners[7], corners[8]) = (corners[8], corners[7]);
        ModelShape box = Importers.ImportStl(Stl(BoxPoints, corners)).Value;
        using (var warnings = WarningLog.Open())
        {
            Assert.Equal(6000, box.Volume, 9);
            Assert.Contains(warnings.Raised, d => d.Code.Value == "mesh.flipped");
        }

        Result<Part> cut = Block().Subtract(box);
        Assert.Equal(64000 - 6000, cut.Value.Volume, 5);
        Assert.Contains(cut.Diagnostics, d => d.Code.Value == "mesh.flipped" && !d.IsError);
        Result<Part> solid = Operations.MeshToSolid(box);
        Assert.Contains(solid.Diagnostics, d => d.Code.Value == "mesh.flipped");
    }

    [Fact]
    public void An_stl_in_inches_is_measured_and_cut_in_millimetres()
    {
        ModelShape inches = Importers.ImportStl(Stl(BoxPoints, BoxCorners, 0.1), LengthUnit.Inch).Value;
        double side = 25.4;
        Assert.Equal(6 * side * side * side, inches.Volume, 6);
        Shape cut = inches.Cut(global::Kerf.Construction.Primitives.Cylinder(2, 200, Frame3D.At(new Point3D(25.4 / 2, 25.4, -50))).Value.Shape);
        Assert.Equal(6 * side * side * side - Math.PI * 4 * 3 * side, cut.Volume, 4);
    }

    [Fact]
    public void A_shape_that_isn_t_a_mesh_is_refused_as_one()
    {
        KerfAssert.Throws<ArgumentException>(() => Operations.MeshToSolid(new Box(1, 1, 1)));
    }

    [Fact]
    public void A_compound_holding_an_stl_beside_a_part_counts_the_stls_volume()
    {
        Part cube = new Box(5, 5, 5);
        Shape mixed = Compound.Create([cube.Shape, BoxStl().Shape]);
        Assert.Equal(125 + 6000, mixed.Volume, 6);
        // An open one beside it fails, never counting as nothing
        ModelShape open = Importers.ImportStl(Stl(BoxPoints, BoxCorners[3..])).Value;
        Shape withOpen = Compound.Create([cube.Shape, open.Shape]);
        var failed = Assert.Throws<ModelingException>(() => withOpen.Volume);
        Assert.Equal("mesh.open", failed.Error.Code.Value);
    }

    [Fact]
    public void An_stl_isn_t_cut_by_the_sketch_algebra_but_pointed_to_a_part()
    {
        var sketch = Assert.IsType<Sketch>(BoxStl());
        var refused = KerfAssert.Throws<ArgumentException>(() => sketch.Subtract(new Cylinder(2, 100)));
        Assert.Contains("MeshToSolid", refused.Message);
    }

    [Fact]
    public void The_merge_figures_are_reachable_from_the_modelling_layer()
    {
        var solids = Operations.MeshToSolids(BoxStl()).Value;
        MeshSolid only = Assert.Single(solids);
        Assert.Equal(6, only.Solid.AllFaces().Length);
        Assert.Equal(0, only.FacesWithRaisedTolerance);
        Assert.True(only.PlanarTolerance > 0);
        Assert.Equal(6000, Operations.MeshToSolid(BoxStl()).Value.Volume, 9);
    }
}

