using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

/// <summary>
/// A face moved further than the radius of a bend that is hollow on the side it moves to: its offset folds over itself there, and
/// was returned so, valid and with points nearer than asked, without a word. Now the fold is cut away along its crease (kernel
/// decision 87502), or the offset is refused (decision 87501).
/// </summary>
public class OffsetHollowBendTests
{
    // A block 40 long and 10 thick under a spline 10 high that dips to 5 in its middle, where it bends with a radius of 1.529
    private static Part Dip(double size = 1, double turned = 0)
    {
        Point3D[] top = [new(-20 * size, 10 * size, 0), new(-5 * size, 10 * size, 0), new(0, 5 * size, 0), new(5 * size, 10 * size, 0), new(20 * size, 10 * size, 0)];
        var rest = new Polyline([top[^1], new(20 * size, 0, 0), new(-20 * size, 0, 0), top[0]]);
        Part made = Extrude(FindRegions(new IShape[] { new Spline(top), rest }).Value, 10 * size).Value;
        return turned == 0 ? made : Placement.Translation(100, -50, 20) * (Placement.Rotation(Angle.FromDegrees(turned), Angle.FromDegrees(17), Angle.FromDegrees(60)) * made);
    }

    // The least and the most distance from the shape to points spread over the result's faces
    private static (double Least, double Most) Distances(Part from, Part result)
    {
        double least = double.PositiveInfinity, most = 0;
        foreach (var face in Kerf.Meshing.Mesher.Mesh(result.Shape, new Kerf.Meshing.MeshOptions { LinearDeflection = 0.002 * result.Bounds().Value.Diagonal }).Value.Faces)
        {
            Point3D[] nodes = face.ToNodeArray();
            for (int i = 0; i < nodes.Length; i += Math.Max(1, nodes.Length / 40))
            {
                double away = from.DistanceTo(nodes[i]);
                (least, most) = (Math.Min(least, away), Math.Max(most, away));
            }
        }
        return (least, most);
    }

    // The volumes are integrals of the outline's own offset: h·A(d) + 2 ∫ A(√(d² - z²)) dz from 0 to d, A(r) being the area within r
    // of the outline, measured on 6,000 points of it
    [Theory]
    [InlineData(1.6238, 8825.61515)]
    [InlineData(2.0104, 9950.96295)]
    [InlineData(3.0929, 13479.0223)]
    [InlineData(4.6394, 19522.5199)]
    public void An_extruded_bend_offset_past_its_radius_is_trimmed_at_the_crease(double amount, double volume)
    {
        // Points of it were 0.999, 0.964, 0.767 and 0.531 of the amount away
        Part part = Dip();
        Result<Part> made = Offset(part, amount);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(volume, made.Value.Volume, 1e-6 * volume);
        var (least, most) = Distances(part, made.Value);
        Assert.InRange(least, amount * (1 - 1e-5) - 1e-6, amount * (1 + 1e-5));
        Assert.InRange(most, amount * (1 - 1e-5), amount * (1 + 1e-5) + 1e-6);
    }

    [Theory]
    [InlineData(0.01, 0)]
    [InlineData(100, 0)]
    [InlineData(1, 31)]
    public void Its_size_and_place_make_no_difference(double size, double turned)
    {
        Part part = Dip(size, turned);
        Result<Part> made = Offset(part, 3.0929 * size);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(13479.0223, made.Value.Volume / (size * size * size), 0.05);
    }

    [Fact]
    public void A_trimmed_offset_can_be_cut_written_and_read()
    {
        Part made = Offset(Dip(), 3.0929).Value;
        Part box = new Box(200, 200, 4);
        Part over = made - box, common = made & box;
        Assert.True(over.IsValid && common.IsValid);
        Assert.Equal(made.Volume, over.Volume + common.Volume, 1e-6 * made.Volume);
        // The pieces of the edges the crease cuts have ends a reader can find from their vertices alone
        using var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportStep(made, stream).IsSuccess);
        stream.Position = 0;
        ModelShape read = Importers.ImportStep(stream).Value;
        Assert.True(read.IsValid);
        Assert.Equal(made.Volume, read.Volume, 1e-6 * made.Volume);
    }

    [Theory]
    [InlineData(360)]
    [InlineData(200)]
    public void A_revolved_waist_is_trimmed_all_round(double turn)
    {
        Point3D[] outline = [new(9, 0, 0), new(9, 6, 0), new(5, 10, 0), new(9, 14, 0), new(9, 20, 0)];
        var rest = new Polyline([outline[^1], new(0, 20, 0), new(0, 0, 0), outline[0]]);
        Part part = Revolve(FindRegions(new IShape[] { new Spline(outline), rest }).Value, Axis3D.YAxis, Angle.FromDegrees(turn)).Value;
        Result<Part> made = Offset(part, 3);
        Assert.True(made.IsSuccess, made.Error?.Message);
        var (least, most) = Distances(part, made.Value);
        Assert.InRange(least, 3 - 1e-4, 3 + 1e-4);
        Assert.InRange(most, 3 - 1e-4, 3 + 1e-4);
    }

    // A Coons patch over four arcs, walls and a flat bottom: its top bends with a radius of 0.1607 beside its second arc
    private static Part Arcs()
    {
        Point3D[] corners = [new(-2.141355185835322, -3.272068049419703, 2.0925553553989964), new(22.239098786487755, 2.209302998245369, 0.9793371748353774),
                             new(21.663208144560087, 18.737668485724214, -1.8354151806126573), new(3.8026386647497485, 23.919607996903178, -1.4713517705111474)];
        Point3D[] through = [new(14.997216772857564, -5.661731290751465, -2.5872052227632656), new(20.31806090620249, 14.275220876405118, -3.0615966431716513),
                             new(14.523064101064982, 26.450803052039348, -2.4175335930462403), new(7.683338320027541, 14.713418491992803, 3.888583019825199)];
        Point3D[] feet = [.. corners.Select(c => new Point3D(c.X, c.Y, -18.14865113928872))];
        IShape[] arcs = [.. Enumerable.Range(0, 4).Select(i => new ThreePointArc(corners[i], through[i], corners[(i + 1) % 4]))];
        var faces = new List<IShape> { new Patch(arcs), new Patch([.. Enumerable.Range(0, 4).Select(i => new Line(feet[i], feet[(i + 1) % 4]))]) };
        for (int i = 0; i < 4; i++)
        {
            int next = (i + 1) % 4;
            faces.Add(new Patch([arcs[i], new Line(corners[next], feet[next]), new Line(feet[next], feet[i]), new Line(feet[i], corners[i])]));
        }
        return Enclose(faces).Value;
    }

    [Theory]
    [InlineData(0.2, 9475.37872)]
    [InlineData(0.5, 10347.1708)]
    [InlineData(1, 11885.6439)]
    public void A_bend_curved_both_ways_beside_an_edge_is_trimmed(double amount, double volume)
    {
        // At 0.5 it came within 0.21, and at 1 within 0.10, without a word. The two sides of the crease lie on different faces here:
        // the top's offset and the round join along the arc
        Part part = Arcs();
        Result<Part> made = Offset(part, amount);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        var (least, most) = Distances(part, made.Value);
        Assert.InRange(least, amount - 1e-4, amount + 1e-4);
        Assert.InRange(most, amount - 1e-4, amount + 1e-4);
        Assert.Equal(volume, made.Value.Volume, 1e-4 * volume);
    }

    [Fact]
    public void A_trimmed_offset_is_cut_by_a_slab_at_every_amount()
    {
        // With the crease's edge at its own fit of 5e-7, the cut failed at each of these
        Part part = Dip(), slab = new Box(80, 80, 4);
        foreach (double amount in new[] { 1.6283, 1.7417, 1.9117, 2.3650, 3.1017 })
        {
            Part made = Offset(part, amount).Value;
            Assert.Equal(made.Volume, (made - slab).Volume + (made & slab).Volume, 1e-6 * made.Volume);
        }
    }

    [Fact]
    public void A_hollow_outwards_is_trimmed_too()
    {
        Part part = Dip();
        Result<Part> made = Hollow(part, 3.0929);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(13479.0223 - part.Volume, made.Value.Volume, 0.05);
    }

    [Fact]
    public void A_bend_that_is_cut_away_or_filled_stops_nothing()
    {
        // The face's surface still bends as tightly, but not where the face is
        Part cut = Dip() - (Part)(Placement.Translation(-20, 5, 5) * (Part)new Box(41, 60, 60));
        Result<Part> made = Offset(cut, 2);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.InRange(Distances(cut, made.Value).Least, 2 - 1e-4, 2 + 1e-4);
    }

    [Fact]
    public void An_amount_under_the_radius_builds_as_before()
    {
        Result<Part> made = Offset(Dip(), 1.52);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(26, made.Value.Faces().Count);
        Assert.DoesNotContain(made.Diagnostics, d => d.Code == OffsetDiagnostics.TooLarge);
    }

    [Fact]
    public void A_fold_that_reaches_the_next_face_is_trimmed_there()
    {
        // The dip is 3 from the block's end: one side of its crease is on the round join over the end's edge
        Point3D[] top = [new(-20, 10, 0), new(12, 10, 0), new(17, 5, 0), new(20, 10, 0)];
        var rest = new Polyline([top[^1], new(20, 0, 0), new(-20, 0, 0), top[0]]);
        Part part = Extrude(FindRegions(new IShape[] { new Spline(top), rest }).Value, 10).Value;
        Result<Part> made = Offset(part, 4);
        Assert.True(made.IsSuccess, made.Error?.Message);
        var (least, most) = Distances(part, made.Value);
        Assert.InRange(least, 4 - 1e-4, 4 + 1e-4);
        Assert.InRange(most, 4 - 1e-4, 4 + 1e-4);
    }

    [Fact]
    public void A_second_milder_bend_in_the_same_face_is_trimmed_too()
    {
        // Bends of radius 3.993 and 4.731 in one face, moved 4.7934: the milder one's fold is 1.1e-3 deep, and was left once the other's was cut
        Point3D[] top = [new(-20, 20, 0), new(-10, 14.063, 0), new(0, 22.299, 0), new(10, 15.178, 0), new(20, 20, 0)];
        var rest = new Polyline([top[^1], new(20, 0, 0), new(-20, 0, 0), top[0]]);
        Part part = Extrude(FindRegions(new IShape[] { new Spline(top), rest }).Value, 13.4).Value;
        Result<Part> made = Offset(part, 4.7934);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(32, made.Value.Faces().Count);
        Assert.InRange(Distances(part, made.Value).Least, 4.7934 - 5e-5, 4.7935);
    }

    [Fact]
    public void A_fold_that_turns_back_sharply_is_trimmed()
    {
        // The tighter of two dips, of radius 1.73, moved 2.0807: 0.045 too near before
        Point3D[] top = [new(-20, 20, 0), new(-15, 16.6334, 0), new(-10, 22.4411, 0), new(-5, 23.3282, 0), new(0, 18.8718, 0), new(5, 17.753, 0),
                         new(10, 19.0764, 0), new(15, 23.7914, 0), new(20, 20, 0)];
        var rest = new Polyline([top[^1], new(20, 0, 0), new(-20, 0, 0), top[0]]);
        Part part = Extrude(FindRegions(new IShape[] { new Spline(top), rest }).Value, 15.7376).Value;
        Result<Part> made = Offset(part, 2.0807);
        Assert.True(made.IsSuccess, made.Error?.Message);
        var (least, most) = Distances(part, made.Value);
        Assert.InRange(least, 2.0807 - 2e-5, 2.0807 + 2e-5);
        Assert.InRange(most, 2.0807 - 2e-5, 2.0807 + 2e-5);
    }

    [Fact]
    public void A_fold_that_cannot_be_cut_away_is_refused_naming_the_bend()
    {
        // A hole through the bend: the crease runs into the hole's edge, and round it
        Part part = Dip() - Placement.Translation(0, 5, 5) * Placement.Rotation(Angle.FromDegrees(90)) * new Cylinder(3, 40);
        Result<Part> made = Offset(part, 2);
        Assert.False(made.IsSuccess);
        Assert.Equal(OffsetDiagnostics.TooLarge, made.Error!.Code);
        Assert.Contains("a hollow bend of radius", made.Error.Message, StringComparison.Ordinal);
        Assert.Equal(1.52857, made.Error.Values.Single(v => v.Name == "radius").Value, 0.002);
        Assert.True(Offset(part, 1.5).IsSuccess);
    }

    [Fact]
    public void A_face_offset_past_its_bend_warns()
    {
        Face dip = Dip().Faces().Single(f => f.GeometryKind is not GeometryKind.Plane);
        double way = dip.NormalAt(dip.Center()).Y > 0 ? 1 : -1;
        using (var before = WarningLog.Open())
        {
            _ = dip.Offset(1 * way);
            Assert.DoesNotContain(before.Raised, d => d.Code == OffsetDiagnostics.TooLarge);
        }
        using var after = WarningLog.Open();
        _ = dip.Offset(3 * way);
        Assert.Contains(after.Raised, d => d.Code == OffsetDiagnostics.TooLarge);
    }
}
