// Lofts that overlap themselves at an edge, a corner or a crease (kernel decision 82401, placeholder): refused in words
// that say so, where they built as valid before; and their near misses, which must go on building. The overlaps and
// clearances quoted were measured apart from the kernel's check: in the path's plane, between the outlines of the two
// legs, or on slices square to the crease.
namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftEdgeContactTests
{
    private const string Folds = "construction.loft-folds";

    private static global::Kerf.Topology.Shape Wire(IShape at) => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([.. at.AsShape().Edges()]).Value;

    private static global::Kerf.Topology.Shape Ring(Frame3D frame, double radius)
        => global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(frame, radius)).Value]).Value;

    private static Spline Hairpin(double scale)
    {
        Point3D P(double x, double y) => new(scale * x, scale * y, 0);
        return new Spline([P(-10, -1), P(-5, -1), P(0, -1), P(6, -5), P(10, 0), P(6, 5), P(0, 1), P(-5, 1), P(-10, 1)]);
    }

    private static void Builds(Result<ShapeWithHistory<global::Kerf.Topology.Shape>> loft)
    {
        Assert.True(loft.IsSuccess, loft.Error?.Message);
        Assert.True(((Solid)loft.Value.Shape).IsValid);
    }

    // A section with a corner of twice `half` degrees at its seam, the corner on the path's normal: along a hairpin the
    // corners of the two legs point at each other
    private static Result<ShapeWithHistory<global::Kerf.Topology.Shape>> CorneredHairpin(double radius, double half, double scale)
    {
        Spline path = Hairpin(scale);
        double slope = Math.Tan(half * Math.PI / 180), depth = 0.25 * slope / (1 - 0.25 * slope);
        var outline = new Spline(Enumerable.Range(0, 21).Select(i =>
        {
            double share = i % 20 / 20.0, t = 2 * Math.PI * share - 0.8 * Math.Sin(2 * Math.PI * share);
            double reach = radius * scale * (1 + depth * Math.Exp(-4 * Math.Min(t, 2 * Math.PI - t))) / (1 + depth);
            return new Point3D(reach * Math.Cos(t), reach * Math.Sin(t), 0);
        }));
        return global::Kerf.Construction.Sweeps.Loft([.. Enumerable.Range(0, 39).Select(j => Wire((IShape)(path.PlacementAt(j / 38.0) * outline)))]);
    }

    // The legs' corners are clear by 2.0e-3 to 2.3e-3 of the size at radius 0.674 and overlap by 1.7e-3 to 2.0e-3 at 0.676
    // (measured); at the radii given, between the two, by about 2e-4 to 3e-4. The surface has a corner along its seam
    // there, where no foot of one leg settles on the other: the lofts at those radii built as valid (0.676 was refused)
    [Theory]
    [InlineData(21.0, 0.6751, 1.0)]
    [InlineData(40.0, 0.6753, 1.0)]
    [InlineData(21.0, 0.6751, 1e3)]
    [InlineData(40.0, 0.6753, 1e3)]
    public void A_hairpin_loft_whose_legs_overlap_at_the_corners_of_its_sections_is_refused(double half, double radius, double scale)
    {
        var overlapping = CorneredHairpin(radius, half, scale);
        Assert.Equal(Folds, overlapping.Error?.Code.Value);
        Assert.Contains("leave them more room", overlapping.Error!.Message);
        Assert.Equal(Folds, CorneredHairpin(0.676, half, scale).Error?.Code.Value);
        Builds(CorneredHairpin(0.674, half, scale));
    }

    // A ruled loft through 49 circles along the hairpin, each turned 37 degrees about the path, so that the edges between
    // its faces are off the line where the legs touch. `clear` is the legs' nominal gap as a share of the size: at -1e-4
    // they overlap by 6.2e-6, at -1e-5 they are clear by 8.4e-5
    private static Result<ShapeWithHistory<global::Kerf.Topology.Shape>> RuledHairpin(double clear, double scale)
    {
        Spline path = Hairpin(scale);
        var along = Enumerable.Range(0, 4001).Select(i => path.PositionAt(i / 4000.0)).Where(p => p.X / scale is < -1 and > -9).ToList();
        var lower = along.Where(p => p.Y < 0).ToList();
        var upper = along.Where(p => p.Y > 0).ToList();
        double gap = lower.Min(p => upper.Min(q => p.DistanceTo(q)));
        double radius = 0.5 * (gap - clear * scale);
        return global::Kerf.Construction.Sweeps.Loft(
            [.. Enumerable.Range(0, 49).Select(i => Ring(path.PlacementAt(i / 48.0) * Placement.Rotation(z: Angle.FromDegrees(37)) * Frame3D.XY, radius))],
            new global::Kerf.Construction.LoftOptions { Ruled = true });
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e3)]
    public void A_ruled_hairpin_loft_whose_legs_overlap_is_refused(double scale)
    {
        Assert.Equal(Folds, RuledHairpin(-1e-4, scale).Error?.Code.Value);
        Assert.Equal(Folds, RuledHairpin(-1e-3, scale).Error?.Code.Value);
        Builds(RuledHairpin(-1e-5, scale));
        Builds(RuledHairpin(1e-4, scale));
    }

    // A spiral whose last turn comes back beside its first: the loft's end ring presses into the turn beside it. At
    // radius 0.997876 it overlaps by 4.7e-6 of the size and built as valid; at 0.998, by 2.5e-4, it was refused already;
    // at 0.9978 it is clear by 1.5e-4
    private static Result<ShapeWithHistory<global::Kerf.Topology.Shape>> Spiral(double radius, double scale)
    {
        var path = new Spline(Enumerable.Range(0, 37).Select(i =>
        {
            double angle = i * Math.PI / 12, reach = 4.03459 + angle / Math.PI;
            return new Point3D(scale * reach * Math.Cos(angle), scale * reach * Math.Sin(angle), 0);
        }));
        return global::Kerf.Construction.Sweeps.Loft([.. Enumerable.Range(0, 38).Select(j =>
            Ring(path.PlacementAt(j / 37.0) * Placement.Rotation(z: Angle.FromDegrees(215.96)) * Frame3D.XY, radius * scale))]);
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e3)]
    public void A_spiral_loft_whose_end_presses_into_the_turn_beside_it_is_refused(double scale)
    {
        Assert.Equal(Folds, Spiral(0.997876, scale).Error?.Code.Value);
        Assert.Equal(Folds, Spiral(0.998, scale).Error?.Code.Value);
        Builds(Spiral(0.9978, scale));
    }

    // A loop whose path turns by `corner` degrees at its start, where the first section, which is also the last, stands
    // across the corner: the loft closes in a crease there
    private static Result<ShapeWithHistory<global::Kerf.Topology.Shape>> CreasedLoop(int sections, double radius, double corner, double scale, double far = 0)
    {
        Point3D P(double x, double y) => new(scale * x + far, scale * y - far, far);
        double wide = (180 - corner) / 2 * Math.PI / 180;
        var path = new Spline(Enumerable.Range(0, 17).Select(j =>
        {
            double angle = Math.PI - wide + 2 * wide * j / 16, reach = 6 * Math.Sin(Math.PI * j / 16);
            return j is 0 or 16 ? P(6, 0) : P(6 + reach * Math.Cos(angle), reach * Math.Sin(angle));
        }));
        var rings = Enumerable.Range(0, sections - 1).Select(j => Ring(j == 0
            ? new Frame3D(path.PositionAt(0), new Direction3D(0, 1, 0), new Direction3D(1, 0, 0))
            : path.PlacementAt(j / (sections - 1.0)) * Frame3D.XY, radius * scale)).ToList();
        return global::Kerf.Construction.Sweeps.Loft([.. rings, rings[0]]);
    }

    // Where the two ends of such a loft swing through each other beside the crease, it crosses itself. The cells either
    // side of the crease are neighbours, which the crossing test leaves out, and these built as valid. They are three of
    // the 33 found among 8,000 random lofts, their numbers rounded: each of those crossed itself on a mesh of the face
    // beside the crease, the first by 4.5e-4 of the size on slices square to it
    [Theory]
    [InlineData(19, 0.73, 37.3, 1.0, 1e6)]
    [InlineData(19, 0.73, 37.3, 1.0, 0.0)]
    [InlineData(11, 0.375, 105.7, 1e-3, 0.0)]
    [InlineData(11, 0.375, 105.7, 1.0, 0.0)]
    [InlineData(14, 0.329, 102.4, 1.0, 1e6)]
    public void A_loft_that_crosses_itself_beside_the_crease_it_closes_in_is_refused(int sections, double radius, double corner, double scale, double far)
    {
        var loft = CreasedLoop(sections, radius, corner, scale, far);
        Assert.Equal(Folds, loft.Error?.Code.Value);
        Assert.Contains("beside the edge it closes at", loft.Error!.Message);

        // Review 1, F1: more sections make such a crossing worse (1 of 19 built with more, 15 to 17 with fewer, 18 to 19
        // with the angle opened), so the message says fewer, and leaves off a loft's general advice, which says more
        Assert.Contains("open the angle, or use fewer sections", loft.Error.Message);
        Assert.DoesNotContain("more sections", loft.Error.Message);
        Assert.DoesNotContain("closer", loft.Error.Message);
    }

    // ...and where the two ends stay each on its own side of the crease (no slice crosses, and the mesh of each face,
    // 120 by 600 beside the crease, doesn't cross itself), it builds. The last two were refused while this check was
    // made: an edge lay behind the thin end of the other side by its thickness, and a face rose in front of another
    // part of that end nearby, which was taken for passing through it
    [Theory]
    [InlineData(14, 0.33, 60.0, 1.0)]
    [InlineData(7, 0.46, 40.0, 1.0)]
    [InlineData(16, 0.4, 48.0, 1.0)]
    [InlineData(14, 0.33, 60.0, 1e3)]
    [InlineData(9, 0.41, 126.0, 1.0)]
    [InlineData(9, 0.41, 126.0, 1e3)]
    [InlineData(7, 0.28, 68.0, 1.0)]
    public void A_loft_closing_in_a_crease_without_crossing_itself_builds(int sections, double radius, double corner, double scale)
        => Builds(CreasedLoop(sections, radius, corner, scale));

    // Sections that come close to themselves at their seam, along a helix: a notch whose sides face each other across
    // it, a slit whose mouth's bottom is the seam, a thin crescent with its tip there. Their thin walls and near sides
    // are no contact; the first form of this check refused 26 such lofts of 600
    public static TheoryData<string, double> NearSections() => new()
    {
        { "heart", 0.4 }, { "heart", 0.15 }, { "slit", 0.15 }, { "slit", 0.05 }, { "crescent", 0.05 }, { "drop", 0.4 },
    };

    [Theory]
    [MemberData(nameof(NearSections))]
    public void A_loft_of_sections_that_come_close_to_themselves_at_the_seam_builds(string kind, double thin)
    {
        var helix = new Spline(Enumerable.Range(0, 33).Select(j => new Point3D(6 * Math.Cos(j * 0.3), 6 * Math.Sin(j * 0.3), 5 * j * 0.3 / (2 * Math.PI))));
        Point3D E(double x, double y) => new(0.8 * x, 0.8 * y, 0);
        List<Point3D> outline = kind switch
        {
            "drop" => [.. Enumerable.Range(0, 25).Select(i => 2 * Math.PI * (i % 24) / 24).Select(t => E(Math.Cos(t), thin * Math.Sin(t) * Math.Sin(t / 2)))],
            "heart" => [.. Enumerable.Range(0, 25).Select(i =>
            {
                double t = 2 * Math.PI * (i % 24) / 24, reach = 0.35 + 0.65 * Math.Pow(Math.Sin(t / 2), thin < 0.2 ? 0.5 : 1);
                return E(reach * Math.Cos(t), reach * Math.Sin(t));
            })],
            "slit" => [E(0, 0), E(0.3, thin), E(0.7, thin), E(1, 0.5), E(0.3, 0.9), E(-0.6, 0.6), E(-0.9, 0), E(-0.6, -0.6), E(0.3, -0.9), E(1, -0.5), E(0.7, -thin), E(0.3, -thin), E(0, 0)],
            _ => [.. Enumerable.Range(0, 9).Select(i => (i - 4) * 0.3).Select(t => E(Math.Cos(t), Math.Sin(t))),
                  .. Enumerable.Range(0, 7).Select(i => (3 - i) * 0.3).Select(t => E((1 - thin * (1 - t * t / 1.5)) * Math.Cos(t), (1 - thin * (1 - t * t / 1.5)) * Math.Sin(t))),
                  E(Math.Cos(-1.2), Math.Sin(-1.2))],
        };
        var section = new Spline(outline);
        Builds(global::Kerf.Construction.Sweeps.Loft([.. Enumerable.Range(0, 20).Select(j => Wire((IShape)(helix.PlacementAt(j / 19.0) * section)))]));
    }

    // Ordinary lofts with edges between their faces: a rectangle and a hexagon along an arc and a helix, smooth and ruled
    [Theory]
    [InlineData(false, false, 4)]
    [InlineData(false, true, 4)]
    [InlineData(true, false, 6)]
    [InlineData(true, true, 6)]
    public void A_loft_of_polygons_along_a_bent_path_builds(bool alongHelix, bool ruled, int sides)
    {
        IShape1D path = alongHelix
            ? new Spline(Enumerable.Range(0, 33).Select(j => new Point3D(6 * Math.Cos(j * 0.3), 6 * Math.Sin(j * 0.3), 5 * j * 0.3 / (2 * Math.PI))))
            : new Spline(Enumerable.Range(0, 13).Select(j => new Point3D(6 * Math.Cos(j * 0.3), 6 * Math.Sin(j * 0.3), 0)));
        int count = alongHelix ? 33 : 12;
        Sketch section = sides == 4 ? new Rectangle(1, 0.6) : new RegularPolygon(0.6, 6);
        Builds(global::Kerf.Construction.Sweeps.Loft(
            [.. Enumerable.Range(0, count).Select(j => Wire((IShape)(path.PlacementAt(j / (count - 1.0)) * section)))],
            new global::Kerf.Construction.LoftOptions { Ruled = ruled }));
    }
}
