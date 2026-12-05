// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Faces that come to a point other than a cone's apex: a surface of revolution or a loft closing to a point on its axis
/// (decision 6805, review 3). Each is offset the way its normal points at the point itself, read from the surface's
/// derivatives there; where that can't be read soundly (the face turns over within the offset's reach of the point, leaves it
/// along its axis, or has no single normal there) the offset is refused with <c>offset.cone-apex</c>, never guessed. Exact
/// figures: the meridian section offset in its plane and turned (Pappus), with Gauss–Legendre on the curves.
/// </summary>
public class PointedPoleOffsetTests
{
    private static readonly OffsetOptions Mitred = new() { Tolerance = 1e-5, Intersection = true, Join = JoinKind.Intersection, RemoveInternalEdges = true };
    private static readonly OffsetOptions Round = OffsetOptions.Default;
    private static readonly Axis3D Z = new(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));

    private static Shape Place(Shape shape, string how) => how switch
    {
        "none" => shape,
        "turned" => shape.Moved(new Placement(Transform3D.Translation(new Vector3D(-4, 5, 2))
                                              * Transform3D.Rotation(new Axis3D(new Point3D(1, 0, 0), new Direction3D(1, 1, 1)), 0.7))),
        "reflected" => shape.Moved(new Placement(Transform3D.Mirror(new Frame3D(new Point3D(3, 0, 0), new Direction3D(1, 0.3, 0.2))))),
        _ => throw new ArgumentException(how, nameof(how)),
    };

    private static Edge Line(double r0, double z0, double r1, double z1) =>
        ShapeFactory.Line(new Point3D(r0, 0, z0), new Point3D(r1, 0, z1)).Value;

    // A solid of revolution whose meridian is a quadratic Bezier curve from the apex (0, 10) through (r, z) to the rim (10, 0),
    // closed by its base and its axis
    private static Shape Revolved(double r, double z)
    {
        var curve = new BezierCurve3D([new Point3D(0, 0, 10), new Point3D(r, 0, z), new Point3D(10, 0, 0)]);
        Wire wire = ShapeFactory.FromEdges([ShapeFactory.FromCurve(curve).Value, Line(10, 0, 0, 0), Line(0, 0, 0, 10)]).Value;
        Shape solid = ShapeFactory.FromWire(wire, onlyPlane: true).Value.Revolve(Z).Value.Shape.AllSolids().Single();
        return solid.IntegrateVolume() < 0 ? solid.Reversed() : solid;
    }

    // Review 3's volcano: a pointed crater whose meridian rises from the apex and falls from a fifth of the way along
    private static Shape Volcano() => Revolved(3, 13);

    private const double VolcanoVolume = 1625.2505994571;

    // Review 3's loft crater: a point and four circles, a B-spline face coming to the point
    private static Shape LoftCrater()
    {
        static Shape Ring(double r, double z) =>
            ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(0, 0, z), new Direction3D(0, 0, 1)), r)).Value]).Value;
        Shape solid = Sweeps.Loft([ShapeFactory.At(new Point3D(0, 0, 10)), Ring(1.5, 10.8), Ring(4, 9), Ring(7, 5), Ring(10, 0)],
                                  LoftOptions.Default with { MakeSolid = true }).Value.Shape.AllSolids().Single();
        return solid.IntegrateVolume() < 0 ? solid.Reversed() : solid;
    }

    // A refusal, never a result: where the case ever builds, its exact figure is checked and the test says to pin it
    private static void Refused<T>(Result<Built<T>> made, double exact, string what) where T : struct, IShape<T>
    {
        if (made.TryGetValue(out Built<T>? built))
        {
            double volume = built.Shape.AsShape().IntegrateVolume();
            Assert.Fail($"{what} now builds, {volume:R} against the exact {exact:R}: if exact, pin that here; it was refused.");
        }
        Assert.NotNull(made.Error);
    }

    [Theory]
    [InlineData("none")]
    [InlineData("turned")]
    [InlineData("reflected")]
    public void A_volcano_offset_into_its_crater_is_refused_never_wrong(string place)
    {
        // Review 3: offset +0.3 with round joins it gave 1894.5747409540 (exact 1894.5776288148), nothing said, in all twelve
        // forms here; the base refused ten of them. Read at the apex, +0.3 goes towards the axis, where OCCT's offset of the face
        // fails (loudly)
        Shape volcano = Place(Volcano(), place);
        Shape shell = volcano.AllShells()[0];
        Refused(volcano.Offset(0.3, Round), 1894.5776288148, "the volcano +0.3");
        Refused(volcano.Reversed().Offset(-0.3, Round), -1894.5776288148, "the volcano inside out -0.3");
        Refused(shell.Thicken(0.3, Round), 269.3270293577, "its shell +0.3");
        Refused(shell.Reversed().Thicken(-0.3, Round), 269.3270293577, "its shell turned round -0.3");
    }

    [Theory]
    [InlineData("none")]
    [InlineData("turned")]
    [InlineData("reflected")]
    public void A_volcano_eroded_is_exact(string place)
    {
        // Inside out, offset +0.3 with round joins: a sphere about the crater's apex. Exact on the base, and a failure in review 3
        // (read towards at a quarter); now read away at the apex, exact again
        Shape volcano = Place(Volcano(), place);
        Assert.Equal(VolcanoVolume, volcano.IntegrateVolume() * (place == "reflected" ? -1 : 1), 1e-9 * VolcanoVolume);
        foreach (var (shape, distance, sign) in new[] { (volcano.Reversed(), 0.3, -1.0), (volcano, -0.3, 1.0) })
        {
            var made = shape.Offset(distance, Round);
            Assert.True(made.IsSuccess, $"{distance}: {made.Error?.Code} {made.Error?.Message}");
            // A shape placed by a reflection is offset as its mirror image, built (decision 6803)
            Assert.Equal(sign * 1379.0840598931, made.Value.Shape.IntegrateVolume(), 1e-7 * 1379);
        }
    }

    [Fact]
    public void A_deep_volcano_offset_into_its_crater_is_refused()
    {
        // Its rim turns after the quarter: silently wrong on the base (2616.2039617913 for 2616.2498394996), loud in review 3, and
        // kept so
        Shape volcano = Revolved(3, 20);
        Refused(volcano.Offset(0.3, Round), 2616.2498394996, "the deep volcano +0.3");
        Refused(volcano.Reversed().Offset(-0.3, Round), -2616.2498394996, "inside out -0.3");
        Refused(volcano.AllShells()[0].Thicken(0.3, Round), 316.6040170719, "its shell +0.3");
        Refused(volcano.AllShells()[0].Reversed().Thicken(-0.3, Round), 316.6040170719, "its shell turned round -0.3");
    }

    [Fact]
    public void A_crater_whose_rim_is_within_the_offsets_reach_of_its_apex_is_refused_naming_it()
    {
        // The rim 0.09 from the apex: the reading at the apex holds only within it, and Init's cut at the axis, or its extension
        // to the axis mitred, follows the apex's tangent, so the offset is refused, naming the face and where its point is
        Shape crater = Revolved(0.6, 10.6);
        Face pointed = crater.AllFaces().First(f => f.AllEdges().Any(e => e.IsDegenerated));
        foreach (var made in new[] { crater.Offset(0.3, Round), crater.Offset(-0.3, Mitred), crater.Reversed().Offset(0.3, Mitred) })
        {
            Assert.False(made.IsSuccess);
            Assert.Equal(OffsetOperations.ConeApex, made.Error!.Code);
            Assert.Contains("comes to a point at (0, 0, 10)", made.Error.Message);
            Assert.Contains(made.Error.Shapes, s => s.IsSame(pointed));
        }
        var thick = crater.AllShells()[0].Thicken(0.3, Round);
        Assert.Equal(OffsetOperations.ConeApex, thick.Error?.Code);
        Assert.StartsWith("The thickened solid couldn't be built", thick.Error!.Message);
        // Eroded with round joins, away from its axis at the apex: Init leaves the pole as it is, which the turn further out
        // doesn't touch, and the base built it exactly; so does this
        var eroded = crater.Reversed().Offset(0.3, Round);
        Assert.True(eroded.IsSuccess, $"{eroded.Error?.Code} {eroded.Error?.Message}");
        Assert.Equal(-932.9639707893, eroded.Value.Shape.IntegrateVolume(), 1e-7 * 932);
    }

    [Fact]
    public void A_loft_crater_is_offset_exactly_or_refused()
    {
        // Review 3: +0.3 and +1 round and +0.3 mitred came back as successes whose faces cross (read away at a quarter). Read
        // towards at the apex, and the offset cut where it meets the axis itself (OCCT cut it where the apex's tangent does,
        // 7.5e-4 off), +0.3 round is exact: a loft of coaxial circles is a surface of revolution, its meridian the B-spline of the
        // circles' first poles. +1 reaches the rim from the apex: refused. Inwards, a sphere about the apex, exact
        Shape crater = LoftCrater();
        Assert.Equal(1640.4036323901, crater.IntegrateVolume(), 1e-9 * 1640);
        var round = crater.Offset(0.3, Round);
        Assert.True(round.IsSuccess, $"{round.Error?.Code} {round.Error?.Message}");
        Assert.Equal(1910.9896250181, round.Value.Shape.IntegrateVolume(), 1e-7 * 1910);
        var far = crater.Offset(1, Round);
        Assert.Equal(OffsetOperations.ConeApex, far.Error?.Code);
        var eroded = crater.Reversed().Offset(0.3, Round);
        Assert.True(eroded.IsSuccess, $"{eroded.Error?.Code} {eroded.Error?.Message}");
        Assert.Equal(-1392.3329068966, eroded.Value.Shape.IntegrateVolume(), 1e-7 * 1392);
        // Mitred: the rim's corner is made by OCCT's extension of the curved face, not along its tangent, so the figure with a
        // straight mitre (1913.9787168161) is close, not exact; it was 1912.5350879109 with faces crossing
        var mitred = crater.Offset(0.3, Mitred);
        if (mitred.TryGetValue(out Built<Shape>? built))
        {
            Assert.Equal(1913.9787168161, built.Shape.IntegrateVolume(), 1e-6 * 1913);
        }
    }
}
