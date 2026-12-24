// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Faces that come to a point other than a cone's apex: a surface of revolution or a loft closing to a point on its axis
/// (decision 2819, review 3). Each is offset the way its normal points at the point itself, read from the surface's
/// derivatives there; where that can't be read soundly (the face turns over within the offset's reach of the point, leaves it
/// along its axis, or has no single normal there) the offset is refused with <c>offset.cone-apex</c>, never guessed. Exact
/// figures: the meridian section offset in its plane and turned (Pappus), with Gauss–Legendre on the curves.
/// </summary>
public class PointedPoleOffsetTests
{
    private static readonly OffsetOptions Mitred = new() { Tolerance = 1e-5, IntersectAllFaces = true, Join = JoinKind.Intersection, RemoveInternalEdges = true };
    private static readonly OffsetOptions Round = OffsetOptions.Default;
    private static readonly Axis3D Z = new(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));

    private static Shape Place(Shape shape, string how) => how switch
    {
        "none" => shape,
        "turned" => shape.Moved(new Placement(Transform3D.Translation(new Vector3D(-4, 5, 2))
                                              * Transform3D.Rotation(new Axis3D(new Point3D(1, 0, 0), new Direction3D(1, 1, 1)), Angle.FromRadians(0.7)))),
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
        Shape solid = ShapeFactory.FromWire(wire, planarOnly: true).Value.Revolve(Z).Value.Shape.AllSolids().Single();
        return solid.IntegrateVolume().Value < 0 ? solid.Reversed() : solid;
    }

    // A solid of revolution whose meridian is a Bezier curve, rational where weights are given, from the apex (0, 10) to the rim
    // (10, 0), closed by its base and its axis
    private static Shape Revolved(double[] weights, params (double R, double Z)[] poles)
    {
        var curve = new BezierCurve3D([.. poles.Select(p => new Point3D(p.R, 0, p.Z))], weights.Length == 0 ? default : weights);
        Wire wire = ShapeFactory.FromEdges([ShapeFactory.FromCurve(curve).Value, Line(10, 0, 0, 0), Line(0, 0, 0, 10)]).Value;
        Shape solid = ShapeFactory.FromWire(wire, planarOnly: true).Value.Revolve(Z).Value.Shape.AllSolids().Single();
        return solid.IntegrateVolume().Value < 0 ? solid.Reversed() : solid;
    }

    // Review 3's volcano: a pointed crater whose meridian rises from the apex and falls from a fifth of the way along
    private static Shape Volcano() => Revolved(3, 13);

    private const double VolcanoVolume = 1625.2505994571;

    // Review 3's loft crater: a point and four circles, a B-spline face coming to the point
    private static Shape LoftCrater()
    {
        static Shape Ring(double r, double z) =>
            ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(0, 0, z), new Direction3D(0, 0, 1)), r)).Value]).Value;
        Shape solid = Sweeps.Loft([ShapeFactory.VertexAt(new Point3D(0, 0, 10)), Ring(1.5, 10.8), Ring(4, 9), Ring(7, 5), Ring(10, 0)],
                                  LoftOptions.Default with { MakeSolid = true }).Value.Shape.AllSolids().Single();
        return solid.IntegrateVolume().Value < 0 ? solid.Reversed() : solid;
    }

    // A refusal, never a result: where the case ever builds, its exact figure is checked and the test says to pin it
    private static void Refused<T>(Result<ShapeWithHistory<T>> made, double exact, string what) where T : struct, IShape<T>
    {
        if (made.TryGetValue(out ShapeWithHistory<T>? built))
        {
            double volume = built.Shape.AsShape().IntegrateVolume().Value;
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
        Assert.Equal(VolcanoVolume, volcano.IntegrateVolume().Value, 1e-9 * VolcanoVolume);
        foreach (var (shape, distance, sign) in new[] { (volcano.Reversed(), 0.3, -1.0), (volcano, -0.3, 1.0) })
        {
            var made = shape.Offset(distance, Round);
            Assert.True(made.IsSuccess, $"{distance}: {made.Error?.Code} {made.Error?.Message}");
            // A shape placed by a reflection is offset as its mirror image, built (decision 2817)
            Assert.Equal(sign * 1379.0840598931, made.Value.Shape.IntegrateVolume().Value, 1e-7 * 1379);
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
        // The rim 0.09 from the apex: the reading at the apex holds only within it, and Init's cut at the axis follows the apex's
        // tangent, so the offset is refused, naming the face and where its point is
        Shape crater = Revolved(0.6, 10.6);
        Face pointed = crater.AllFaces().First(f => f.AllEdges().Any(e => e.IsDegenerate));
        foreach (var made in new[] { crater.Offset(0.3, Round), crater.Offset(-0.3, Mitred), crater.Reversed().Offset(0.3, Round) })
        {
            Assert.False(made.IsSuccess);
            Assert.Equal(OffsetDiagnostics.ConeApex, made.Error!.Code);
            Assert.Contains("comes to a point at (0, 0, 10)", made.Error.Message);
            Assert.Contains(made.Error.Shapes, s => s.IsSame(pointed));
        }
        var thick = crater.AllShells()[0].Thicken(0.3, Round);
        Assert.Equal(OffsetDiagnostics.ConeApex, thick.Error?.Code);
        Assert.StartsWith("The thickened solid couldn't be built", thick.Error!.Message);
    }

    [Fact]
    public void A_loft_crater_is_offset_exactly_or_refused()
    {
        // Review 3: +0.3 and +1 round and +0.3 mitred came back as successes whose faces cross (read away at a quarter). Read
        // towards at the apex, and the offset cut where it meets the axis itself (OCCT cut it where the apex's tangent does,
        // 7.5e-4 off), +0.3 round is exact: a loft of coaxial circles is a surface of revolution, its meridian the B-spline of the
        // circles' first poles. +1 reaches the rim from the apex: refused. Inwards, a sphere about the apex, exact
        Shape crater = LoftCrater();
        Assert.Equal(1640.4036323901, crater.IntegrateVolume().Value, 1e-9 * 1640);
        // Exact on Windows; on macOS the last digits have +0.3 refused, its faces read as crossing near the apex. Never a wrong one
        void Exactly(Result<ShapeWithHistory<Shape>> made, double volume)
        {
            if (!OperatingSystem.IsWindows() && made.Error?.Code == DiagnosticCode.InvalidResult)
                return;
            Assert.True(made.IsSuccess, $"{made.Error?.Code} {made.Error?.Message}");
            Assert.Equal(volume, made.Value.Shape.IntegrateVolume().Value, 1e-7 * Math.Abs(volume));
        }
        Exactly(crater.Offset(0.3, Round), 1910.9896250181);
        var far = crater.Offset(1, Round);
        Assert.Equal(OffsetDiagnostics.ConeApex, far.Error?.Code);
        Exactly(crater.Reversed().Offset(0.3, Round), -1392.3329068966);
        // Mitred: the rim's corner is made by OCCT's extension of the curved face, not along its tangent, so the figure with a
        // straight mitre (1913.9787168161) is close, not exact; it was 1912.5350879109 with faces crossing
        var mitred = crater.Offset(0.3, Mitred);
        if (mitred.TryGetValue(out ShapeWithHistory<Shape>? built))
        {
            Assert.Equal(1913.9787168161, built.Shape.IntegrateVolume().Value, 1e-6 * 1913);
        }
    }

    // Review 4's pointed shapes that aren't of revolution: ruled lofts of a point and an ellipse, or a circle off its axis
    private static Shape Ruled(Point3D apex, Curve3D section)
    {
        Shape solid = Sweeps.Loft([ShapeFactory.VertexAt(apex), ShapeFactory.FromEdges([ShapeFactory.FromCurve(section).Value]).Value],
                                  LoftOptions.Default with { MakeSolid = true, Ruled = true }).Value.Shape.AllSolids().Single();
        return solid.IntegrateVolume().Value < 0 ? solid.Reversed() : solid;
    }

    private static readonly Frame3D Base = new(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));

    // Refused before OCCT runs as a point not round enough, naming the face that comes to it
    private static void NotRound<T>(Result<ShapeWithHistory<T>> made, Shape shape, string what) where T : struct, IShape<T>
    {
        Assert.False(made.IsSuccess, $"{what} built");
        Assert.Equal(OffsetDiagnostics.ConeApex, made.Error!.Code);
        Assert.Contains("isn't round enough for an offset across it", made.Error.Message);
        Face pointed = shape.AllFaces().First(f => f.AllEdges().Any(e => e.IsDegenerate));
        Assert.Contains(made.Error.Shapes, s => s.IsSame(pointed));
    }

    [Theory]
    [InlineData("none")]
    [InlineData("turned")]
    [InlineData("reflected")]
    public void A_pointed_loft_that_isnt_a_cone_of_revolution_is_refused_as_not_round(string place)
    {
        // Review 4's MUST 1, cases A and B: offset with round joins they came out valid solids of the wrong size, nothing said
        // (the elliptic cone +0.3 1487.0831127379 for 1487.0101569005, +1 2108.3574170076 for 2107.4662875443; the oblique cone
        // +1 3244.9454476268 for 3244.9520738769), all refused on the base. OCCT caps the point with a sphere cut at a circle,
        // and the point's offset isn't one: refused, every way, both joins
        foreach (Shape made in new[] { Ruled(new Point3D(0, 0, 20), new EllipseCurve3D(Base, 10, 6)), Ruled(new Point3D(3, 0, 20), new CircleCurve3D(Base, 10)) })
        {
            Shape shape = Place(made, place);
            foreach (var options in new[] { Round, Mitred })
            {
                foreach (double d in new[] { 0.3, 1.0 })
                {
                    NotRound(shape.Offset(d, options), shape, $"+{d}");
                    NotRound(shape.Reversed().Offset(-d, options), shape, $"inside out -{d}");
                    NotRound(shape.Reversed().Offset(d, options), shape, $"eroded {d}");
                    NotRound(shape.AllShells()[0].Thicken(d, options), shape, $"shell +{d}");
                }
            }
        }
        if (place == "none")
        {
            var made = Ruled(new Point3D(0, 0, 20), new EllipseCurve3D(Base, 10, 6)).Offset(0.3, Round);
            Assert.StartsWith("The offset couldn't be built: a face comes to a point at (0, 0, 20) that isn't round enough", made.Error!.Message);
            Assert.Contains("one cone less another", made.Error.Message);
        }
    }

    [Theory]
    [InlineData("none")]
    [InlineData("turned")]
    [InlineData("reflected")]
    public void A_tip_bending_more_tightly_than_the_offset_is_refused_as_not_round(string place)
    {
        // Review 4's MUST 1, cases C and D, read away from the axis: a rational ogive with a weight near nought (+0.3 round
        // 1284.3339175958 for 1283.3804577263, tolerances 0.6) and tips whose meridian bends outwards near the point more tightly
        // than the offset, whose swallowtail OCCT kept (+1 round 1836.1349180523 for 1836.1341372, faces crossing). Turned, the
        // base refused them all
        foreach (Shape made in new[]
                 {
                     Revolved([1, 1e-4, 1], (0, 10), (6, 6), (10, 0)),
                     Revolved([], (0, 10), (0.2, 9), (10, 0)),
                     Revolved([], (0, 10), (0.001, 9), (10, 0)),
                     Revolved([], (0, 10), (0.3, 8), (9, 8), (10, 0)),
                     // Its pole's weight near nought: a near-corner at (6, 6), 7.2 from its point, where OCCT's offset came out
                     // 1.06e-5 too big (+0.3 round 1635.7737323953 for 1635.7564111527), refused on the base when turned
                     Revolved([1e-6, 1, 1], (0, 10), (6, 6), (10, 0)),
                 })
        {
            Shape shape = Place(made, place);
            NotRound(shape.Offset(1, Round), shape, "+1");
            NotRound(shape.Reversed().Offset(-1, Round), shape, "inside out -1");
            NotRound(shape.AllShells()[0].Thicken(1, Round), shape, "shell +1");
            NotRound(shape.Offset(1, Mitred), shape, "+1 mitred");
        }
        // Under the rule the same tips build exactly: (0, 10), (0.2, 9), (10, 0), radius 0.265 at its point, +0.1; and
        // (0, 10), (0.4, 9), (10, 0), radius 0.416, +0.3 (Pappus, the meridian's offset and the round tip)
        foreach (var (shape, d, exact) in new[] { (Revolved([], (0, 10), (0.2, 9), (10, 0)), 0.1, 1055.2516026349), (Revolved([], (0, 10), (0.4, 9), (10, 0)), 0.3, 1230.4481246919) })
        {
            var made = Place(shape, place).Offset(d, Round);
            Assert.True(made.IsSuccess, $"{d}: {made.Error?.Code} {made.Error?.Message}");
            // A shape placed by a reflection is offset as its mirror image, built the right way out (decision 2817)
            Assert.Equal(exact, made.Value.Shape.IntegrateVolume().Value, 1e-7 * exact);
        }
    }

    [Theory]
    [InlineData("none")]
    [InlineData("moved")]
    [InlineData("turned")]
    [InlineData("tilted")]
    [InlineData("reflected")]
    [InlineData("far")]
    [InlineData("scaled")]
    public void A_loft_crater_is_exact_or_refused_wherever_it_is_placed(string place)
    {
        // Review 4's SHOULD 2: offset +0.3 with round joins the crater is exact unmoved, and was refused moved, tilted or scaled by
        // 1000 (faces crossing, carrying the exact solid). Its rings are circles approximated separately, so the offset's iso
        // where it is cut at the axis isn't quite a point: the cut lands every point of it on the face's side, and the vertex
        // there covers it (NIT 5). OCCT's check for faces crossing still turns on rounding at the cut's corner, so some
        // placements are refused: loud, never another size
        Shape crater = LoftCrater();
        double k = place == "scaled" ? 1000 : 1;
        Shape shape = place switch
        {
            "moved" => crater.Moved(new Placement(Transform3D.Translation(new Vector3D(1, 2, 3)))),
            "tilted" => crater.Transformed(Transform3D.Translation(new Vector3D(3, -2, 7)) * Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 0), new Direction3D(1, 1, 0)), Angle.FromRadians(0.9)), copyGeometry: true).Value.Shape,
            "far" => crater.Moved(new Placement(Transform3D.Translation(new Vector3D(1000, -2000, 3000)))),
            "scaled" => crater.Transformed(Transform3D.Scale(new Point3D(0, 0, 0), k), copyGeometry: true).Value.Shape,
            _ => Place(crater, place),
        };
        var made = shape.Offset(0.3 * k, Round);
        if (!made.TryGetValue(out ShapeWithHistory<Shape>? built))
        {
            Assert.Equal(DiagnosticCode.InvalidResult, made.Error?.Code);
            return;
        }
        Assert.Equal(1910.9896250181 * k * k * k, built.Shape.IntegrateVolume().Value, 1e-7 * 1910.99 * k * k * k);
        foreach (Face face in built.Shape.AllFaces())
        {
            foreach (Edge edge in face.AllEdges().Where(static e => e.IsDegenerate))
            {
                Vertex vertex = edge.AllVertices()[0];
                var surface = face.ToSurface().Value;
                var (u, v) = surface.Bounds;
                double reach = double.MaxValue;
                // The iso along the face's edge where it was cut: whichever of its four edges' isos lies nearest the vertex
                foreach (var iso in new Func<double, Point3D>[]
                         {
                             t => surface.Evaluate(u.Minimum, v.Minimum + t * (v.Maximum - v.Minimum)), t => surface.Evaluate(u.Maximum, v.Minimum + t * (v.Maximum - v.Minimum)),
                             t => surface.Evaluate(u.Minimum + t * (u.Maximum - u.Minimum), v.Minimum), t => surface.Evaluate(u.Minimum + t * (u.Maximum - u.Minimum), v.Maximum),
                         })
                {
                    reach = Math.Min(reach, Enumerable.Range(0, 65).Max(i => iso(i / 64.0).DistanceTo(vertex.Point)));
                }
                Assert.True(reach <= vertex.Tolerance, $"the iso at the cut reaches {reach:E2} from its vertex, of tolerance {vertex.Tolerance:E2}");
            }
        }
    }

    [Fact]
    public void A_mitred_offset_across_a_loft_point_read_away_is_checked_for_crossing_faces()
    {
        // Review 4's SHOULD 3: a loft of a point and coaxial circles, the first (0.5, 8.5), offset +0.3 with mitred joins: OCCT
        // carries the face on to its axis along its own extension, and the faces crossed (1767.0605270868, OCCT's checker flagging
        // it), on the base too. With mitred joins a pole read away from its axis is now checked for faces crossing. Carried on
        // straight (decision 2893), its face, an offset of the loft, has no straight continuation within the tolerance, so it
        // is refused before anything is made (decision 2898): it was built on OCCT's conversion of that offset surface, an
        // approximation to 1e-4, and its faces were found crossing (review 1's SHOULD 5)
        static Shape Ring(double r, double z) =>
            ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(new Point3D(0, 0, z), new Direction3D(0, 0, 1)), r)).Value]).Value;
        Shape loft = Sweeps.Loft([ShapeFactory.VertexAt(new Point3D(0, 0, 10)), Ring(0.5, 8.5), Ring(6, 6.5), Ring(8.5, 3), Ring(10, 0)],
                                 LoftOptions.Default with { MakeSolid = true }).Value.Shape.AllSolids().Single();
        loft = loft.IntegrateVolume().Value < 0 ? loft.Reversed() : loft;
        var mitred = loft.Offset(0.3, Mitred);
        Assert.Equal(OffsetDiagnostics.MiterNotStraight, mitred.Error?.Code);
        Assert.Equal(OffsetDiagnostics.MiterNotStraight, loft.AllShells()[0].Thicken(0.3, Mitred).Error?.Code);
    }
}
