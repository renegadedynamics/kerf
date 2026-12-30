// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>The first review of lane CRN2, step A: right chamfers warned of, and what the warning says for one by an angle.</summary>
public class ChamferNarrowReviewTests
{
    private static Shape Block(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Rod(double x, double y, double z, double radius, double height) => Solid.Cylinder(radius, height, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    private static Edge Along(Shape shape, double y, double z) => shape.AllEdges().First(e => e.AllVertices().ToArray() is { Length: 2 } ends && ends.All(v => Math.Abs(v.Point.Y - y) < 1e-6 && Math.Abs(v.Point.Z - z) < 1e-6));

    private static double Volume(Shape shape) => shape.IntegrateVolume().Value;

    // A plate 60 by 40 by 12 with its upright corners rounded, and a hole through it or a boss on it by one of them
    private static Shape Plate(double corner, double at, double radius, bool boss)
    {
        Shape block = Block(0, 0, 0, 60, 40, 12);
        Shape plate = block.Fillet([.. block.AllEdges().Where(static e => e.AllVertices().ToArray() is { Length: 2 } v && Math.Abs(v[0].Point.Z - v[1].Point.Z) > 1).Select(e => new EdgeFillet(e, corner))]).Value.Shape;
        return boss ? plate.Fuse(Rod(at, at, 11, radius, 8)).Value.Shape : plate.Cut(Rod(at, at, -1, radius, 14)).Value.Shape;
    }

    /// <summary>A hole or a boss that stands further in than the centre of a plate's rounded corner is no nearer the edge for it: the whole contact is on the face. Seen from
    /// the corner's arc it lies where the turned chart is cut open, and the jump there was taken for an edge of the face across every place on the arc.</summary>
    [Theory]
    [InlineData(8, 10, 3, false, 3)]
    [InlineData(10, 14, 3, false, 1.5)]
    [InlineData(10, 14, 3, false, 5)]
    [InlineData(10, 14, 3, true, 1.5)]
    [InlineData(10, 14, 3, true, 5)]
    public void What_stands_past_a_rounded_corners_centre_is_clear_of_the_chamfer(double corner, double at, double radius, bool boss, double d)
    {
        Shape plate = Plate(corner, at, radius, boss);
        Result<ShapeWithHistory<Shape>> made = plate.Chamfer([Along(plate, 0, 12)], d);
        Assert.True(made.IsSuccess, made.Error?.Message);
        double straight = (2 * (60 - (2 * corner))) + (2 * (40 - (2 * corner)));
        Assert.Equal((straight * d * d / 2) + (2 * Math.PI * ((corner * d * d / 2) - (d * d * d / 6))), Volume(plate) - Volume(made.Value.Shape), 1e-4);
        Assert.DoesNotContain(made.Diagnostics, static w => w.Code == FilletDiagnostics.PastFaceEnd);
        Assert.True(plate.ChamferDistanceBound([Along(plate, 0, 12)]).Value is not { } most || most.Value > 5, "The bound is less than what fits.");
    }

    /// <summary>A shaft's end with a flat on its side: the rim's contact is inside the flat, on the end's face all the way.</summary>
    [Theory]
    [InlineData(2, 2.1)]
    [InlineData(2, 3)]
    public void A_flat_on_a_shaft_leaves_its_rim_room(double deep, double d)
    {
        Shape shaft = Rod(0, 0, 0, 10, 30).Cut(Block(-20, -20, 18, 20, -10 + deep, 40)).Value.Shape;
        Edge rim = shaft.AllEdges().First(static e => e.AllVertices().All(static v => v.Point.Z > 29) && e.AllVertices().Any(static v => v.Point.DistanceTo(new Point3D(10, 0, 30)) < 1e-6));
        Result<ShapeWithHistory<Shape>> made = shaft.Chamfer([rim], d);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, static w => w.Code == FilletDiagnostics.PastFaceEnd);
    }

    /// <summary>A bore with a keyway 2.8 deep, its rim chamfered past the keyway's end: the contact is on the face all the way round.</summary>
    [Theory]
    [InlineData(2.5)]
    [InlineData(3)]
    public void A_keyed_bores_rim_has_room_past_the_keyways_end(double d)
    {
        Shape hub = Rod(0, 0, 0, 20, 12).Cut(Rod(0, 0, -1, 4.2, 14)).Value.Shape.Cut(Block(0, -1.5, -1, 7, 1.5, 13)).Value.Shape;
        Edge rim = hub.AllEdges().First(static e => e.AllVertices().ToArray() is { Length: 2 } ends && ends.All(static v => v.Point.Z > 11 && Math.Abs(Math.Sqrt((v.Point.X * v.Point.X) + (v.Point.Y * v.Point.Y)) - 4.2) < 1e-6));
        Result<ShapeWithHistory<Shape>> made = hub.Chamfer([rim], d);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.DoesNotContain(made.Diagnostics, static w => w.Code == FilletDiagnostics.PastFaceEnd);
    }

    /// <summary>A hole beside an edge, 2 from it and taking 6 of its 30: no word where the edge is whole, and none where the face below is in two there.</summary>
    [Theory]
    [InlineData(2.5)]
    [InlineData(4)]
    public void A_hole_by_an_edge_in_two_pieces_is_judged_as_by_one(double d)
    {
        double taken = double.NaN;
        foreach (bool split in new[] { false, true })
        {
            Point3D[] outline = split ? [new(0, 0, 0), new(15, 0, 0), new(30, 0, 0), new(30, 20, 0), new(0, 20, 0)] : [new(0, 0, 0), new(30, 0, 0), new(30, 20, 0), new(0, 20, 0)];
            Shape part = Face.FromWire(Wire.Polygon(outline, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, 12)).Value.Shape
                .Cut(Rod(15, 5, -1, 3, 14), new BooleanOptions { Simplify = false }).Value.Shape;
            Result<ShapeWithHistory<Shape>> made = part.Chamfer([Along(part, 0, 12)], d);
            Assert.True(made.IsSuccess, made.Error?.Message);
            double here = Volume(part) - Volume(made.Value.Shape);
            taken = double.IsNaN(taken) ? here : taken;
            Assert.Equal(taken, here, 1e-6);
            Assert.DoesNotContain(made.Diagnostics, static w => w.Code == FilletDiagnostics.PastFaceEnd);
        }
    }

    // 12 high, with its front, along x, in two pieces
    private static Shape InTwo(params Point3D[] outline) => Face.FromWire(Wire.Polygon(outline, closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, 12)).Value.Shape;

    /// <summary>An edge in two pieces that runs to an acute corner, chamfered more than its last piece has room for: 451.44 is taken for 462.86, and without the
    /// warning nothing says so. It may go once the right shape is built, and not before.</summary>
    [Fact]
    public void An_acute_end_past_the_last_piece_of_an_edge_is_right_or_warned_of()
    {
        const double d = 5.9;
        Shape wedge = InTwo(new(0, 0, 0), new(20, 0, 0), new(30, 0, 0), new(0, 30 / Math.Sqrt(3), 0));
        Result<ShapeWithHistory<Shape>> made = wedge.Chamfer([Along(wedge, 0, 12)], d, new ChamferOptions { NarrowFaces = NarrowFaceChamfer.Continue }); // refused by default since step B
        Assert.True(made.IsSuccess, made.Error?.Message);
        bool right = Math.Abs(Volume(wedge) - Volume(made.Value.Shape) - ((15 * d * d) - (Math.Sqrt(3) * d * d * d / 6))) < 1e-3;
        Assert.True(right || made.Diagnostics.Any(static w => w.Code == FilletDiagnostics.PastFaceEnd), "A wrong volume without a word.");
    }

    /// <summary>A top that tapers from 8 to 2, its front in two pieces and the wide one named: the chamfer follows the other, and is too wide for the top there, whether
    /// its two lengths are the same or not.</summary>
    [Theory]
    [InlineData(4, 4)]
    [InlineData(4, 3)]
    public void A_piece_the_chamfer_runs_on_to_is_judged_with_two_lengths_too(double top, double front)
    {
        Shape taper = InTwo(new(0, 0, 0), new(10, 0, 0), new(30, 0, 0), new(30, 2, 0), new(0, 8, 0));
        Edge wide = taper.AllEdges().First(static e => e.AllVertices().ToArray() is { Length: 2 } ends && ends.All(static v => Math.Abs(v.Point.Y) < 1e-6 && v.Point.Z > 11 && v.Point.X < 11));
        Face on = taper.AllFaces().First(static f => f.AllVertices().All(static v => v.Point.Z > 11));
        Result<ShapeWithHistory<Shape>> made = taper.Chamfer([EdgeChamfer.Distances(wide, top, front, on)], new ChamferOptions { NarrowFaces = NarrowFaceChamfer.Continue }); // refused by default since step B
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(made.Diagnostics, static w => w.Code == FilletDiagnostics.PastFaceEnd);
    }

    /// <summary>What the warning says fits is in the terms of what was asked: a distance and an angle. Just under it there's no warning, and the message gives the distance asked.</summary>
    [Theory]
    [InlineData(30, false)]
    [InlineData(80, false)]
    [InlineData(30, true)]
    [InlineData(60, true)]
    public void The_most_that_fits_by_an_angle_is_the_distance_asked_for(double degrees, bool low)
    {
        // Low: a slab 4 high, its front too short; otherwise a top 30 long tapering from 8 to 2, too narrow for a chamfer given on the front
        Shape part = low ? Block(0, 0, 0, 30, 20, 4)
            : Face.FromWire(Wire.Polygon([new(0, 0, 0), new(30, 0, 0), new(30, 2, 0), new(0, 8, 0)], closed: true).Value, planarOnly: true).Value.Extrude(new Vector3D(0, 0, 12)).Value.Shape;
        double z = low ? 4 : 12, asked = 1.2 * (low ? 4 : 2) / Math.Tan(degrees * Math.PI / 180);
        Edge edge = Along(part, 0, z);
        Face on = part.AllFaces().First(f => f.AllVertices().All(v => low ? v.Point.Z > z - 1 : Math.Abs(v.Point.Y) < 1e-9));
        Result<ShapeWithHistory<Shape>> Made(double distance) => part.Chamfer([EdgeChamfer.DistanceAngle(edge, distance, Angle.FromDegrees(degrees), on)], new ChamferOptions { NarrowFaces = NarrowFaceChamfer.Continue }); // refused by default since step B
        Diagnostic warning = Made(asked).Diagnostics.Single(static w => w.Code == FilletDiagnostics.PastFaceEnd);
        Assert.True(warning.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(asked / 1.2, limit, 1e-6);
        Assert.Contains("a length of " + asked.ToString("G6", CultureInfo.InvariantCulture), warning.Message, StringComparison.Ordinal);
        Assert.DoesNotContain(Made(limit * 0.999).Diagnostics, static w => w.Code == FilletDiagnostics.PastFaceEnd);
    }
}
