// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Tools;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>Fillets whose radius follows a <see cref="RadiusLaw"/> (lane VRF), against volumes and areas worked out apart in
/// <see cref="VariableRound"/>, with SolidCore's recorded values (its oracle's cases 77 to 81) as a second check.</summary>
public partial class VariableFilletTests(ITestOutputHelper output)
{
    private static readonly double[] Case81Knots = [0, 0, 0, 0, 0.25, 0.6, 1, 1, 1, 1], Case81Radii = [2, 5, 1.5, 4, 1, 3];

    private static readonly RadiusLaw Case81 = RadiusLaw.Spline(3, Case81Knots, Case81Radii);

    private static Shape Box(double x, double y, double z) => Solid.Box(x, y, z).Value.Shape;

    private static Shape Prism((double X, double Y)[] corners, double height)
    {
        Wire outline = Wire.Polygon([.. corners.Select(c => new Point3D(c.X, c.Y, 0))], closed: true).Value;
        return Face.FromWire(outline).Value.Extrude(new Vector3D(0, 0, height)).Value.Shape;
    }

    // Case 80's plate, its top narrowing from 20 to 2
    private static Shape Plate() => Prism([(0, 0), (40, 0), (40, 2), (0, 20)], 15);

    // The edge through a point, turned to run the way given there (+X unless said)
    private static Edge EdgeAt(Shape shape, Point3D at, Vector3D? along = null)
    {
        Vector3D way = along ?? new Vector3D(1, 0, 0);
        foreach (Edge edge in shape.AllEdges())
        {
            var curve = new EdgeCurveAdaptor(edge);
            double a = curve.FirstParameter(), b = curve.LastParameter();
            for (int i = 0; i <= 200; i++)
            {
                double t = a + (b - a) * i / 200;
                if (curve.Value(t).DistanceTo(at) < 1e-6 * Math.Max(1, b - a))
                {
                    curve.D1(t, out _, out Vector3D d);
                    return d.Dot(way) > 0 == (edge.Orientation == Orientation.Forward) ? edge : (Edge)((Shape)edge).Reversed();
                }
            }
        }
        throw new InvalidOperationException($"no edge at {at}");
    }

    private static Edge Reversed(Edge edge) => (Edge)((Shape)edge).Reversed();

    // What a law takes off a straight edge between planes meeting at alpha
    private static double Off(RadiusLaw law, double length, double alpha = Math.PI / 2)
    {
        double R(double x) => law.RadiusAt(Math.Clamp(x / length, 0, 1))!.Value;
        double Slope(double x)
        {
            double e = 1e-6 * length, lo = Math.Max(x - e, 0), hi = Math.Min(x + e, length);
            return (R(hi) - R(lo)) / (hi - lo);
        }
        double[] knots = [.. law.Knots.Distinct().Select(k => k * length)];
        return VariableRound.Volume(R, Slope, [.. knots.Zip(knots.Skip(1)).SelectMany(static p => Enumerable.Range(0, 3).Select(i => p.First + (p.Second - p.First) * i / 3)), length], alpha);
    }

    private (Shape Shape, Result<ShapeWithHistory<Shape>> Result) Built(Shape shape, params EdgeFillet[] specs)
    {
        Result<ShapeWithHistory<Shape>> made = shape.Fillet(specs);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics.Select(d => $"{d.Code}: {d.Message}")));
        Assert.True(made.Value.Shape.Validate().IsValid);
        return (made.Value.Shape, made);
    }

    private static double Volume(Shape shape) => shape.IntegrateVolume(new MassOptions { Tolerance = 1e-11 }) is { IsSuccess: true } fine ? fine.Value : shape.IntegrateVolume().Value;

    private static double Area(Shape shape) => shape.IntegrateArea(new MassOptions { Tolerance = 1e-10 }).Value;

    // The volume within a share of what the round takes off or adds, and its round's figure stated and small
    private Shape Check(Shape shape, double expected, double within, double figure, params EdgeFillet[] specs)
    {
        (Shape made, Result<ShapeWithHistory<Shape>> result) = Built(shape, specs);
        double volume = Volume(made);
        Diagnostic said = Assert.Single(result.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured);
        double deviation = Value(said, "deviation");
        output.WriteLine($"{specs[0].Law ?? RadiusLaw.Linear(specs[0].Radius, specs[0].EndRadius ?? specs[0].Radius)}: volume {volume:R}, expected {expected:R}, off {volume - expected:G3}; within {deviation:G3} of the ball's surface");
        Assert.Equal(expected, volume, within);
        Assert.InRange(deviation, 0, figure);
        return made;
    }

    private static Diagnostic Refused(Shape shape, DiagnosticCode code, params EdgeFillet[] specs)
    {
        Result<ShapeWithHistory<Shape>> made = shape.Fillet(specs);
        Assert.True(made.IsFailure);
        Assert.Equal(code, made.Error!.Code);
        return made.Error!;
    }

    private static double Value(Diagnostic diagnostic, string name)
    {
        Assert.True(diagnostic.TryGetValue(name, out double value), $"{diagnostic.Code} has no {name}");
        return value;
    }

    [Fact]
    public void The_closed_forms_agree_with_SolidCore_and_with_each_other()
    {
        (double cone, double round, double strip, double start, double end) = VariableRound.Linear(2, 5, 40, Math.PI / 2);
        Assert.Equal(24000 - 23888.613525715446, cone, 1e-6);
        Assert.Equal(5133.8107297256165, 5200 + round - 2 * strip - start - end, 1e-5);
        Assert.Equal(cone, VariableRound.Volume(x => 2 + 3 * x / 40, _ => 3.0 / 40, [0, 40], Math.PI / 2), 1e-6);
        (cone, round, strip, start, end) = VariableRound.Linear(4, 0, 40, Math.PI / 2);
        Assert.Equal(24000 - 23954.36853310061, cone, 1e-6);
        Assert.Equal(5162.354039819598, 5200 + round - 2 * strip - start - end, 1e-5);
        Assert.Equal(24000 - 23934.448277244028, Off(Case81, 40), 1e-4);
        // At another angle: a constant radius's segment, r² (cot(α/2) − (π − α)/2) a section
        Assert.Equal(9 * 10 * (1 / Math.Tan(0.5) - (Math.PI - 1) / 2), VariableRound.Linear(3, 3, 10, 1).Volume, 1e-9);
        Assert.Equal(VariableRound.Linear(1, 3, 10, 1).Volume, VariableRound.Volume(x => 1 + 0.2 * x, _ => 0.2, [0, 10], 1), 1e-6);
    }

    [Fact]
    public void SolidCores_case_77_a_radius_running_straight()
    {
        Shape box = Box(40, 30, 20);
        Edge edge = EdgeAt(box, new Point3D(20, 0, 20));
        double expected = 24000 - VariableRound.Linear(2, 5, 40, Math.PI / 2).Volume;
        Shape made = Check(box, expected, 1e-6, 1e-6, new EdgeFillet(edge, 2, 5));
        Assert.Equal(5133.8107297256165, Area(made), 1e-5);
        Assert.Equal(7, made.AllFaces().Length);
        // The same edge given the other way round takes its radii the other way round
        Assert.Equal(Volume(made), Volume(Built(box, new EdgeFillet(Reversed(edge), 5, 2)).Shape), 1e-9);
        // Not its mirror image: the narrow end is at x = 0
        Assert.Contains(made.AllVertices(), static v => Kerf.Engine.Topology.Brep.Tool.Pnt(v).DistanceTo(new Point3D(0, 0, 18)) < 5e-2);
    }

    [Theory]
    [InlineData(4, 0)]
    [InlineData(0, 4)]
    public void SolidCores_case_78_a_radius_running_to_nothing_with_a_slope(double from, double to)
    {
        Shape box = Box(40, 30, 20);
        Shape made = Check(box, 24000 - VariableRound.Linear(4, 0, 40, Math.PI / 2).Volume, 1e-6, 1e-6, new EdgeFillet(EdgeAt(box, new Point3D(20, 0, 20)), from, to));
        Assert.Equal(5162.354039819598, Area(made), 1e-5);
        Assert.Equal(7, made.AllFaces().Length);
    }

    [Fact]
    public void SolidCores_case_79_a_round_of_one_width()
    {
        Shape box = Box(40, 30, 20);
        Shape made = Built(box, EdgeFillet.Along(EdgeAt(box, new Point3D(20, 0, 20)), RadiusLaw.ChordWidth(4))).Shape;
        Assert.Equal(24000 - (1 - Math.PI / 4) * 8 * 40, Volume(made), 1e-9);
        Assert.Equal(23931.327412287184, Volume(made), 1e-9);
        Assert.Equal(5148.007518160999, Area(made), 1e-9);
    }

    [Fact]
    public void SolidCores_case_80_a_radius_tapered_to_fit()
    {
        Shape plate = Plate();
        Edge edge = EdgeAt(plate, new Point3D(20, 0, 15));
        // Its law, worked out here: control radii min(3, 0.9 room) at the Greville places, the room the lesser of 20 − 18u and 15
        double[] knots = [0, 0, 0, 0, .. Enumerable.Range(1, 7).Select(static i => i / 8.0), 1, 1, 1, 1];
        RadiusLaw law = RadiusLaw.Spline(3, knots, Enumerable.Range(0, 11).Select(j => Math.Min(3, 0.9 * Math.Min(20 - 6 * (knots[j + 1] + knots[j + 2] + knots[j + 3]), 15))));
        double expected = 0.5 * (20 + 2) * 40 * 15 - Off(law, 40);
        Assert.Equal(6526.062879846153, expected, 1e-4);
        Shape made = Check(plate, expected, 1e-4, 1e-5, EdgeFillet.Along(edge, RadiusLaw.TaperToFit(3)));
        Assert.Equal(2415.1543929588133, Area(made), 1e-4);

        Diagnostic tapered = Assert.Single(plate.Fillet([EdgeFillet.Along(edge, RadiusLaw.TaperToFit(3))]).Diagnostics, static d => d.Code == FilletDiagnostics.TaperedToFit);
        Assert.Equal(Severity.Warning, tapered.Severity);
        double smallest = Value(tapered, "smallest-radius");
        double where = Value(tapered, "position");
        Assert.Equal(1.8, smallest, 1e-9);
        Assert.Equal(1, where, 1e-9);

        // Where it fits, it is the fillet of the radius, with nothing said
        Result<ShapeWithHistory<Shape>> fits = plate.Fillet([EdgeFillet.Along(edge, RadiusLaw.TaperToFit(1.5))]);
        Assert.Empty(fits.Diagnostics);
        Assert.Equal(Volume(plate.Fillet([edge], 1.5).Value.Shape), Volume(fits.Value.Shape));
    }

    [Fact]
    public void SolidCores_case_81_a_spline_radius()
    {
        Shape box = Box(40, 30, 20);
        Shape made = Check(box, 24000 - Off(Case81, 40), 2e-4, 1e-4, EdgeFillet.Along(EdgeAt(box, new Point3D(20, 0, 20)), Case81));
        Assert.Equal(23934.448277244028, Volume(made), 2e-4);
        Assert.Equal(5151.073263624305, Area(made), 1e-3);
        Assert.Equal(7, made.AllFaces().Length);
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e3)]
    public void At_other_scales(double k)
    {
        Shape box = Box(40 * k, 30 * k, 20 * k);
        Edge edge = EdgeAt(box, new Point3D(20 * k, 0, 20 * k));
        double v = k * k * k;
        Check(box, v * (24000 - VariableRound.Linear(2, 5, 40, Math.PI / 2).Volume), 1e-6 * v, 1e-6 * Math.Max(k, 1), new EdgeFillet(edge, 2 * k, 5 * k));
        Check(box, v * (24000 - VariableRound.Linear(4, 0, 40, Math.PI / 2).Volume), 1e-6 * v, 1e-6 * Math.Max(k, 1), new EdgeFillet(edge, 4 * k, 0));
        Check(box, v * (24000 - Off(Case81, 40)), 2e-3 * v, 1e-5 * Math.Max(k, 1), EdgeFillet.Along(edge, RadiusLaw.Spline(3, Case81Knots, Case81Radii.Select(r => r * k))));
    }

    [Fact]
    public void Far_from_the_origin()
    {
        Shape far = Solid.Box(40, 30, 20, new Frame3D(new Point3D(1e6, -2e6, 3e6), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Shape made = Check(far, 24000 - VariableRound.Linear(2, 5, 40, Math.PI / 2).Volume, 1e-3, 1e-6, new EdgeFillet(EdgeAt(far, new Point3D(1e6 + 20, -2e6, 3e6 + 20)), 2, 5));
        Assert.Equal(7, made.AllFaces().Length);
    }

    [Theory]
    [InlineData(2, 5)]
    [InlineData(4, 0)]
    [InlineData(0, 4)]
    public void On_a_concave_edge(double from, double to)
    {
        Shape step = Box(40, 30, 10).Fuse(Box(40, 10, 30)).Value.Shape;
        Check(step, 40 * 30 * 10 + 40 * 10 * 20 + VariableRound.Linear(from, to, 40, Math.PI / 2).Volume, 1e-6, 1e-6, new EdgeFillet(EdgeAt(step, new Point3D(20, 10, 10)), from, to));
    }

    [Theory]
    [InlineData(40, 1, 3)]
    [InlineData(60, 2, 0.5)]
    [InlineData(120, 1, 4)]
    [InlineData(150, 6, 0)]
    public void Between_planes_at_other_angles(double degrees, double from, double to)
    {
        double alpha = degrees * Math.PI / 180;
        // The wedge of that angle about the edge (0, 0, z), 30 on each side
        Shape wedge = Prism(degrees < 90 ? [(0, 0), (30, 0), (30 * Math.Cos(alpha), 30 * Math.Sin(alpha))]
                                         : [(0, 0), (30, 0), (30, 40), (30 * Math.Cos(alpha), 40), (30 * Math.Cos(alpha), 30 * Math.Sin(alpha))], 25);
        double expected = Volume(wedge) - VariableRound.Linear(from, to, 25, alpha).Volume;
        Check(wedge, expected, 1e-6, 1e-6, new EdgeFillet(EdgeAt(wedge, new Point3D(0, 0, 12.5), new Vector3D(0, 0, 1)), from, to));
    }

    [Fact]
    public void Round_a_closed_rim()
    {
        Shape disc = Solid.Cylinder(20, 10).Value.Shape;
        RadiusLaw wave = RadiusLaw.Spline(3, [0, 0, 0, 0, 0.25, 0.5, 0.75, 1, 1, 1, 1], [2, 2, 2.5, 4, 3, 2, 2]);
        double length = 40 * Math.PI;
        VariableRound.Frame Rim(double w) => new(new Point3D(20 * Math.Cos(w / 20), 20 * Math.Sin(w / 20), 10), new Vector3D(-Math.Cos(w / 20), -Math.Sin(w / 20), 0), new Vector3D(0, 0, -1), 1.0 / 20);
        double Around(double w) => wave.RadiusAt(Math.Clamp(w / length - Math.Floor(w / length), 0, 1))!.Value;
        double off = VariableRound.Chain(Rim, Around, [.. Enumerable.Range(0, 9).Select(i => length * i / 8)], -length, 2 * length);
        foreach (int way in (int[])[1, -1])
        {
            Check(disc, Math.PI * 4000 - off, 2e-4, 1e-5, EdgeFillet.Along(EdgeAt(disc, new Point3D(20, 0, 10), new Vector3D(0, way, 0)), wave));
        }

        Diagnostic refused = Refused(disc, FilletDiagnostics.LawNotClosed, new EdgeFillet(EdgeAt(disc, new Point3D(20, 0, 10)), 1, 2));
        Assert.Contains("Linear(1, 2)", refused.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Round_a_closed_rim_a_law_with_corners()
    {
        // A cone's rim, the radius rising straight half way round and falling back: a crease at the far side, and at the start, where
        // the law's slope turns too, a piece of the ball (SolidCore's rig case 22816 before its hole)
        Shape frustum = Solid.Cone(2, 1, 3).Value.Shape;
        RadiusLaw law = RadiusLaw.Spline(1, [0, 0, 0.5, 1, 1], [0.14, 0.28, 0.14]);
        (Shape made, Result<ShapeWithHistory<Shape>> result) = Built(frustum, EdgeFillet.Along(EdgeAt(frustum, new Point3D(1, 0, 3), new Vector3D(0, 1, 0)), law));
        // Between the rounds of the least radius and the greatest, by Pappus (the rig's own bounds)
        Assert.InRange(Volume(made), 7 * Math.PI - 0.04600476, 7 * Math.PI - 0.01167637);
        Assert.Contains(result.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured);
        output.WriteLine($"{made.AllFaces().Length} faces, volume {Volume(made):R}; {string.Join("; ", result.Diagnostics.Select(static d => d.Message))}");
        // The same body whichever way round the law is run
        Assert.Equal(Volume(made), Volume(Built(frustum, EdgeFillet.Along(EdgeAt(frustum, new Point3D(1, 0, 3), new Vector3D(0, -1, 0)), law)).Shape), 1e-6);
        // Falling from the start instead, the crease is there and the piece of the ball at the far side: the first body turned half round
        Shape turned = Built(frustum, EdgeFillet.Along(EdgeAt(frustum, new Point3D(1, 0, 3), new Vector3D(0, 1, 0)), RadiusLaw.Spline(1, [0, 0, 0.5, 1, 1], [0.28, 0.14, 0.28]))).Shape;
        Assert.Equal(Volume(made), Volume(turned), 1e-6);
        Assert.Equal(made.AllFaces().Length, turned.AllFaces().Length);
    }

    // A box 20 by 15 by 10 with one upright edge rounded at 5: its top's chain there runs along y = 15, round the arc, and back along x = 20
    private static Shape RoundedBox()
    {
        Shape box = Box(20, 15, 10);
        return box.Fillet([EdgeAt(box, new Point3D(20, 15, 5), new Vector3D(0, 0, 1))], 5).Value.Shape;
    }

    private const double Arc = 2.5 * Math.PI, Bend = 15 + Arc + 10;

    private static VariableRound.Frame AlongBend(double w)
    {
        Vector3D down = new(0, 0, -1);
        double a = (w - 15) / 5;
        return w < 15 ? new(new Point3D(w, 15, 10), new Vector3D(0, -1, 0), down, 0)
            : w < 15 + Arc ? new(new Point3D(15 + 5 * Math.Sin(a), 10 + 5 * Math.Cos(a), 10), new Vector3D(-Math.Sin(a), -Math.Cos(a), 0), down, 0.2)
            : new(new Point3D(20, 10 - (w - 15 - Arc), 10), new Vector3D(-1, 0, 0), down, 0);
    }

    [Theory]
    [InlineData(1, 1.2)]
    [InlineData(1, 2)]
    [InlineData(1, 4)]
    [InlineData(4, 1)]
    [InlineData(3, 0)]
    [InlineData(0, 3)]
    public void Along_a_chain_of_tangent_edges(double from, double to)
    {
        Shape rounded = RoundedBox();
        double off = VariableRound.Chain(AlongBend, w => Math.Max(from + (to - from) * w / Bend, 0),
                                         [0, 7.5, 12, 14, 15, 16, 15 + Arc / 2, 14 + Arc, 15 + Arc, 16 + Arc, 18 + Arc, Bend], -10, Bend + 10, 40);
        double expected = 3000 - (1 - Math.PI / 4) * 25 * 10 - off;
        // From either end's edge or the arc: the law runs along all three
        Check(rounded, expected, 2e-3, 5e-5, new EdgeFillet(EdgeAt(rounded, new Point3D(7.5, 15, 10)), from, to));
        Check(rounded, expected, 2e-3, 5e-5, new EdgeFillet(EdgeAt(rounded, new Point3D(20, 5, 10), new Vector3D(0, 1, 0)), to, from));
        Edge arc = EdgeAt(rounded, new Point3D(15 + 5 * Math.Sqrt(0.5), 10 + 5 * Math.Sqrt(0.5), 10), new Vector3D(1, -1, 0));
        Check(rounded, expected, 2e-3, 5e-5, new EdgeFillet(arc, from, to));
    }

    [Fact]
    public void One_chain_takes_one_law()
    {
        Shape rounded = RoundedBox();
        Edge near = EdgeAt(rounded, new Point3D(7.5, 15, 10)), far = EdgeAt(rounded, new Point3D(20, 5, 10), new Vector3D(0, -1, 0));
        double alone = Volume(Built(rounded, new EdgeFillet(near, 1, 2)).Shape);
        Assert.Equal(alone, Volume(Built(rounded, new EdgeFillet(near, 1, 2), new EdgeFillet(far, 1, 2)).Shape), 1e-9);
        Refused(rounded, FilletDiagnostics.ConflictingRadii, new EdgeFillet(near, 1, 2), new EdgeFillet(far, 1, 3));
        Refused(rounded, FilletDiagnostics.ConflictingRadii, new EdgeFillet(near, 1, 2), new EdgeFillet(far, 1));
    }

    [Theory]
    [InlineData(4, FilletOutcome.Creased)]
    [InlineData(1, FilletOutcome.Smooth)]
    public void A_law_with_a_corner_of_its_own(double middle, FilletOutcome outcome)
    {
        // At a peak the two cones cross in a crease; at a dip the piece of the ball between them is left
        Shape box = Box(40, 30, 20);
        RadiusLaw law = RadiusLaw.Spline(1, [0, 0, 0.5, 1, 1], [2, middle, 2.5]);
        Shape made = Check(box, 24000 - Off(law, 40), 1e-3, 5e-5, EdgeFillet.Along(EdgeAt(box, new Point3D(20, 0, 20)), law));
        Assert.Equal(outcome == FilletOutcome.Creased ? 8 : 9, made.AllFaces().Length);
        Assert.Equal(outcome == FilletOutcome.Creased, box.Fillet([EdgeFillet.Along(EdgeAt(box, new Point3D(20, 0, 20)), law)]).Diagnostics.Any(static d => d.Code == FilletDiagnostics.Creased));
    }

    public enum FilletOutcome
    {
        Smooth,
        Creased,
    }

    [Fact]
    public void Just_inside_the_room_and_just_past_it()
    {
        Shape plate = Plate();
        Edge edge = EdgeAt(plate, new Point3D(20, 0, 15));
        // The top is 2 wide at x = 40, square to the edge: a radius of 2 there uses it up
        Check(plate, 6600 - VariableRound.Linear(1, 1.999, 40, Math.PI / 2).Volume, 1e-5, 1e-5, new EdgeFillet(edge, 1, 1.999));
        Diagnostic refused = Refused(plate, FilletDiagnostics.TooLarge, new EdgeFillet(edge, 1, 2.001));
        double limit = Value(refused, DiagnosticValue.Limit);
        double room = Value(refused, "room");
        double position = Value(refused, "position");
        Assert.Equal(2, room, 1e-9);
        Assert.Equal(1, position, 1e-9);
        Assert.Equal(2, limit, 1e-6);
        // What it says fits, less a hair: the law scaled as said builds
        Built(plate, new EdgeFillet(edge, 0.999 * limit / 2.001, 0.999 * limit));
        // The other way the wide end is where the room is
        Built(plate, new EdgeFillet(edge, 10, 1));
        Refused(plate, FilletDiagnostics.TooLarge, new EdgeFillet(edge, 16, 1)); // the front is 15 high
    }

    // A box 40 long with a slot from the back of its top to y = depth, wide across x about the middle
    private static Shape Slotted(double depth, double wide) => Box(40, 30, 20).Cut(Solid.Box(wide, 30, 5, new Frame3D(new Point3D(23 - wide / 2, depth, 15), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape;

    [Theory]
    [InlineData(4)]
    [InlineData(0.05)]
    public void A_narrow_feature_beside_the_edge_is_met(double wide)
    {
        Shape slotted = Slotted(2.5, wide);
        Edge edge = EdgeAt(slotted, new Point3D(20, 0, 20));
        Diagnostic refused = Refused(slotted, FilletDiagnostics.TooLarge, new EdgeFillet(edge, 1, 4));
        double room = Value(refused, "room");
        double position = Value(refused, "position");
        Assert.Equal(2.5, room, 1e-9);
        Assert.InRange(position, (23 - wide / 2) / 40 - 1e-9, (23 + wide / 2) / 40 + 1e-9);

        // Tapered, the radius keeps within the room there and is the one asked away from it
        Result<ShapeWithHistory<Shape>> tapered = slotted.Fillet([EdgeFillet.Along(edge, RadiusLaw.TaperToFit(4))]);
        Assert.True(tapered.IsSuccess, string.Join("; ", tapered.Diagnostics.Select(d => d.Message)));
        Diagnostic said = Assert.Single(tapered.Diagnostics, static d => d.Code == FilletDiagnostics.TaperedToFit);
        double smallest = Value(said, "smallest-radius");
        Assert.InRange(smallest, 2, 2.5);
        Assert.True(tapered.Value.Shape.Validate().IsValid);
    }

    // A hole of 0.3 in the top beside the edge, wholly under the round's contact: where all of it is within what the round takes away it goes
    // with it. Where it goes on into the part, or pokes out, it isn't lost silently
    [Theory]
    [InlineData(0.6, 0.3, true)]
    [InlineData(2.4, 0.3, false)]
    [InlineData(0.6, 20, false)]
    [InlineData(1.4, 1.5, false)]
    public void A_hole_within_the_round(double y, double deep, bool within)
    {
        Shape box = Box(40, 30, 20);
        Shape hole = Solid.Cylinder(0.3, deep + 1, new Frame3D(new Point3D(20, y, 20 - deep), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Shape holed = box.Cut(hole).Value.Shape;
        EdgeFillet Asked(Shape s) => EdgeFillet.Along(EdgeAt(s, new Point3D(10, 0, 20)), RadiusLaw.Linear(2, 3));
        double plain = Volume(box.Fillet([Asked(box)]).Value.Shape);
        Result<ShapeWithHistory<Shape>> made = holed.Fillet([Asked(holed)]);
        output.WriteLine(made.IsSuccess ? $"built, {Volume(made.Value.Shape) - plain:G4} off the plain round" : made.Diagnostics[0].Message);
        Assert.True(made.IsSuccess || !within, made.IsSuccess ? "" : made.Diagnostics[0].Message);
        if (made.IsSuccess)
        {
            double expected = Volume(box.Fillet([Asked(box)]).Value.Shape.Cut(hole).Value.Shape);
            Assert.Equal(expected, Volume(made.Value.Shape), 1e-6);
        }
    }

    [Fact]
    public void Two_rounds_share_a_face()
    {
        // The top 10 wide between its two long edges, both rounded: 3 to 5 beside 4 fits up to 10, beside 6 it doesn't
        Shape bar = Box(40, 10, 20);
        Edge front = EdgeAt(bar, new Point3D(20, 0, 20)), back = EdgeAt(bar, new Point3D(20, 10, 20));
        double v = Volume(Built(bar, new EdgeFillet(front, 3, 5), new EdgeFillet(back, 4)).Shape);
        Assert.Equal(8000 - VariableRound.Linear(3, 5, 40, Math.PI / 2).Volume - (1 - Math.PI / 4) * 16 * 40, v, 1e-6);
        Diagnostic refused = Refused(bar, FilletDiagnostics.TooLarge, new EdgeFillet(front, 3, 5), new EdgeFillet(back, 6));
        double room = Value(refused, "room");
        Assert.Equal(4, room, 1e-9);
        // Both tapering from more than half: each to nine tenths of its half
        Result<ShapeWithHistory<Shape>> both = bar.Fillet([EdgeFillet.Along(front, RadiusLaw.TaperToFit(7)), EdgeFillet.Along(back, RadiusLaw.TaperToFit(7))]);
        Assert.True(both.IsSuccess, string.Join("; ", both.Diagnostics.Select(d => d.Message)));
        Assert.Equal(8000 - 2 * (1 - Math.PI / 4) * 4.5 * 4.5 * 40, Volume(both.Value.Shape), 1e-6);
    }

    [Fact]
    public void One_width_where_the_faces_angle_varies()
    {
        // A cylinder cut on a slant: its rim's faces meet at angles from 45 to 135 degrees round it
        double half = 50 / Math.Sqrt(2);
        var slant = new Frame3D(new Point3D(half, -50, 20 - half), new Direction3D(1, 0, 1), new Direction3D(0, 1, 0));
        Shape cut = Solid.Cylinder(10, 40).Value.Shape.Cut(Solid.Box(100, 100, 100, slant).Value.Shape).Value.Shape;
        Edge rim = cut.AllEdges().Single(static e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Ellipse);
        const double Width = 2;
        (Shape made, Result<ShapeWithHistory<Shape>> result) = Built(cut, EdgeFillet.Along(rim, RadiusLaw.ChordWidth(Width)));
        Diagnostic said = Assert.Single(result.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured);
        double off = Value(said, "width-deviation");
        Assert.InRange(off, 0, 1e-6);
        // Across each section of the round's own face, from contact to contact
        foreach (Face face in result.Value.History.Generated(rim).Select(static s => (Face)s))
        {
            var surface = new FaceSurfaceAdaptor(face);
            BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
            for (int i = 0; i <= 200; i++)
            {
                double v = v1 + (v2 - v1) * i / 200;
                Assert.Equal(Width, surface.Value(u1, v).DistanceTo(surface.Value(u2, v)), 2e-5);
            }
        }
        output.WriteLine($"{made.AllFaces().Length} faces, width within {off:G3}");
    }

    [Fact]
    public void A_law_of_many_spans()
    {
        // 60 radii from 1.5 to 3.5, no two neighbours alike: the round follows each span
        const int N = 60;
        double[] knots = [0, 0, 0, 0, .. Enumerable.Range(1, N - 4).Select(static i => i / (N - 3.0)), 1, 1, 1, 1];
        RadiusLaw law = RadiusLaw.Spline(3, knots, Enumerable.Range(0, N).Select(static i => 2.5 + Math.Sin(2.4 * i) * 0.25));
        Shape box = Box(400, 30, 20);
        Check(box, 240000 - Off(law, 400), 2e-3, 1e-4, EdgeFillet.Along(EdgeAt(box, new Point3D(200, 0, 20)), law));
    }

    [Fact]
    public void Nothing_at_both_ends()
    {
        Shape box = Box(40, 30, 20);
        RadiusLaw law = RadiusLaw.Spline(2, [0, 0, 0, 1, 1, 1], [0, 6, 0]);
        Shape made = Check(box, 24000 - Off(law, 40), 1e-3, 1e-4, EdgeFillet.Along(EdgeAt(box, new Point3D(20, 0, 20)), law));
        Assert.Equal(7, made.AllFaces().Length);
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(1e-6)]
    public void At_other_tolerances(double fit)
    {
        Shape box = Box(40, 30, 20);
        FilletOptions options = new() { Tolerances = new FilletOptions().Tolerances with { Approximation3D = fit } };
        Result<ShapeWithHistory<Shape>> made = box.Fillet([EdgeFillet.Along(EdgeAt(box, new Point3D(20, 0, 20)), Case81)], options);
        Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics.Select(d => d.Message)));
        double off = Value(Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured), "deviation");
        output.WriteLine($"{fit}: {off:G3}, volume off {Volume(made.Value.Shape) - 24000 + Off(Case81, 40):G3}");
        Assert.InRange(off, 0, Math.Max(2 * fit, 1e-5));
        Assert.Equal(24000 - Off(Case81, 40), Volume(made.Value.Shape), 200 * Math.Max(fit, 1e-6));
    }

    [Fact]
    public void Tapered_round_a_closed_rim()
    {
        // A disc with a hole near its rim: the round narrows beside the hole, and closes on itself
        Shape disc = Solid.Cylinder(20, 10).Value.Shape.Cut(Solid.Cylinder(3, 10, new Frame3D(new Point3D(15, 0, 0), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape;
        Edge rim = disc.AllEdges().Single(static e => new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle && c.Circle().Radius > 19 && c.Value(0).Z > 9);
        // The room read beside a boss of the same foot: a law that passes a hole has it cut through its round
        Shape bossed = Solid.Cylinder(20, 10).Value.Shape.Fuse(Solid.Cylinder(3, 4, new Frame3D(new Point3D(15, 0, 9), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape;
        Edge beside = bossed.AllEdges().Single(static e => new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle && c.Circle().Radius > 19 && c.Value(0).Z > 9);
        double room = Value(Refused(bossed, FilletDiagnostics.TooLarge, EdgeFillet.Along(beside, RadiusLaw.Spline(1, [0, 0, 0.5, 1, 1], [2.5, 3, 2.5]))), "room");
        // The room s along the rim from the hole is 2 + 0.1125 s^2, the law 2.5 + s / (40 pi): the law passes it most at s = 0.0283, not at 0
        Assert.Equal(2.00009005, room, 1e-7);
        (Shape made, Result<ShapeWithHistory<Shape>> result) = Built(disc, EdgeFillet.Along(rim, RadiusLaw.TaperToFit(3)));
        Diagnostic tapered = Assert.Single(result.Diagnostics, static d => d.Code == FilletDiagnostics.TaperedToFit);
        double smallest = Value(tapered, "smallest-radius");
        Assert.InRange(smallest, 1.5, 2);
        // Between the rounds of the least radius and the one asked
        static double Rim(double r) => 2 * Math.PI * ((1 - Math.PI / 4) * r * r * 20 - (5.0 / 6 - Math.PI / 4) * r * r * r);
        double whole = Volume(disc);
        Assert.InRange(whole - Volume(made), Rim(smallest), Rim(3));
    }

    [Theory]
    [InlineData(1, 2)]
    [InlineData(2, 0)]
    public void Along_a_spline_edge(double from, double to)
    {
        // A prism on a spline: its top edge between the flat top and the swept side, against the balls worked out along the curve
        BezierCurve3D spline = new([new(0, 0, 0), new(12, 9, 0), new(24, -9, 0), new(36, 0, 0)]);
        Wire outline = Wire.FromEdges([Edge.FromCurve(spline).Value, Edge.Line(new Point3D(36, 0, 0), new Point3D(36, 30, 0)).Value,
                                       Edge.Line(new Point3D(36, 30, 0), new Point3D(0, 30, 0)).Value, Edge.Line(new Point3D(0, 30, 0), new Point3D(0, 0, 0)).Value]).Value;
        Shape prism = Face.FromWire(outline).Value.Extrude(new Vector3D(0, 0, 15)).Value.Shape;
        Point3D middle = spline.Evaluate(0.5);
        (Shape made, Result<ShapeWithHistory<Shape>> result) = Built(prism, new EdgeFillet(EdgeAt(prism, new Point3D(middle.X, middle.Y, 15)), from, to));
        double off = Value(Assert.Single(result.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured), "deviation");
        output.WriteLine($"{off:G3}, {made.AllFaces().Length} faces");
        Assert.InRange(off, 0, 2e-5);
    }

    [Fact]
    public void Beside_another_round_at_a_corner()
    {
        // Two edges of one corner, one with a law: built and valid, or refused, and measured where built
        Shape box = Box(40, 30, 20);
        Edge along = EdgeAt(box, new Point3D(20, 0, 20)), up = EdgeAt(box, new Point3D(40, 0, 10), new Vector3D(0, 0, 1)), back = EdgeAt(box, new Point3D(40, 15, 20), new Vector3D(0, 1, 0));
        foreach (EdgeFillet[] specs in (EdgeFillet[][])[[new(along, 2, 3), new(up, 3)], [new(along, 2, 3), new(up, 3), new(back, 3)], [new(along, 3, 2), new(up, 3), new(back, 1, 2)]])
        {
            Result<ShapeWithHistory<Shape>> made = box.Fillet(specs);
            output.WriteLine(made.IsSuccess ? $"built, volume {Volume(made.Value.Shape):R}, {made.Value.Shape.AllFaces().Length} faces: {string.Join("; ", made.Diagnostics.Select(static d => d.Message))}" : made.Error!.Message);
            if (made.IsSuccess)
            {
                Assert.True(made.Value.Shape.Validate().IsValid);
                Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured);
            }
        }
    }

    [Fact]
    public void A_law_of_one_radius_is_the_fillet_of_the_radius()
    {
        Shape box = Box(40, 30, 20);
        Edge edge = EdgeAt(box, new Point3D(20, 0, 20));
        Result<ShapeWithHistory<Shape>> plain = box.Fillet([edge], 3), law = box.Fillet([new EdgeFillet(edge, 3, 3)]);
        Assert.Empty(plain.Diagnostics);
        Assert.Empty(law.Diagnostics);
        Assert.Equal(Volume(plain.Value.Shape), Volume(law.Value.Shape));
        Assert.All(law.Value.History.Generated(edge), static f => Assert.Equal(SurfaceKind.Cylinder, new FaceSurfaceAdaptor((Face)f).GetType()));
        // Measured where asked, and exact
        Diagnostic said = Assert.Single(box.Fillet([edge], 3, new FilletOptions { MeasureRounds = true }).Diagnostics);
        double off = Value(said, "deviation");
        Assert.InRange(off, 0, 1e-12);
    }

    [Fact]
    public void The_S_curves()
    {
        // Level at both ends, start + (end − start)(3t² − 2t³); and the law two radii had, as the engine still builds it: a C2 cubic
        // through them and the same two half the edge past its ends, level there, so 3/7 of the linear slope at each end
        Shape box = Box(40, 30, 20);
        Edge edge = EdgeAt(box, new Point3D(20, 0, 20));
        RadiusLaw smooth = RadiusLaw.Smooth(2, 5);
        for (int i = 0; i <= 10; i++)
        {
            double t = i / 10.0;
            Assert.Equal(2 + 3 * (3 * t * t - 2 * t * t * t), smooth.RadiusAt(t)!.Value, 1e-12);
        }
        var engine = new Kerf.Engine.Fillets.Api.MakeFillet(box);
        engine.Add(2, 5, EdgeAt(box, new Point3D(20, 0, 20)));
        engine.Build();
        Check(box, 24000 - Off(smooth, 40), 1e-3, 1e-5, EdgeFillet.Along(edge, smooth));
        RadiusLaw had = RadiusLaw.Spline(3, [0, 0, 0, 0, 1, 1, 1, 1], [2, 2 + 3 / 7.0, 5 - 3 / 7.0, 5]);
        Shape made = Check(box, 24000 - Off(had, 40), 1e-3, 1e-5, EdgeFillet.Along(edge, had));
        Assert.Equal(Volume(engine.Shape()), Volume(made), 1e-3);
    }

    [Fact]
    public void Laws_are_checked_and_equal_by_value()
    {
        Assert.Equal(RadiusLaw.Linear(1, 2), RadiusLaw.Spline(1, [0, 0, 1, 1], [1, 2]));
        Assert.Equal(RadiusLaw.Linear(1, 2).GetHashCode(), RadiusLaw.Spline(1, [0, 0, 1, 1], [1, 2]).GetHashCode());
        Assert.NotEqual(RadiusLaw.Linear(1, 2), RadiusLaw.Linear(2, 1));
        Assert.Equal(RadiusLaw.Linear(2, 1), RadiusLaw.Linear(1, 2).Reversed());
        Assert.NotEqual(RadiusLaw.TaperToFit(2), RadiusLaw.ChordWidth(2));
        Assert.Null(RadiusLaw.TaperToFit(2).RadiusAt(0.5));
        for (int i = 0; i <= 20; i++)
        {
            Assert.Equal(Case81.RadiusAt(i / 20.0)!.Value, Case81.Reversed().RadiusAt(1 - i / 20.0)!.Value, 1e-12);
        }
        Assert.ThrowsAny<ArgumentException>(static () => RadiusLaw.Linear(0, 0));
        Assert.ThrowsAny<ArgumentException>(static () => RadiusLaw.Linear(-1, 2));
        Assert.ThrowsAny<ArgumentException>(static () => RadiusLaw.Linear(double.NaN, 2));
        Assert.ThrowsAny<ArgumentException>(static () => RadiusLaw.TaperToFit(0));
        Assert.ThrowsAny<ArgumentException>(static () => RadiusLaw.ChordWidth(double.PositiveInfinity));
        Assert.ThrowsAny<ArgumentException>(static () => RadiusLaw.Spline(1, [0, 0, 0.5, 1, 1], [1, 0, 1]));      // nothing in the middle
        Assert.ThrowsAny<ArgumentException>(static () => RadiusLaw.Spline(1, [0, 0, 0.5, 0.5, 1, 1], [1, 1, 2, 2])); // a jump
        Assert.ThrowsAny<ArgumentException>(static () => RadiusLaw.Spline(2, [0, 0, 0.5, 1, 1, 1], [1, 1, 1]));   // not clamped
        Assert.ThrowsAny<ArgumentException>(static () => RadiusLaw.Spline(1, [1, 1, 2, 2], [1, 1]));                  // not from 0 to 1
        Assert.ThrowsAny<ArgumentException>(static () => RadiusLaw.Spline(10, [], []));
        Shape box = Box(10, 10, 10);
        Edge edge = box.AllEdges()[0];
        Assert.ThrowsAny<ArgumentException>(() => box.Fillet([new EdgeFillet(edge, 0, 0)]));
        Assert.ThrowsAny<ArgumentException>(() => box.Fillet([new EdgeFillet(edge, 0)]));
        Assert.ThrowsAny<ArgumentException>(() => box.Fillet([new EdgeFillet(edge, 1, -1)]));
    }
}
