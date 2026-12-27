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

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

// What the lane's second review found (22 Dec), each as it was found
public partial class VariableFilletTests
{
    private static Shape Cylinder(double radius, double height, double x, double y, double z) =>
        Solid.Cylinder(radius, height, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    private static Shape BoxAt(double dx, double dy, double dz, double x, double y, double z) =>
        Solid.Box(dx, dy, dz, new Frame3D(new Point3D(x, y, z), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    // The blocker: a boss or a rib standing on a face beside the edge, its foot wholly under the round's contact, was deleted
    // without a word, the result the round of the plain box. Nothing takes away what stands out of the face: the law has the room
    // up to its foot, as a radius given has
    [Theory]
    [InlineData("boss", false)]
    [InlineData("boss", true)]
    [InlineData("tall boss", false)]
    [InlineData("low boss", false)]
    [InlineData("rib", false)]
    [InlineData("rib", true)]
    [InlineData("boss on the front", false)]
    public void What_stands_on_a_face_within_the_round_is_never_taken_away(string what, bool twoRadii)
    {
        Shape box = Box(40, 30, 20);
        Shape proud = what switch
        {
            "boss" => Cylinder(0.5, 2, 20, 1.5, 20),
            "tall boss" => Cylinder(1, 10, 30, 1.6, 20),
            "low boss" => Cylinder(0.2, 0.1, 10, 0.5, 20),
            "rib" => BoxAt(6, 1, 3, 17, 1, 20),
            _ => Solid.Cylinder(0.5, 2, new Frame3D(new Point3D(20, 0, 18.5), -Direction3D.UnitY, Direction3D.UnitX)).Value.Shape,
        };
        Shape part = box.Fuse(proud).Value.Shape;
        Assert.Equal(24000 + Volume(proud), Volume(part), 1e-6);
        Edge edge = EdgeAt(part, new Point3D(20, 0, 20));
        foreach (EdgeFillet spec in twoRadii ? [new EdgeFillet(edge, 3, 6)]
                     : new[] { EdgeFillet.Along(edge, RadiusLaw.Linear(3, 6)), EdgeFillet.Along(edge, RadiusLaw.Linear(4.5, 4.5001)), EdgeFillet.Along(edge, RadiusLaw.Smooth(3, 6)) })
        {
            Result<ShapeWithHistory<Shape>> made = part.Fillet([spec]);
            output.WriteLine(made.IsSuccess ? $"{what}: built, volume {Volume(made.Value.Shape):R}" : $"{what}: {made.Error!.Code}: {made.Error.Message}");
            Assert.True(made.IsFailure, "built");
            Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
            // The room is the way to the foot, under the radius there
            Assert.InRange(Value(made.Error, "room"), 0, 0.5 * Value(made.Error, "radius"));
        }
        // And unchecked, what ChFi3d makes of it is the caller's own
    }

    // The same beside the foot: a boss clear of the contact is left standing, and the round is the plain box's
    [Fact]
    public void What_stands_clear_of_the_round_is_left_standing()
    {
        Shape box = Box(40, 30, 20);
        Shape boss = Cylinder(1, 2, 20, 5.7, 20), part = box.Fuse(boss).Value.Shape;
        EdgeFillet Asked(Shape s) => EdgeFillet.Along(EdgeAt(s, new Point3D(20, 0, 20)), RadiusLaw.Linear(3, 6));
        double plain = Volume(Built(box, Asked(box)).Shape);
        Assert.Equal(plain + Volume(boss), Volume(Built(part, Asked(part)).Shape), 1e-6);
    }

    // A dimple the round takes whole, with a pin standing in it higher than the face: the dimple's rim is passed all round, so the
    // law has its room, and ChFi3d deletes dimple and pin alike. The pin isn't the round's to take: refused by the result
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_pin_standing_in_a_dimple_within_the_round_is_not_taken_with_it(bool twoRadii)
    {
        Shape box = Box(40, 30, 20);
        Shape dimpled = box.Cut(Cylinder(0.6, 1, 20, 1.5, 19.7)).Value.Shape;
        EdgeFillet Asked(Shape s) => twoRadii ? new EdgeFillet(EdgeAt(s, new Point3D(20, 0, 20)), 3, 6) : EdgeFillet.Along(EdgeAt(s, new Point3D(20, 0, 20)), RadiusLaw.Linear(3, 6));
        // The dimple alone goes with the round, as before
        double plain = Volume(Built(box, Asked(box)).Shape);
        Assert.Equal(plain, Volume(Built(dimpled, Asked(dimpled)).Shape), 1e-6);
        Shape pinned = dimpled.Fuse(Cylinder(0.2, 2.3, 20, 1.5, 19.7)).Value.Shape;
        Result<ShapeWithHistory<Shape>> made = pinned.Fillet([Asked(pinned)]);
        output.WriteLine(made.IsSuccess ? $"built, volume {Volume(made.Value.Shape):R} against the plain round's {plain:R}" : $"{made.Error!.Code}: {made.Error.Message}");
        Assert.True(made.IsFailure, "built");
        Assert.Contains(made.Error!.Code, new[] { FilletDiagnostics.ReachesFeature, FilletDiagnostics.TooLarge });
    }

    // How far a point is from the boundary of the balls' union, by nothing of the kernel's: the least over the stations within 6
    // of one given of |p - c(w)| - r(w), read every twentieth and then closed in on
    private static double Apart(Func<double, (Point3D Centre, double Radius)> ball, double about, Point3D p)
    {
        double Gap(double w)
        {
            (Point3D centre, double radius) = ball(w);
            return p.DistanceTo(centre) - radius;
        }
        double best = double.PositiveInfinity, at = about;
        for (int i = 0; i <= 240; i++)
        {
            double w = about - 6 + 0.05 * i, gap = Gap(w);
            if (gap < best)
            {
                (best, at) = (gap, w);
            }
        }
        double lo = at - 0.05, hi = at + 0.05, g = (Math.Sqrt(5) - 1) / 2;
        double c = hi - g * (hi - lo), d = lo + g * (hi - lo), fc = Gap(c), fd = Gap(d);
        for (int k = 0; k < 40; k++)
        {
            if (fc < fd)
            {
                (hi, d, fd) = (d, c, fc);
                c = hi - g * (hi - lo);
                fc = Gap(c);
            }
            else
            {
                (lo, c, fc) = (c, d, fd);
                d = lo + g * (hi - lo);
                fd = Gap(d);
            }
        }
        return Math.Abs(Math.Min(best, Math.Min(fc, fd)));
    }

    // The most any point of the faces a round was given is from its balls: each face read on every knot span of its surface,
    // thirty points to each coefficient of a span along the round and eight across it, ten times what the kernel reads, and no
    // point followed up
    private static double Closer(ShapeWithHistory<Shape> made, Edge edge, Func<double, (Point3D Centre, double Radius)> ball, Func<Point3D, double> about)
    {
        double worst = 0;
        foreach (Shape made1 in made.History.Generated(edge).Where(static s => s.Type == ShapeKind.Face))
        {
            Face face = (Face)made1;
            var surface = new FaceSurfaceAdaptor(face);
            BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
            bool fitted = surface.GetType() is SurfaceKind.BSplineSurface or SurfaceKind.BezierSurface;
            int waysU = surface.NbUIntervals(Continuity.CN) * (fitted ? surface.UDegree() + 1 : 4), waysV = surface.NbVIntervals(Continuity.CN) * (fitted ? surface.VDegree() + 1 : 4);
            int nu = waysU * (waysU >= waysV ? 30 : 8), nv = waysV * (waysU >= waysV ? 8 : 30);
            for (int i = 0; i <= nu; i++)
            {
                for (int j = 0; j <= nv; j++)
                {
                    var uv = new Point2D(u1 + (u2 - u1) * i / nu, v1 + (v2 - v1) * j / nv);
                    if (new Kerf.Engine.Classification.FaceClassifier(face, uv, 1e-9).State() is Containment.In or Containment.On)
                    {
                        Point3D p = surface.Value(uv.X, uv.Y);
                        worst = Math.Max(worst, Apart(ball, about(p), p));
                    }
                }
            }
        }
        return worst;
    }

    // The balls along the box's edge through (20, 0, 20), which runs along x: past its ends the law goes on along its slope there
    private static Func<double, (Point3D, double)> AlongTheBox(RadiusLaw law, double slopeAtStart, double slopeAtEnd) => w =>
    {
        double r = w < 0 ? law.RadiusAt(0)!.Value + slopeAtStart * w : w > 40 ? law.RadiusAt(1)!.Value + slopeAtEnd * (w - 40) : law.RadiusAt(w / 40)!.Value;
        r = Math.Max(r, 0);
        return (new Point3D(w, r, 20 - r), r);
    };

    private static readonly RadiusLaw ManySpans = RadiusLaw.Spline(3, [0, 0, 0, 0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1, 1, 1, 1], [2, 2, 4, 1, 4, 1, 4, 1, 4, 1, 4, 2, 2]);

    // The figure stated is a bound: a look ten times as close, with balls of the test's own, finds no more than a two-hundredth
    // above it. (Review 2: on eight points a span the fits of degree 11 and 13 were read too thinly, and up to 2.2 times the
    // figure stated was there: case 81 at the default tolerance 1.3 times, at 1e-4 1.5 times, the law of many spans 2.2 times.)
    // Nor is the figure padded: what is stated is there, within a twentieth
    [Theory]
    [InlineData("case 81", 1e-5)]
    [InlineData("case 81", 1e-4)]
    [InlineData("many spans", 1e-4)]
    [InlineData("many spans", 1e-3)]
    [InlineData("smooth", 1e-5)]
    [InlineData("quadratic", 1e-3)]
    public void The_figure_stated_is_what_a_closer_look_finds(string which, double fit)
    {
        Shape box = Box(40, 30, 20);
        Edge edge = EdgeAt(box, new Point3D(20, 0, 20));
        // The slopes at the ends from the laws' first and last two control radii: degree (r1 - r0) / (first span x 40)
        (RadiusLaw law, double start, double end) = which switch
        {
            "case 81" => (Case81, 3 * (5 - 2) / (0.25 * 40), 3 * (3 - 1) / (0.4 * 40)),
            "many spans" => (ManySpans, 0.0, 0.0),
            "smooth" => (RadiusLaw.Smooth(1, 3), 0.0, 0.0),
            _ => (RadiusLaw.Spline(2, [0, 0, 0, 1, 1, 1], [1, 4, 1]), 2 * 3 / 40.0, -2 * 3 / 40.0),
        };
        Result<ShapeWithHistory<Shape>> made = box.Fillet([EdgeFillet.Along(edge, law)], new FilletOptions { Tolerances = FilletTolerances.Default with { Approximation3D = fit } });
        Assert.True(made.IsSuccess, made.Error?.Message);
        double stated = Value(Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured), "deviation");
        double found = Closer(made.Value, edge, AlongTheBox(law, start, end), static p => p.X);
        output.WriteLine($"{which} at {fit:G}: stated {stated:G4}, a closer look finds {found:G4} ({found / stated:F3} of it)");
        Assert.True(found <= 1.005 * stated, $"stated {stated:G4}, but {found:G4} is there");
        Assert.True(stated <= 1.05 * found, $"stated {stated:G4}, but only {found:G4} is there");
    }

    // The same round a closed rim, where the round's faces are fitted between a plane and a cylinder (review 2: 1.5 times the
    // figure stated at a fit of 1e-3)
    [Theory]
    [InlineData(1e-5)]
    [InlineData(1e-3)]
    public void The_figure_stated_round_a_rim_is_what_a_closer_look_finds(double fit)
    {
        Shape disc = Cylinder(20, 10, 0, 0, 0);
        Edge rim = disc.AllEdges().Single(static e => new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle && c.Value(c.FirstParameter()).Z > 9);
        var curve = new EdgeCurveAdaptor(rim);
        curve.D1(rim.Orientation == Orientation.Forward ? curve.FirstParameter() : curve.LastParameter(), out Point3D from, out Vector3D way);
        double angle = Math.Atan2(from.Y, from.X), turn = (rim.Orientation == Orientation.Forward ? 1 : -1) * Math.Sign(from.X * way.Y - from.Y * way.X), length = 2 * Math.PI * 20;
        RadiusLaw law = RadiusLaw.Spline(2, [0, 0, 0, 0.2, 0.5, 0.8, 1, 1, 1], [2, 2, 6, 1, 2, 2]);
        (Point3D, double) Ball(double w)
        {
            double r = law.RadiusAt(w / length - Math.Floor(w / length))!.Value, a = angle + turn * w / 20;
            return (new Point3D((20 - r) * Math.Cos(a), (20 - r) * Math.Sin(a), 10 - r), r);
        }
        double About(Point3D p) => turn * (Math.Atan2(p.Y, p.X) - angle) * 20;
        Result<ShapeWithHistory<Shape>> made = disc.Fillet([EdgeFillet.Along(rim, law)], new FilletOptions { Tolerances = FilletTolerances.Default with { Approximation3D = fit } });
        Assert.True(made.IsSuccess, made.Error?.Message);
        double stated = Value(Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured), "deviation");
        double found = Closer(made.Value, rim, Ball, About);
        output.WriteLine($"rim at {fit:G}: stated {stated:G4}, a closer look finds {found:G4} ({found / stated:F3} of it)");
        Assert.True(found <= 1.005 * stated, $"stated {stated:G4}, but {found:G4} is there");
        Assert.True(stated <= 1.05 * found, $"stated {stated:G4}, but only {found:G4} is there");
    }

    // A law with a peak of its own on a plain box edge: the two cones cross in a crease there, and the round is right. (Review 2:
    // 49 of 294 such laws were refused as off their round by up to 0.012, the measure having left out, beside the corner of the
    // balls' path, the very ball the point was on.) Built, creased, on its balls by the test's own look, and of the volume
    [Theory]
    [InlineData(1, 4, 1, 0.5)]
    [InlineData(2, 4, 2, 0.5)]
    [InlineData(0.5, 4, 0.5, 0.25)]
    [InlineData(3, 5, 3, 0.75)]
    [InlineData(3, 5, 0.5, 0.75)]
    [InlineData(3, 6, 0.5, 0.75)]
    [InlineData(3, 8, 0.5, 0.75)]
    [InlineData(1, 3, 2, 0.1)]
    public void A_law_with_a_peak_is_on_its_balls(double first, double peak, double last, double where)
    {
        Shape box = Box(40, 30, 20);
        Edge edge = EdgeAt(box, new Point3D(20, 0, 20));
        RadiusLaw law = RadiusLaw.Spline(1, [0, 0, where, 1, 1], [first, peak, last]);
        Result<ShapeWithHistory<Shape>> made = box.Fillet([EdgeFillet.Along(edge, law)]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Shape.Validate().IsValid);
        Assert.Contains(made.Diagnostics, static d => d.Code == FilletDiagnostics.Creased);
        double stated = Value(Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured), "deviation");
        double found = Closer(made.Value, edge, AlongTheBox(law, (peak - first) / (where * 40), (last - peak) / ((1 - where) * 40)), static p => p.X);
        double volume = Volume(made.Value.Shape), expected = 24000 - Off(law, 40);
        output.WriteLine($"{law}: stated {stated:G4}, a closer look finds {found:G4}; volume {volume:R}, the two cones' {expected:R}");
        // Stated up to the faces' boundaries, where the crease's curve on each surface is within 1e-7 of where the two cross
        Assert.InRange(stated, 0, 1e-7);
        Assert.InRange(found, 0, 1e-10);
        Assert.Equal(expected, volume, 5e-3);
    }

    // A chain of two edges, here the two arcs a slanted cut leaves on a cylinder either side of its seam: each edge was taken
    // for the other's end, the contacts cut off there passed each other at the vertex between them, and every law was refused
    // with no room at all where the constant radius and, before the lane, a radius to an end radius were built
    [Fact]
    public void A_chain_of_two_edges_has_its_room()
    {
        Shape cutter = Solid.Box(new Point3D(-20, -20, 0), new Point3D(20, 20, 30)).Value.Shape
            .Transformed(Transform3D.Rotation(new Axis3D(new Point3D(0, 0, 20), Direction3D.UnitY), 0.5)).Value.Shape
            .Transformed(Transform3D.Translation(new Vector3D(0, 0, 22))).Value.Shape;
        Shape cut = Cylinder(10, 30, 0, 0, 0).Cut(cutter).Value.Shape;
        Edge slant = cut.AllEdges().First(static e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Ellipse);
        double constant = Volume(Built(cut, new EdgeFillet(slant, 1)).Shape);
        double varying = Volume(Built(cut, new EdgeFillet(slant, 1, 1.01)).Shape);
        output.WriteLine($"constant 1: {constant:R}; 1 to 1.01: {varying:R}");
        Assert.InRange(constant - varying, 0, 0.5);
        Assert.InRange(constant - Volume(Built(cut, EdgeFillet.Along(slant, RadiusLaw.ChordWidth(2))).Shape), 0, 3);
        // No taper is needed, and the round is the radius's
        Assert.Equal(constant, Volume(Built(cut, EdgeFillet.Along(slant, RadiusLaw.TaperToFit(1))).Shape), 1e-9);
        // What doesn't fit is still refused where it doesn't: the flat is 12.1 wide
        Diagnostic refused = Refused(cut, FilletDiagnostics.TooLarge, EdgeFillet.Along(slant, RadiusLaw.Linear(1, 30)));
        Assert.InRange(Value(refused, "room"), 0.1, 29);
    }

    // A part moved far away, as parts are, by a placement: its copy near the origin kept the geometry where it was made under
    // the placement, so every point read was rounded as far away, the envelope's sections fell back to the ball's great circle,
    // and the round was refused as off its balls (from 1e5 away; a radius to an end radius from 1e6, which was built before the
    // lane). The same round as at the origin, and as on a box made there
    [Theory]
    [InlineData(1e5)]
    [InlineData(1e6)]
    [InlineData(1e7)]
    public void A_part_moved_far_away_is_rounded_as_at_the_origin(double far)
    {
        Shape box = Box(40, 30, 20);
        var by = new Vector3D(far, -2 * far, 3 * far);
        Shape moved = box.Transformed(Transform3D.Translation(by)).Value.Shape, made = BoxAt(40, 30, 20, by.X, by.Y, by.Z);
        Func<Edge, EdgeFillet>[] specs = [e => new EdgeFillet(e, 2, 5), static e => EdgeFillet.Along(e, RadiusLaw.Smooth(1, 3)), static e => EdgeFillet.Along(e, Case81)];
        foreach (Func<Edge, EdgeFillet> spec in specs)
        {
            (Shape here, Result<ShapeWithHistory<Shape>> said) = Built(box, spec(EdgeAt(box, new Point3D(20, 0, 20))));
            double figure = Value(Assert.Single(said.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured), "deviation");
            foreach (Shape there in new[] { moved, made })
            {
                (Shape rounded, Result<ShapeWithHistory<Shape>> result) = Built(there, spec(EdgeAt(there, new Point3D(20, 0, 20).Translated(by))));
                double stated = Value(Assert.Single(result.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured), "deviation");
                output.WriteLine($"{far:G}: volume {Volume(rounded):R} against {Volume(here):R} at the origin; stated {stated:G3} against {figure:G3}");
                Assert.Equal(Volume(here), Volume(rounded), 1e-4);
                Assert.InRange(stated, 0, Math.Max(2 * figure, 1e-9));
            }
        }
    }

    // A round of one width on a box made 3e4 from the origin: the radius for the width was closed in on to 1e-14 of itself, which
    // points rounded to 4e-12 never came to, and the width was refused as one that couldn't be sized
    [Theory]
    [InlineData(1e3)]
    [InlineData(1e4)]
    [InlineData(3e4)]
    public void A_width_is_sized_away_from_the_origin(double far)
    {
        Shape box = BoxAt(40, 30, 20, far, -2 * far, 3 * far);
        Shape made = Built(box, EdgeFillet.Along(EdgeAt(box, new Point3D(20 + far, -2 * far, 20 + 3 * far)), RadiusLaw.ChordWidth(4))).Shape;
        Assert.Equal(24000 - (1 - Math.PI / 4) * 8 * 40, Volume(made), 1e-5);
    }

    // A prism on a regular polygon, its upright edges rounded 3 (all, or all but the one at angle 0): the top's edges are one
    // tangent chain of 2n edges, closed, or of 2n - 1, open, its two ends meeting at the corner left sharp
    private static (Shape Shape, Edge First, double Length) Polygon(int sides, bool open)
    {
        Shape prism = Prism([.. Enumerable.Range(0, sides).Select(i => (30 * Math.Cos(2 * Math.PI * i / sides), 30 * Math.Sin(2 * Math.PI * i / sides)))], 10);
        static (Point3D From, Point3D To) Ends(Edge e)
        {
            var c = new EdgeCurveAdaptor(e);
            return (c.Value(c.FirstParameter()), c.Value(c.LastParameter()));
        }
        Edge[] upright = [.. prism.AllEdges().Where(e => Math.Abs(Ends(e).From.Z - Ends(e).To.Z) > 1e-6 && !(open && Math.Abs(Ends(e).From.Y) < 1e-6 && Ends(e).From.X > 0))];
        Shape rounded = prism.Fillet([.. upright.Select(static e => new EdgeFillet(e, 3))]).Value.Shape;
        double length = 0;
        foreach (Edge e in rounded.AllEdges().Where(e => Ends(e).From.Z > 9.999 && Ends(e).To.Z > 9.999))
        {
            var c = new EdgeCurveAdaptor(e);
            for (int i = 0; i < 64; i++)
            {
                length += c.Value(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * i / 64).DistanceTo(c.Value(c.FirstParameter() + (c.LastParameter() - c.FirstParameter()) * (i + 1) / 64));
            }
        }
        // The first line of the top, from the corner at angle 0, turned to run away from it
        double a = Math.PI / sides;
        var middle = new Point3D(30 * Math.Cos(a) * Math.Cos(a), 30 * Math.Cos(a) * Math.Sin(a), 10);
        Edge side = rounded.AllEdges().First(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Line
            && Math.Abs(Ends(e).From.DistanceTo(middle) + middle.DistanceTo(Ends(e).To) - Ends(e).From.DistanceTo(Ends(e).To)) < 1e-9);
        var line = new EdgeCurveAdaptor(side);
        Edge first = EdgeAt(rounded, line.Value((line.FirstParameter() + line.LastParameter()) / 2), new Vector3D(-Math.Sin(a), Math.Cos(a), 0));
        return (rounded, first, length);
    }

    // Chains of several bends. Review 2: of the open chains only those of 3 edges were built, and of the closed ones only that of
    // 8: the others were refused, most as a radius changing at a corner (the crease there, too flat to find, wasn't looked for
    // where the two surfaces lie within a millionth of each other), the open ones of 5 and 7 as a whole radius off their round
    // (their last face held against the balls carried on past the chain's start, round the corner where its ends meet). Each is
    // built, valid, on its balls, and takes off what the round's section does along the chain, within a twentieth (the bends and
    // the corner where an open chain's ends meet take the rest)
    [Theory]
    [InlineData(3, true)]
    [InlineData(4, true)]
    [InlineData(6, true)]
    [InlineData(8, true)]
    [InlineData(12, true)]
    [InlineData(4, false)]
    [InlineData(6, false)]
    [InlineData(8, false)]
    [InlineData(12, false)]
    [InlineData(24, false)]
    public void Along_a_chain_of_many_bends(int sides, bool open)
    {
        (Shape shape, Edge first, double length) = Polygon(sides, open);
        RadiusLaw law = open ? RadiusLaw.Linear(1, 2) : RadiusLaw.Spline(3, [0, 0, 0, 0, 0.5, 1, 1, 1, 1], [1, 1, 2, 1, 1]);
        // The constant of the law's greatest radius builds
        Built(shape, new EdgeFillet(first, 2));
        (Shape made, Result<ShapeWithHistory<Shape>> result) = Built(shape, EdgeFillet.Along(first, law));
        double stated = Value(Assert.Single(result.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured), "deviation");
        double section = Enumerable.Range(0, 1000).Sum(i => Math.Pow(law.RadiusAt((i + 0.5) / 1000)!.Value, 2)) / 1000 * length * (1 - Math.PI / 4);
        double taken = Volume(shape) - Volume(made);
        output.WriteLine($"{(open ? "open" : "closed")} chain of {(open ? 2 * sides - 1 : 2 * sides)} edges, {length:G6} long: {made.AllFaces().Length} faces, within {stated:G3} of its balls; takes off {taken:G8}, its section along the chain {section:G8}");
        Assert.InRange(stated, 0, 1e-5);
        Assert.InRange(taken / section, 0.95, 1.05);
    }

    // A limit met part way along a chain: a box 40 by 6 whose top is 6 wide, and a quadratic 1, c, 1, which peaks at (1 + c) / 2
    // in the middle, so at c = 11 the round comes just to the top's far edge there. (Review 2: at the limit and a hair either
    // side the answer was that the result wasn't valid, the law scaled to the limit said was refused the same way, and the
    // limit said was the largest control radius, 11.25 for a law that goes to 6.) The law must clear the room by the tolerance;
    // the limit is the greatest radius really reached, the law scaled as said is built, and a hair past it is refused as too large
    [Fact]
    public void A_limit_met_in_the_middle_of_a_chain()
    {
        Shape box = Box(40, 6, 20);
        Edge edge = EdgeAt(box, new Point3D(20, 0, 20));
        static RadiusLaw Peaked(double c, double scale = 1) => RadiusLaw.Spline(2, [0, 0, 0, 1, 1, 1], [scale, c * scale, scale]);
        foreach (double inside in (ReadOnlySpan<double>)[10.9, 10.999, 10.99999])
        {
            Assert.True(Built(box, EdgeFillet.Along(edge, Peaked(inside))).Shape.Validate().IsValid);
        }
        foreach (double c in (ReadOnlySpan<double>)[11 - 1e-9, 11, 11 + 1e-9, 11 + 1e-6, 11.001, 11.1, 30])
        {
            Diagnostic refused = Refused(box, FilletDiagnostics.TooLarge, EdgeFillet.Along(edge, Peaked(c)));
            double limit = Value(refused, DiagnosticValue.Limit), scale = Value(refused, "scale");
            output.WriteLine($"c = {c:R}: {refused.Message}");
            Assert.Equal(6, Value(refused, "room"), 1e-9);
            Assert.Equal((1 + c) / 2, Value(refused, "radius"), 1e-9);
            Assert.Equal(0.5, Value(refused, "position"), 1e-6);
            // The greatest radius the scaled law reaches, just under the room, and not its largest control radius
            Assert.InRange(limit, 6 - 1e-6, 6);
            Assert.Equal(limit, scale * (1 + c) / 2, 2e-9);
            // The law scaled as said is built, and by the limit over its own greatest radius; a millionth more is refused
            Assert.True(Built(box, EdgeFillet.Along(edge, Peaked(c, scale))).Shape.Validate().IsValid);
            Assert.True(Built(box, EdgeFillet.Along(edge, Peaked(c, limit / ((1 + c) / 2)))).Shape.Validate().IsValid);
            Refused(box, FilletDiagnostics.TooLarge, EdgeFillet.Along(edge, Peaked(c, scale * 1.000001)));
        }
        // At an open chain's end the round is cut off and may use the room up, as before: the front is 20 high
        Shape wide = Box(40, 30, 20);
        Assert.True(Built(wide, EdgeFillet.Along(EdgeAt(wide, new Point3D(20, 0, 20)), RadiusLaw.Linear(2, 20))).Shape.Validate().IsValid);
        Refused(wide, FilletDiagnostics.TooLarge, EdgeFillet.Along(EdgeAt(wide, new Point3D(20, 0, 20)), RadiusLaw.Linear(2, 20.001)));
    }

    // A fillet made by Along has its radius from its law. `with` can still set Radius and EndRadius on it: an end radius set so
    // took the law's place by the straight run from its size, and a radius set so was ignored, each without a word (review 2)
    [Fact]
    public void A_law_takes_no_radius_beside_it()
    {
        Shape box = Box(40, 30, 20);
        Edge edge = EdgeAt(box, new Point3D(20, 0, 20)), other = EdgeAt(box, new Point3D(20, 30, 20));
        EdgeFillet along = EdgeFillet.Along(edge, RadiusLaw.Linear(2, 3));
        ArgumentException thrown = Assert.ThrowsAny<ArgumentException>(() => box.Fillet([along with { EndRadius = 5 }]));
        Assert.Contains("EdgeFillet.Along", thrown.Message);
        Assert.ThrowsAny<ArgumentException>(() => box.Fillet([along with { Radius = 7 }]));
        Assert.ThrowsAny<ArgumentException>(() => box.Fillet([along with { EndRadius = 3 }]));
        // On another edge it is the same law there, and unchanged it is itself
        double plain = Volume(Built(box, along).Shape);
        Assert.Equal(plain, Volume(Built(box, along with { Edge = other }).Shape), 1e-9);
        Assert.Equal(plain, Volume(Built(box, along with { Radius = 3 }).Shape), 1e-12);
        // A radius with an end radius set on it is the straight run between them, as it was
        Assert.Equal(plain, Volume(Built(box, new EdgeFillet(edge, 2) with { EndRadius = 3 }).Shape), 1e-12);
        Assert.Equal(plain, Volume(Built(box, new EdgeFillet(edge, 7, 3) with { Radius = 2 }).Shape), 1e-12);
    }
}
