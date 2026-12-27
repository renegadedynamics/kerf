// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

// Round 4 (27 Dec): what the third review found, with the features beside the edges held by one check for every radius (decisions 86101
// and 81116); the cases of SolidCore that the S-curve got wrong; and the radius read off the part along its edge
public partial class VariableFilletTests
{
    // Lost in silence before: the part's own round came out, the feature gone
    private void KeptOrRefused(Shape part, Shape with, Result<ShapeWithHistory<Shape>> made, Func<Shape, Shape> put)
    {
        if (made.IsFailure)
        {
            output.WriteLine($"{made.Error!.Code}: {made.Error.Message}");
            return;
        }
        double feature = Volume(with) - Volume(part), plain = Volume(made.Value.Shape);
        output.WriteLine($"built, volume {plain:R}, the feature {feature:G6}");
        Assert.Equal(plain, Volume(put(made.Value.Shape)), 1e-6);
    }

    /// <summary>The bevelled end of review 3's first finding: a boss behind the bevel, on the end face, in what the round takes from it.</summary>
    [Theory]
    [InlineData("pin 0.8", true)]
    [InlineData("pin 0.5", true)]
    [InlineData("dome", true)]
    [InlineData("pin 0.5 high", true)]
    [InlineData("pin 0.8", false)]
    [InlineData("pin 0.5 high", false)]
    [InlineData("block over the bevel's edge", true)]
    [InlineData("block over the bevel's edge", false)]
    [InlineData("block over the top's edge", true)]
    public void A_boss_behind_a_bevelled_end_is_never_taken_away(string what, bool chain)
    {
        Shape sharp = Prism([(0, 0), (77, 0), (80, 3), (80, 60), (0, 60)], 40);
        Shape plain = chain ? sharp.Fillet([EdgeAt(sharp, new Point3D(0, 0, 20), new Vector3D(0, 0, 1))], 12).Value.Shape : sharp;
        Shape tool = what switch
        {
            "pin 0.8" => Rod(new(79, 6, 38), new(1, 0, 0), 0.8, 3),
            "pin 0.5" => Rod(new(79, 5, 37.5), new(1, 0, 0), 0.5, 2),
            "pin 0.5 high" => Rod(new(79, 5, 39.3), new(1, 0, 0), 0.5, 2),
            "dome" => Solid.Sphere(1, new Frame3D(new Point3D(80, 6, 38), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape,
            // Their feet are part of the end face's outline, not a hole in it
            "block over the bevel's edge" => Block(78, 2, 37, 82, 4, 38),
            _ => Block(79, 5, 39, 82, 6, 40),
        };
        Shape part = plain.Fuse(tool).Value.Shape;
        foreach (string how in new[] { "one radius", "two radii", "smooth", "chamfer" })
        {
            Edge edge = Near(part, new Point3D(40, 0, 40));
            Result<ShapeWithHistory<Shape>> made = how switch
            {
                "one radius" => part.Fillet([edge], 10),
                "two radii" => part.Fillet([new EdgeFillet(edge, 9, 10)]),
                "smooth" => part.Fillet([EdgeFillet.Along(edge, RadiusLaw.Smooth(9, 10))]),
                _ => part.Chamfer([EdgeChamfer.Symmetric(edge, 10)]),
            };
            output.WriteLine(how);
            KeptOrRefused(plain, part, made, s => s.Fuse(tool).Value.Shape);
        }
    }

    /// <summary>A boss on a ledge past a chain's end, lower than the edge and under the round's sweep carried on: deleted without a word by a constant
    /// radius until this round, on 0.14's integration too.</summary>
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(5)]
    public void A_boss_on_a_ledge_past_a_chains_end_is_never_taken_away(double down)
    {
        Shape step = Block(0, 0, 0, 20, 15, 10).Fuse(Block(19, 0, 0, 24, 15, 10 - down)).Value.Shape.Simplify().Value.Shape;
        Shape plain = step.Fillet([Near(step, new Point3D(0, 0, 4))], 4).Value.Shape, boss = Cylinder(0.2, 1, 20.6, 0.5, 9.5 - down);
        Shape part = plain.Fuse(boss).Value.Shape;
        foreach (string how in new[] { "one radius", "linear", "chamfer" })
        {
            Edge edge = Near(part, new Point3D(12, 0, 10));
            output.WriteLine(how);
            KeptOrRefused(plain, part, how switch
            {
                "one radius" => part.Fillet([edge], 3),
                "linear" => part.Fillet([new EdgeFillet(edge, 3, 2.5)]),
                _ => part.Chamfer([EdgeChamfer.Symmetric(edge, 3)]),
            }, s => s.Fuse(boss).Value.Shape);
        }
    }

    /// <summary>A dimple across the joint of a wall's flat and its round, taken whole: the plain round, whichever edge of the chain is picked.</summary>
    [Theory]
    [InlineData("convex bend", "line")]
    [InlineData("convex bend", "arc")]
    [InlineData("convex bend", "both")]
    [InlineData("inner bend", "line")]
    [InlineData("inner bend", "arc")]
    [InlineData("inner bend", "both")]
    [InlineData("slot", "line")]
    [InlineData("slot", "arc")]
    [InlineData("slot", "both")]
    public void A_dimple_across_a_joint_is_taken_whole(string where, string pick)
    {
        double c = Math.Sqrt(0.5);
        Shape plain;
        Point3D line, arc, wall;
        switch (where)
        {
            case "convex bend":
                (plain, line, arc, wall) = (RoundedBox(), new(7.5, 15, 10), new(15 + 5 * c, 10 + 5 * c, 10), new(15, 15, 9.3));
                break;
            case "inner bend":
                Shape el = Prism([(0, 0), (30, 0), (30, 10), (10, 10), (10, 30), (0, 30)], 10);
                plain = el.Fillet([EdgeAt(el, new Point3D(10, 10, 5), new Vector3D(0, 0, 1))], 4).Value.Shape;
                (line, arc, wall) = (new(22, 10, 10), new(14 - 4 * c, 14 - 4 * c, 10), new(14, 10, 9.3));
                break;
            default:
                Shape slot = Cylinder(4, 20, -5, 0, -5).Fuse(Cylinder(4, 20, 5, 0, -5)).Value.Shape.Fuse(Block(-5, -4, -5, 5, 4, 15)).Value.Shape;
                plain = Block(-15, -12, 0, 15, 12, 10).Cut(slot).Value.Shape;
                (line, arc, wall) = (new(0, -4, 10), new(9, 0, 10), new(5, -4, 9.3));
                break;
        }
        foreach (double radius in new[] { 0.1, 0.3 })
        {
            Shape part = plain.Cut(Rod(wall.Translated(new Vector3D(0, -0.1, 0)), new(0, 1, 0), radius, 0.3)).Value.Shape;
            foreach (bool chamfer in new[] { false, true })
            {
                Shape Made(Shape s)
                {
                    Edge[] edges = [.. new[] { line, arc }.Where((_, i) => pick == "both" || pick == (i == 0 ? "line" : "arc")).Select(p => Near(s, p))];
                    Result<ShapeWithHistory<Shape>> made = chamfer ? s.Chamfer(edges.Select(static e => EdgeChamfer.Symmetric(e, 2.5))) : s.Fillet(edges, 2.5);
                    Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics.Select(static d => d.Message)));
                    return made.Value.Shape;
                }
                Assert.Equal(Volume(Made(plain)), Volume(Made(part)), 2e-6);
            }
        }
    }

    private static Edge Near(Shape shape, Point3D at)
    {
        Edge? found = null;
        double least = 0.05;
        foreach (Edge edge in shape.AllEdges())
        {
            var curve = new EdgeCurveAdaptor(edge);
            double a = curve.FirstParameter(), b = curve.LastParameter();
            for (int i = 0; i <= 1000; i++)
            {
                if (curve.Value(a + (b - a) * i / 1000).DistanceTo(at) is var d && d < least)
                {
                    (least, found) = (d, edge);
                }
            }
        }
        return found ?? throw new InvalidOperationException($"no edge near {at}");
    }

    /// <summary>A step's top edge and its foot in one call, a dimple in the riser that the top's round takes, nearer the foot.</summary>
    [Theory]
    [InlineData(7, 1, 10.5, 0.1)]
    [InlineData(7, 0.5, 10.6, 0.15)]
    [InlineData(8.5, 0.5, 9.5, 0.25)]
    [InlineData(6, 2, 11, 0.03)]
    public void A_dimple_between_a_convex_and_a_concave_edge_is_taken(double top, double foot, double y, double deep)
    {
        Shape step = Prism([(0, 0), (30, 0), (30, 6), (15, 6), (15, 16), (0, 16)], 20);
        Shape dimple = Rod(new(15 - deep, y, 10), new(1, 0, 0), 0.2, 2), part = step.Cut(dimple).Value.Shape;
        foreach (bool chamfer in new[] { false, true })
        {
            Shape Made(Shape s)
            {
                Edge one = Near(s, new Point3D(15, 16, 3)), two = Near(s, new Point3D(15, 6, 3));
                Result<ShapeWithHistory<Shape>> made = chamfer ? s.Chamfer([EdgeChamfer.Symmetric(one, top), EdgeChamfer.Symmetric(two, foot)])
                    : s.Fillet([new EdgeFillet(one, top), new EdgeFillet(two, foot)]);
                Assert.True(made.IsSuccess, string.Join("; ", made.Diagnostics.Select(static d => d.Message)));
                return made.Value.Shape;
            }
            // As drilled after the round: a sliver of the deeper two is left
            Assert.Equal(Volume(Made(step).Cut(dimple).Value.Shape), Volume(Made(part)), 2e-6);
        }
    }

    /// <summary>On a part a thousandth of the size, where a Boolean's edges are looser than its faces for the size: a dimple in a disc's side near
    /// the rim, taken whole.</summary>
    [Theory]
    [InlineData(1, 0)]
    [InlineData(1e-3, 0)]
    [InlineData(1e-3, 0.7)]
    [InlineData(1e-3, 2.1)]
    [InlineData(1e-3, 4)]
    public void A_dimple_beside_a_rim_is_taken_whole_at_any_size(double k, double turn)
    {
        Shape disc = Cylinder(10 * k, 8 * k, 0, 0, 0);
        var way = new Vector3D(Math.Cos(turn), Math.Sin(turn), 0);
        Shape part = disc.Cut(Rod(new Point3D(0, 0, 0).Translated(9.9 * k * way + new Vector3D(0, 0, 7.5 * k)), way, 0.25 * k, k)).Value.Shape;
        double want = Math.PI * 800 * k * k * k;
        // Across the side's own seam a dimple is part of its outline, which leaves a law no room: refused, not built wrong
        if (turn == 0)
        {
            Edge edge = part.AllEdges().First(e => new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle && Math.Abs(c.Value(0).Z - 8 * k) < 1e-9);
            Refused(part, FilletDiagnostics.TooLarge, EdgeFillet.Along(edge, RadiusLaw.Spline(3, [0, 0, 0, 0, 0.5, 1, 1, 1, 1], [2 * k, 2 * k, 2.5 * k, 2 * k, 2 * k])));
        }
        foreach (string how in turn == 0 ? ["one radius", "chamfer"] : new[] { "one radius", "law", "chamfer" })
        {
            double Made(Shape s)
            {
                Edge rim = s.AllEdges().First(e => new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle && Math.Abs(c.Value(0).Z - 8 * k) < 1e-9
                                                   && Math.Abs(c.Value(0).DistanceTo(new Point3D(0, 0, 8 * k)) - 10 * k) < 1e-9);
                Result<ShapeWithHistory<Shape>> made = how switch
                {
                    "one radius" => s.Fillet([rim], 2 * k),
                    "law" => s.Fillet([EdgeFillet.Along(rim, RadiusLaw.Spline(3, [0, 0, 0, 0, 0.5, 1, 1, 1, 1], [2 * k, 2 * k, 2.5 * k, 2 * k, 2 * k]))]),
                    _ => s.Chamfer([EdgeChamfer.Symmetric(rim, 2 * k)]),
                };
                Assert.True(made.IsSuccess, how + ": " + string.Join("; ", made.Diagnostics.Select(static d => d.Message)));
                return Volume(made.Value.Shape);
            }
            double plain = Made(disc), dimpled = Made(part);
            output.WriteLine($"{how}: {plain:R}, {dimpled:R}, off {(dimpled - plain) / want:G3} of the part");
            Assert.Equal(1, dimpled / plain, 1e-7);
        }
    }

    /// <summary>A nick in a chain's edge cuts the chain in two: one run picked is rounded as it was before the lane, with a law running along what
    /// is picked (the coordinator's ruling on review 3's item 5).</summary>
    [Theory]
    [InlineData(0.2)]
    [InlineData(0.6)]
    public void One_run_of_a_nicked_chain_is_rounded(double nick)
    {
        Shape box = Box(40, 20, 12);
        Shape plain = box.Fillet([EdgeAt(box, new Point3D(0, 0, 6), new Vector3D(0, 0, 1))], 4).Value.Shape;
        Shape part = plain.Cut(Block(20 - nick, -1, 12 - nick, 20 + nick, nick, 13)).Value.Shape;
        Result<ShapeWithHistory<Shape>> one = part.Fillet([Near(part, new Point3D(10, 0, 12))], 3);
        output.WriteLine(one.IsSuccess ? $"one radius: {Volume(one.Value.Shape):R}, the plain round {Volume(plain.Fillet([Near(plain, new Point3D(10, 0, 12))], 3).Value.Shape):R}" : $"{one.Error!.Code}: {one.Error.Message}");
        Result<ShapeWithHistory<Shape>> law = part.Fillet([new EdgeFillet(Near(part, new Point3D(10, 0, 12)), 3, 2)]);
        output.WriteLine(law.IsSuccess ? $"law: {Volume(law.Value.Shape):R}" : $"{law.Error!.Code}: {law.Error.Message}");
        Assert.True(one.IsSuccess);
        Assert.Equal(Volume(plain.Fillet([Near(plain, new Point3D(10, 0, 12))], 3).Value.Shape), Volume(one.Value.Shape), 1e-6);
    }

    /// <summary>The cases of SolidCore's that the S-curve built wrong, or that threw, against the cone they are part of.</summary>
    [Theory]
    [InlineData(60, 40, 20, 5, 1, 47867.141499)]
    [InlineData(60, 40, 20, 5, 0, 47892.944026)]
    [InlineData(60, 40, 20, 5, 1e-3, 47892.922513)]
    [InlineData(20, 30, 20, 1, 5, 11956.222426)]
    public void The_cases_an_S_curve_got_wrong(double x, double y, double z, double from, double to, double solidCore)
    {
        Shape box = Box(x, y, z);
        double expected = x * y * z - VariableRound.Linear(from, to, x, Math.PI / 2).Volume;
        Assert.Equal(solidCore, expected, 2e-6);
        Check(box, expected, 1e-6, 1e-6, new EdgeFillet(EdgeAt(box, new Point3D(x / 2, 0, z)), from, to));
    }

    // The faces' contact lines read off the part: at each point of an edge the round shares with the top, how far it is from the edge that was there and
    // where along it. The ball that touches there touches square to the face, so between the top and a face at an angle it is at that station and its
    // radius that distance times the tangent of half the angle between them: nothing of the law's or the fillet's code
    private void Contacts(Shape made, double top, Func<Point3D, (double Off, double Station)> from, Func<double, double> reach, double within, int least)
    {
        int read = 0;
        double worst = 0;
        foreach (Face face in made.AllFaces())
        {
            var surface = new FaceSurfaceAdaptor(face);
            if (surface.GetType() != SurfaceKind.Plane || Math.Abs(surface.Plane().Origin.Z - top) > 1e-9 || Math.Abs(surface.Plane().Axis.Direction.Z) < 1 - 1e-12)
            {
                continue;
            }
            foreach (Edge edge in face.AllEdges())
            {
                var curve = new EdgeCurveAdaptor(edge);
                double a = curve.FirstParameter(), b = curve.LastParameter();
                foreach (double u in Enumerable.Range(0, 41).Select(static i => i / 40.0))
                {
                    (double off, double station) = from(curve.Value(a + (b - a) * u));
                    if (double.IsNaN(off))
                    {
                        continue;
                    }
                    read++;
                    worst = Math.Max(worst, Math.Abs(off - reach(station)));
                }
            }
        }
        output.WriteLine($"{read} points of the contact, {worst:G3} off at most");
        Assert.True(read >= least, $"{read} points");
        Assert.InRange(worst, 0, within);
    }

    public static TheoryData<string, double> LawsOnPrisms()
    {
        var data = new TheoryData<string, double>();
        foreach (string law in new[] { "linear", "to nothing", "from nothing", "smooth", "spline" })
        {
            foreach (double degrees in new[] { 60.0, 90, 130 })
            {
                data.Add(law, degrees);
            }
        }
        return data;
    }

    private static RadiusLaw Law(string name) => name switch
    {
        "linear" => RadiusLaw.Linear(1, 3),
        "to nothing" => RadiusLaw.Linear(3, 0),
        "from nothing" => RadiusLaw.Linear(0, 3),
        "smooth" => RadiusLaw.Smooth(1, 3),
        _ => RadiusLaw.Spline(3, [0, 0, 0, 0, 0.4, 1, 1, 1, 1], [1, 3, 1.5, 2.5, 2]),
    };

    // The radius each says, written out again: a straight line, 3t² - 2t³, and de Boor's sum by its own recursion
    private static double Said(string name, double t) => name switch
    {
        "linear" => 1 + 2 * t,
        "to nothing" => 3 - 3 * t,
        "from nothing" => 3 * t,
        "smooth" => 1 + 2 * (3 * t * t - 2 * t * t * t),
        _ => new[] { 1, 3, 1.5, 2.5, 2 }.Select((r, i) => r * BSpline(i, 3, t)).Sum(),
    };

    private static double BSpline(int i, int degree, double t)
    {
        double[] k = [0, 0, 0, 0, 0.4, 1, 1, 1, 1];
        if (degree == 0)
        {
            return t >= k[i] && (t < k[i + 1] || (t == 1 && k[i + 1] == 1 && k[i] < 1)) ? 1 : 0;
        }
        double left = k[i + degree] > k[i] ? (t - k[i]) / (k[i + degree] - k[i]) * BSpline(i, degree - 1, t) : 0;
        double right = k[i + degree + 1] > k[i + 1] ? (k[i + degree + 1] - t) / (k[i + degree + 1] - k[i + 1]) * BSpline(i + 1, degree - 1, t) : 0;
        return left + right;
    }

    /// <summary>The radius along a straight edge of a prism, read from its contact on the top.</summary>
    [Theory]
    [MemberData(nameof(LawsOnPrisms))]
    public void The_radius_along_a_prisms_edge_is_the_laws(string law, double degrees)
    {
        // A wall that leans, so that the top and it meet at the angle: a prism along x
        double angle = degrees * Math.PI / 180;
        Wire outline = Wire.Polygon([new(0, 0, 20), new(0, 30, 20), new(0, 30, 0), new(0, 20 / Math.Tan(angle), 0)], closed: true).Value;
        Shape prism = Face.FromWire(outline).Value.Extrude(new Vector3D(40, 0, 0)).Value.Shape;
        (Shape made, _) = Built(prism, EdgeFillet.Along(EdgeAt(prism, new Point3D(20, 0, 20)), Law(law)));
        // The end faces' own lines on the top aren't the contact
        Contacts(made, 20, static p => p.Y > 25 || p.X < 1e-6 || p.X > 40 - 1e-6 ? (double.NaN, 0) : (p.Y, p.X / 40), t => Said(law, t) / Math.Tan(angle / 2), 1e-5, 35);
        Assert.Equal(Volume(prism) - Off(Law(law), 40, angle), Volume(made), 1e-4);
    }

    /// <summary>Round a cylinder's rim, and a hole's: from the edge's own start, by its angle.</summary>
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void The_radius_round_a_rim_is_the_laws(bool hole)
    {
        Shape part = hole ? Box(40, 40, 10).Cut(Cylinder(8, 20, 20, 20, -5)).Value.Shape : Cylinder(8, 10, 20, 20, 0);
        Edge rim = part.AllEdges().First(static e => new EdgeCurveAdaptor(e) is var c && c.GetType() == CurveKind.Circle && Math.Abs(c.Value(0).Z - 10) < 1e-9);
        var curve = new EdgeCurveAdaptor(rim);
        bool forward = rim.Orientation == Orientation.Forward;
        curve.D1(forward ? curve.FirstParameter() : curve.LastParameter(), out Point3D start, out Vector3D along);
        double first = Math.Atan2(start.Y - 20, start.X - 20), way = Math.Sign(((start.X - 20) * along.Y - (start.Y - 20) * along.X) * (forward ? 1 : -1));
        RadiusLaw law = RadiusLaw.Spline(3, [0, 0, 0, 0, 0.4, 1, 1, 1, 1], [2, 2.4, 3, 1.4, 2]);
        double[] radii = [2, 2.4, 3, 1.4, 2];
        (Shape made, _) = Built(part, EdgeFillet.Along(rim, law));
        Contacts(made, 10, p =>
        {
            double off = Math.Sqrt((p.X - 20) * (p.X - 20) + (p.Y - 20) * (p.Y - 20)), turned = way * (Math.Atan2(p.Y - 20, p.X - 20) - first) / (2 * Math.PI);
            return off > 15 ? (double.NaN, 0) : (hole ? off - 8 : 8 - off, turned - Math.Floor(turned + 1e-9));
        }, t => radii.Select((r, i) => r * BSpline(i, 3, Math.Clamp(t, 0, 1))).Sum(), 1e-5, 35);
    }

    /// <summary>Along a chain of a line, an arc and a line: by the chain's whole length.</summary>
    [Theory]
    [InlineData("linear")]
    [InlineData("to nothing")]
    [InlineData("from nothing")]
    [InlineData("smooth")]
    [InlineData("spline")]
    public void The_radius_along_a_chain_round_a_bend_is_the_laws(string law)
    {
        Shape rounded = RoundedBox();
        (Shape made, _) = Built(rounded, EdgeFillet.Along(EdgeAt(rounded, new Point3D(7.5, 15, 10)), Law(law)));
        Contacts(made, 10, static p =>
        {
            if (p.X < 1e-6 || p.Y < 1e-6)
            {
                return (double.NaN, 0);
            }
            if (p.X <= 15 && p.Y > 10)
            {
                return (15 - p.Y, p.X / Bend);
            }
            if (p.X > 15 && p.Y > 10)
            {
                double x = p.X - 15, y = p.Y - 10;
                return (5 - Math.Sqrt(x * x + y * y), (15 + 5 * Math.Atan2(x, y)) / Bend);
            }
            return (20 - p.X, (15 + Arc + 10 - p.Y) / Bend);
        }, t => Said(law, t), 2e-5, 100);
    }

    /// <summary>A pocket or a hole that a law's round reaches is cut through it, as by a constant radius (decision 86101), and a post is refused.</summary>
    [Theory]
    [InlineData("hole", "linear")]
    [InlineData("hole", "smooth")]
    [InlineData("hole across the contact", "linear")]
    [InlineData("hole across the contact", "smooth")]
    [InlineData("pocket across the contact", "spline")]
    [InlineData("hole wider than the round", "linear")]
    public void A_hole_a_law_reaches_is_cut_through_its_round(string what, string law)
    {
        Shape box = Box(40, 30, 20);
        Shape tool = what switch
        {
            "hole" => Cylinder(0.4, 30, 20, 1, -5),
            "hole wider than the round" => Cylinder(3, 30, 20, 4, -5),
            "hole across the contact" => Cylinder(1, 30, 20, 2.2, -5),
            _ => Cylinder(1, 5, 20, 2.2, 15),
        };
        Shape part = box.Cut(tool).Value.Shape;
        double want = Volume(Built(box, EdgeFillet.Along(EdgeAt(box, new Point3D(20, 0, 20)), Law(law))).Shape.Cut(tool).Value.Shape);
        (Shape made, Result<ShapeWithHistory<Shape>> result) = Built(part, EdgeFillet.Along(EdgeAt(part, new Point3D(20, 0, 20)), Law(law)));
        Assert.Equal(want, Volume(made), 1e-5);
        Assert.Single(result.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured);
    }
}
