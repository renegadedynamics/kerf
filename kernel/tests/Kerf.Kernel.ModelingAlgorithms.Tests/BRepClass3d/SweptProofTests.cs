// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// Decision 78002: a line's crossings with a face on a surface of revolution or extrusion, found along its swept curve
/// (<see cref="SweptProof"/>). Judged without the kernel's intersectors: the side of a point is read from a polygon of the
/// closed curve, round the axis or along the sweep.
/// </summary>
public class SweptProofTests
{
    // A face on the surface whose pcurves are the rectangle [u0, u1] x [v0, v1]
    private static Face Rect(Surface s, double u0, double u1, double v0, double v1)
    {
        var w = new MakeWire();
        (Point2D a, Point2D b)[] sides = [(new(u0, v0), new(u1, v0)), (new(u1, v0), new(u1, v1)), (new(u1, v1), new(u0, v1)), (new(u0, v1), new(u0, v0))];
        foreach (var (a, b) in sides)
        {
            var d = new Vector2D(a, b);
            w.Add(new MakeEdge(new LineCurve2D(a, new Direction2D(d.X, d.Y)), s, 0.0, d.Magnitude).InternalEdge());
        }

        Face f = new MakeFace(s, w.InternalWire()).InternalFace();
        Kerf.Engine.Construction.Library.BrepLibrary.BuildCurves3d(f);
        return f;
    }

    // A closed curve in the plane y = 0 round (5, 0, 0): a circle, an ellipse, or a periodic B-spline
    private static Curve3D Profile(string kind)
    {
        var frame = new Frame3D(new Point3D(5, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0));
        switch (kind)
        {
            case "circle":
                return new CircleCurve3D(frame, 2);
            case "ellipse":
                return new EllipseCurve3D(frame, 3, 1);
            default:
                var poles = new Point3D[8];
                for (int i = 0; i < 8; i++)
                {
                    double a = i * Math.PI / 4, r = i % 2 == 0 ? 3.2 : 1.4;
                    poles[i] = new Point3D(5 + (r * Math.Cos(a)), 0, r * Math.Sin(a));
                }

                return new BSplineCurve3D(poles, [0, 1, 2, 3, 4, 5, 6, 7, 8], [1, 1, 1, 1, 1, 1, 1, 1, 1], 3, true);
        }
    }

    private static (double X, double Z)[] Polygon(Curve3D curve)
    {
        const int n = 20000;
        var polygon = new (double, double)[n];
        for (int i = 0; i < n; i++)
        {
            Point3D p = curve.Value(curve.FirstParameter + ((curve.LastParameter - curve.FirstParameter) * i / n));
            polygon[i] = (p.X, p.Z);
        }

        return polygon;
    }

    private static bool Inside((double X, double Z)[] polygon, double x, double z)
    {
        bool inside = false;
        for (int i = 0, j = polygon.Length - 1; i < polygon.Length; j = i++)
        {
            if ((polygon[i].Z > z) != (polygon[j].Z > z)
                && x < ((polygon[j].X - polygon[i].X) * (z - polygon[i].Z) / (polygon[j].Z - polygon[i].Z)) + polygon[i].X)
            {
                inside = !inside;
            }
        }

        return inside;
    }

    [Theory]
    [InlineData("circle", true)]
    [InlineData("ellipse", true)]
    [InlineData("spline", true)]
    [InlineData("circle", false)]
    [InlineData("ellipse", false)]
    [InlineData("spline", false)]
    public void Random_lines_cross_where_the_profile_says(string kind, bool revolved)
    {
        Curve3D profile = Profile(kind);
        (double X, double Z)[] polygon = Polygon(profile);
        double first = profile.FirstParameter, last = profile.LastParameter;
        Surface surface = revolved ? new RevolutionSurface(profile, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)))
            : new ExtrusionSurface(profile, new Direction3D(0, 1, 0));
        Face face = revolved ? Rect(surface, 0, 2 * Math.PI, first, last) : Rect(surface, first, last, -50, 50);
        Placement placement = Placement.At(new Point3D(3, -2, 7));
        Shape moved = ((Shape)face).Moved(placement);
        SweptProof proof = Assert.IsType<SweptProof>(SweptProof.Of(ShapeCastsFace(moved)));

        bool In(in Point3D p) => revolved ? Inside(polygon, Math.Sqrt((p.X * p.X) + (p.Y * p.Y)), p.Z) : Inside(polygon, p.X, p.Z);
        var random = new Random(78002);
        int settled = 0, crossings = 0;
        const int lines = 60;
        for (int i = 0; i < lines; i++)
        {
            // every fourth line square to the axis or the sweep, every fourth along x or nearly
            double Away() => (random.NextDouble() * 16) - 8;
            var from = new Point3D(Away(), Away(), (random.NextDouble() * 6) - 3);
            var along = new Vector3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, i % 4 == 0 ? 0 : i % 4 == 1 ? 1e-4 : random.NextDouble() - 0.5);
            var direction = new Direction3D(along.X, along.Y, along.Z);
            var line = new Line3D(from.Transformed(placement.Transform), direction);
            var found = new List<RayProof.Crossing>();
            if (proof.Crossings(line, -20, 20, found) is not RayProof.Outcome.Proved)
            {
                continue;
            }

            settled++;
            crossings += found.Count;
            Point3D At(double w) => from.Translated(new Vector3D(direction) * w);
            found.Sort((a, b) => a.W.CompareTo(b.W));
            foreach (RayProof.Crossing crossing in found)
            {
                Assert.True(surface.Value(crossing.U, crossing.V).DistanceTo(At(crossing.W)) < 1e-9, $"line {i} at {crossing.W}: off the surface");
            }

            // between one crossing and the next nothing changes, and across each the side does
            // (a line along an extrusion may start inside)
            bool startsInside = In(At(-20));
            double[] ends = [-20, .. found.Select(c => c.W), 20];
            for (int k = 0; k + 1 < ends.Length; k++)
            {
                double low = ends[k], high = ends[k + 1];
                if (high - low < 1e-4)
                {
                    continue;
                }

                bool inside = In(At((low + high) / 2));
                Assert.Equal((k % 2 == 1) != startsInside, inside);
                for (int q = 1; q < 40; q++)
                {
                    double w = low + ((high - low) * q / 40);
                    Assert.True(w - low < 1e-4 || high - w < 1e-4 || In(At(w)) == inside, $"line {i}: a crossing missed between {low} and {high}");
                }
            }
        }

        Assert.True(settled >= lines - 3, $"only {settled} of {lines} lines settled");
        Assert.True(crossings > lines / 2, $"{crossings} crossings");
    }

    // Decision 198101: the offset of either, inward and outward, judged by a polygon of the profile moved along its normal
    [Theory]
    [InlineData("circle", true, 0.5)]
    [InlineData("circle", true, -0.4)]
    [InlineData("ellipse", true, 0.5)]
    [InlineData("ellipse", true, -0.2)]
    [InlineData("spline", true, 0.5)]
    [InlineData("spline", true, -0.1)]
    [InlineData("circle", false, 0.5)]
    [InlineData("ellipse", false, -0.2)]
    [InlineData("spline", false, 0.5)]
    [InlineData("spline", false, -0.1)]
    public void Random_lines_cross_an_offset_where_the_moved_profile_says(string kind, bool revolved, double offset)
    {
        Curve3D profile = Profile(kind);
        double first = profile.FirstParameter, last = profile.LastParameter;
        Surface swept = revolved ? new RevolutionSurface(profile, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)))
            : new ExtrusionSurface(profile, new Direction3D(0, 1, 0));
        var surface = new OffsetSurface(swept, offset);
        const int n = 20000;
        var polygon = new (double X, double Z)[n];
        for (int i = 0; i < n; i++)
        {
            double t = first + ((last - first) * i / n);
            Point3D p = revolved ? surface.Value(0, t) : surface.Value(t, 0);
            polygon[i] = (p.X, p.Z);
        }

        Placement placement = Placement.At(new Point3D(3, -2, 7));
        Face face = revolved ? Rect(surface, 0, 2 * Math.PI, first, last) : Rect(surface, first, last, -50, 50);
        SweptProof proof = Assert.IsType<SweptProof>(SweptProof.Of(ShapeCastsFace(((Shape)face).Moved(placement))));
        bool In(in Point3D p) => revolved ? Inside(polygon, Math.Sqrt((p.X * p.X) + (p.Y * p.Y)), p.Z) : Inside(polygon, p.X, p.Z);
        var random = new Random(98101);
        int settled = 0, crossings = 0;
        const int lines = 80;
        for (int i = 0; i < lines; i++)
        {
            double Away() => (random.NextDouble() * 16) - 8;
            var from = new Point3D(Away(), Away(), (random.NextDouble() * 6) - 3);
            var direction = new Direction3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, i % 4 == 0 ? 0 : i % 4 == 1 ? 1e-4 : random.NextDouble() - 0.5);
            var found = new List<RayProof.Crossing>();
            if (proof.Crossings(new Line3D(from.Transformed(placement.Transform), direction), -20, 20, found) is not RayProof.Outcome.Proved)
            {
                continue;
            }

            settled++;
            crossings += found.Count;
            Point3D At(double w) => from.Translated(new Vector3D(direction) * w);
            found.Sort((a, b) => a.W.CompareTo(b.W));
            Assert.All(found, c => Assert.True(surface.Value(c.U, c.V).DistanceTo(At(c.W)) < 1e-9, $"line {i} at {c.W}: off the surface"));
            double[] ends = [-20, .. found.Select(c => c.W), 20];
            bool startsInside = In(At(-20));
            for (int k = 0; k + 1 < ends.Length; k++)
            {
                (double low, double high) = (ends[k], ends[k + 1]);
                for (int q = 1; q < 40; q++)
                {
                    double w = low + ((high - low) * q / 40);
                    Assert.True(w - low < 1e-4 || high - w < 1e-4 || In(At(w)) == ((k % 2 == 1) != startsInside), $"line {i}: a crossing missed between {low} and {high}");
                }
            }
        }

        Assert.True(settled >= lines - 4, $"only {settled} of {lines} lines settled");
        Assert.True(crossings > lines / 2, $"{crossings} crossings");
    }

    // Lines that dip under a ring by 0.1 to 1e-5 and come out again near by, and lines square to the axis but for a tilt of
    // 1e-15 to 1e-3: judged by the ring's own formula, dense round the dip. A dip too shallow for doubles may be unproved, but
    // no crossing is missed unsaid, whatever the line
    [Theory]
    [InlineData(2.0, 2.0, true)]
    [InlineData(3.0, 1.0, true)]
    [InlineData(2.0, 2.0, false)]
    [InlineData(3.0, 1.0, false)]
    public void No_crossing_is_missed_unsaid_by_a_grazing_or_nearly_square_line(double a, double b, bool grazing)
    {
        Curve3D profile = a == b ? Profile("circle") : Profile("ellipse");
        Face face = Rect(new RevolutionSurface(profile, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 0, 2 * Math.PI, 0, 2 * Math.PI);
        SweptProof proof = Assert.IsType<SweptProof>(SweptProof.Of(face));
        var random = new Random(78005);
        int settled = 0, pairs = 0;
        const int lines = 3000;
        for (int i = 0; i < lines; i++)
        {
            double turn = random.NextDouble() * 2 * Math.PI, t = random.NextDouble() * 2 * Math.PI;
            double r = 5 + (a * Math.Cos(t)), z = b * Math.Sin(t);
            var p = new Point3D(r * Math.Cos(turn), r * Math.Sin(turn), z);
            Vector3D normal = new Vector3D(b * Math.Cos(t) * Math.Cos(turn), b * Math.Cos(t) * Math.Sin(turn), a * Math.Sin(t)).Normalized();
            Vector3D along;
            if (grazing)
            {
                var side = new Vector3D(-Math.Sin(turn), Math.Cos(turn), 0);
                double way = random.NextDouble() * 2 * Math.PI;
                along = (side * Math.Cos(way)) + (normal.Cross(side) * Math.Sin(way));
                p += normal * -Math.Pow(10, -1 - (4 * random.NextDouble()));
            }
            else
            {
                double way = random.NextDouble() * 2 * Math.PI;
                along = new Vector3D(Math.Cos(way), Math.Sin(way), Math.Pow(10, -15 + (12 * random.NextDouble())));
            }

            var line = new Line3D(p.Translated(along.Normalized() * -9), new Direction3D(along));
            var found = new List<RayProof.Crossing>();
            if (proof.Crossings(line, 0, 18, found) is not RayProof.Outcome.Proved)
            {
                continue;
            }

            settled++;
            double Off(double w)
            {
                Vector3D q = new(line.Origin.X + (w * line.Direction.X), line.Origin.Y + (w * line.Direction.Y), line.Origin.Z + (w * line.Direction.Z));
                double across = (Math.Sqrt((q.X * q.X) + (q.Y * q.Y)) - 5) / a, up = q.Z / b;
                return (across * across) + (up * up) - 1;
            }

            // where the formula changes sign, but where that is less than its rounding
            int changes = 0, last = Math.Sign(Off(0));
            for (int k = 1; k <= 4000; k++)
            {
                double s = -1 + (2.0 * k / 4000), off = Off(9 + (9 * s * s * s * s * s));
                if (Math.Abs(off) > 1e-13 && Math.Sign(off) != last)
                {
                    (changes, last) = (changes + 1, Math.Sign(off));
                }
            }

            Assert.True(found.Count >= changes, $"line {i}, {along} from {line.Origin}: {found.Count} of {changes} crossings");
            pairs += changes >= 2 ? 1 : 0;
        }

        Assert.True(settled > lines * 0.8, $"{settled} of {lines} settled");
        Assert.True(pairs > lines / 4, $"{pairs} pairs");
    }

    // On a line square to the axis the height gives the curve's parameter in a step or two, while the line's own still moves:
    // settled by the first alone, the crossing was put off a face that is part of a turn, and dropped (decision 78005).
    // Judged by the profiles' formulas, whose sign changes along the line are the crossings
    [Theory]
    [InlineData("circle")]
    [InlineData("ellipse")]
    [InlineData("parabola")]
    [InlineData("bezier")]
    public void No_crossing_of_a_part_turn_is_missed_unsaid_by_a_line_square_to_the_axis_or_nearly(string kind)
    {
        (Curve3D profile, double from, double to, double half, Func<double, double, double> off) = kind switch
        {
            "circle" => (Profile("circle"), -Math.PI / 2, Math.PI / 2, 2.0, (Func<double, double, double>)((r, z) => (((r - 5) * (r - 5)) + (z * z)) - 4)),
            "ellipse" => (Profile("ellipse"), -Math.PI / 2, Math.PI / 2, 1.0, (r, z) => ((r - 5) * (r - 5) / 9) + (z * z) - 1),
            // r = 5 + z²/4 for |z| < 3
            "parabola" => (new ParabolaCurve3D(new Frame3D(new Point3D(5, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 1), -3, 3, 3.0, (r, z) => r - 5 - (z * z / 4)),
            // z = -1.2 + 2.4 t, r = 5 + 12 t (1 - t)
            _ => (new BezierCurve3D([new Point3D(5, 0, -1.2), new Point3D(9, 0, -0.4), new Point3D(9, 0, 0.4), new Point3D(5, 0, 1.2)]), 0, 1, 1.2,
                (r, z) => r - 5 - (3 * (1 - (z * z / 1.44)))),
        };
        var surface = new RevolutionSurface(profile, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
        var random = new Random(780053);
        int asked = 0, settled = 0, crossings = 0;
        foreach (double turn in (double[])[0.3, Math.PI / 2, 4])
        {
            SweptProof proof = Assert.IsType<SweptProof>(SweptProof.Of(Rect(surface, 0, turn, from, to)));
            foreach (double tilt in (double[])[0, 1e-14, 1e-10, 1e-6, 1e-3])
            {
                for (int i = 0; i < 1200; i++)
                {
                    double height = i % 2 == 0 ? 0 : half * ((1.6 * random.NextDouble()) - 0.8), way = 2 * Math.PI * random.NextDouble();
                    var start = new Point3D((20 * random.NextDouble()) - 10, (20 * random.NextDouble()) - 10, height);
                    // every third as the classifier asks, from just behind the point; to 25, or far past the face
                    double low = i % 3 == 0 ? -0.3 : -25, high = i % 5 == 0 ? 1000 : 25;
                    var line = new Line3D(start, new Direction3D(Math.Cos(way), Math.Sin(way), tilt));
                    var found = new List<RayProof.Crossing>();
                    asked++;
                    if (proof.Crossings(line, low, high, found) is not RayProof.Outcome.Proved)
                    {
                        continue;
                    }

                    settled++;
                    Point3D At(double w) => start.Translated(new Vector3D(line.Direction) * w);
                    double Off(double w)
                    {
                        Point3D p = At(w);
                        return off(Math.Sqrt((p.X * p.X) + (p.Y * p.Y)), p.Z);
                    }

                    double before = low, sign = Off(low);
                    for (int k = 1; k <= 300; k++)
                    {
                        double after = low + ((25 - low) * k / 300), next = Off(after);
                        if (sign > 0 != next > 0)
                        {
                            (double a, double b) = (before, after);
                            for (int h = 0; h < 60; h++)
                            {
                                double m = (a + b) / 2;
                                (a, b) = Off(m) > 0 == sign > 0 ? (m, b) : (a, m);
                            }

                            Point3D p = At(a);
                            double u = Math.Atan2(p.Y, p.X), angle = u < 0 ? u + (2 * Math.PI) : u;
                            // the circle's and the ellipse's face is the half away from the axis
                            bool on = angle > 1e-4 && angle < turn - 1e-4 && Math.Abs(p.Z) < 0.999 * half && (kind is "parabola" or "bezier" || Math.Sqrt((p.X * p.X) + (p.Y * p.Y)) > 5.001);
                            if (on)
                            {
                                crossings++;
                                Assert.True(found.Exists(c => Math.Abs(c.W - a) < 1e-6), $"{kind}, turn {turn}, from {start} along {line.Direction} in [{low}, {high}]: missed at {a}, found {string.Join(", ", found.Select(c => c.W))}");
                            }
                        }

                        (before, sign) = (after, next);
                    }
                }
            }
        }

        Assert.True(settled > 0.99 * asked, $"{settled} of {asked} settled");
        Assert.True(crossings > asked / 10, $"{crossings} crossings");
    }

    // Under a mirrored placement the crossings are where the mirrored line has them, on the placed surface, and each goes the
    // way the placed surface's own normal says, as the kernel's intersectors read it (decision 3659)
    [Theory]
    [InlineData("ellipse", true)]
    [InlineData("spline", true)]
    [InlineData("ellipse", false)]
    [InlineData("spline", false)]
    public void A_mirrored_face_is_crossed_where_and_as_its_placed_surface_is(string kind, bool revolved)
    {
        Curve3D profile = Profile(kind);
        double first = profile.FirstParameter, last = profile.LastParameter, middle = (first + last) / 2;
        Surface surface = revolved ? new RevolutionSurface(profile, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)))
            : new ExtrusionSurface(profile, new Direction3D(0.1, 1, 0.2));
        Face face = revolved ? Rect(surface, 0, 2.5, first, last) : Rect(surface, first, middle, -4, 4);
        SweptProof plain = Assert.IsType<SweptProof>(SweptProof.Of(face));
        var mirror = new Placement(Transform3D.Mirror(new Frame3D(new Point3D(3, -2, 7), new Direction3D(1, 2, -3), new Direction3D(3, 0, 1))));
        Shape placed = ((Shape)face).MovedAsPlacement(mirror), made = ((Shape)face).Moved(mirror);
        Assert.True(placed.Placement.Transform.IsNegative);
        Assert.False(made.Placement.Transform.IsNegative);
        int crossings = 0;
        foreach (Shape mirrored in (Shape[])[placed, placed.Reversed(), made, made.Reversed()])
        {
            Face at = ShapeCastsFace(mirrored);
            SweptProof proof = Assert.IsType<SweptProof>(SweptProof.Of(at));
            var adaptor = new Kerf.Engine.Topology.Adaptors.FaceSurfaceAdaptor(at, false);
            var random = new Random(780054);
            for (int i = 0; i < 400; i++)
            {
                double Away() => (random.NextDouble() * 16) - 8;
                var line = new Line3D(new Point3D(Away(), Away(), Away() / 3), new Direction3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, i % 4 == 0 ? 0 : random.NextDouble() - 0.5));
                var image = new Line3D(line.Origin.Transformed(mirror.Transform), new Direction3D(new Vector3D(line.Direction).Transformed(mirror.Transform)));
                List<RayProof.Crossing> was = [], found = [];
                Assert.Equal(plain.Crossings(line, -20, 20, was), proof.Crossings(image, -20, 20, found));
                Assert.Equal(was.Select(c => c.W).Order(), found.Select(c => c.W).Order(), (a, b) => Math.Abs(a - b) < 1e-9);
                foreach (RayProof.Crossing crossing in found)
                {
                    crossings++;
                    adaptor.D1(crossing.U, crossing.V, out Point3D p, out Vector3D su, out Vector3D sv);
                    Assert.True(p.DistanceTo(image.Origin.Translated(new Vector3D(image.Direction) * crossing.W)) < 1e-9);
                    bool along = su.Cross(sv).Dot(new Vector3D(image.Direction)) > 0;
                    Assert.Equal(along != (mirrored.Orientation == Orientation.Reversed), crossing.Leaving);
                }
            }
        }

        Assert.True(crossings > 400, $"{crossings}");
    }

    // A loft that tapers and turns on its way up is no sweep of one curve, nor is a non-uniformly scaled one:
    // declined, and never proved by the wrong surface
    [Fact]
    public void Tapered_and_twisted_sweeps_are_declined()
    {
        foreach ((double scale, double turn) in ((double, double)[])[(0.5, 0), (1, 0.6), (0.7, 0.4)])
        {
            Shape loft = MissedCrossingTests.Loft(scale, turn, ruled: true, out _);
            Assert.Contains(loft.AllFaces(), f => f.TryGetSurface(out Surface? s) && s is not PlaneSurface);
            Assert.All(loft.AllFaces(), f => Assert.Null(SweptProof.Of(f)));
        }

        var wall = new ExtrusionSurface(Profile("spline"), new Direction3D(0, 1, 0));
        Assert.NotNull(SweptProof.Of(Rect(wall, 0, 4, 0, 4)));
        // the offset of a revolution whose curve is out of the axis's plane is no profile turned
        var tilted = new RevolutionSurface(new CircleCurve3D(new Frame3D(new Point3D(5, 0, 0), new Direction3D(0, -1, 0.3), new Direction3D(1, 0, 0)), 2), new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
        Assert.NotNull(SweptProof.Of(Rect(tilted, 0, 3, 0, 4)));
        Assert.Null(SweptProof.Of(Rect(new OffsetSurface(tilted, 0.1), 0, 3, 0, 4)));
    }

    // The classifier proves a line out to the crossing that decides, found by the face's intersector, so the stretch ends
    // a rounding from the proof's own crossing: 1e-11 or so at 10,000 from the origin
    [Theory]
    [InlineData("ellipse", true)]
    [InlineData("spline", true)]
    [InlineData("ellipse", false)]
    [InlineData("spline", false)]
    public void A_stretch_that_ends_at_a_crossing_far_from_the_origin_is_settled(string kind, bool revolved)
    {
        Curve3D profile = Profile(kind);
        double first = profile.FirstParameter, last = profile.LastParameter;
        Face face = revolved ? Rect(new RevolutionSurface(profile, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 0, 2 * Math.PI, first, last)
            : Rect(new ExtrusionSurface(profile, new Direction3D(0, 1, 0)), first, last, -50, 50);
        var centre = new Vector3D(10000, -7000, 3000);
        Placement placement = Placement.FromFrame(new Frame3D(new Point3D(10000, -7000, 3000), new Direction3D(1, 2, 3), new Direction3D(3, 0, -1)));
        SweptProof proof = Assert.IsType<SweptProof>(SweptProof.Of(ShapeCastsFace(((Shape)face).Moved(placement))));
        var random = new Random(780052);
        int asked = 0, unsettled = 0;
        for (int i = 0; i < 1500; i++)
        {
            double Away() => (random.NextDouble() * 8) - 4;
            var from = new Point3D(Away(), Away(), Away());
            var line = new Line3D(from.Translated(centre), new Direction3D(random.NextDouble() - 0.5, random.NextDouble() - 0.5, random.NextDouble() - 0.5));
            var found = new List<RayProof.Crossing>();
            if (proof.Crossings(line, 0, 20, found) is not RayProof.Outcome.Proved)
            {
                continue;
            }

            foreach (RayProof.Crossing crossing in found.ToArray())
            {
                asked++;
                // from 0.01 before it, to where another intersector would put it
                var near = new Line3D(line.Origin.Translated(new Vector3D(line.Direction) * (crossing.W - 0.01)), line.Direction);
                unsettled += proof.Crossings(near, -1e-4, 0.01 - (1e-11 * random.NextDouble()), []) is RayProof.Outcome.Proved ? 0 : 1;
            }
        }

        Assert.True(asked > 200, $"{asked}");
        Assert.True(unsettled < asked / 50, $"{unsettled} of {asked} unsettled");
    }

    private static Face ShapeCastsFace(Shape shape) => shape.AllFaces().Single();

    [Fact]
    public void Both_walls_of_a_bore_a_ten_thousandth_in_radius_are_found()
    {
        // bug32424's fault: the polyhedron's intersector found the far wall and not the near one
        var bore = new CircleCurve3D(new Frame3D(new Point3D(5, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 1e-4);
        Face face = Rect(new RevolutionSurface(bore, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))), 0, 2 * Math.PI, 0, 2 * Math.PI);
        SweptProof proof = Assert.IsType<SweptProof>(SweptProof.Of(face));
        var found = new List<RayProof.Crossing>();
        Assert.Equal(RayProof.Outcome.Proved, proof.Crossings(new Line3D(new Point3D(5.00002, 0, -1), new Direction3D(0, 0, 1)), 0, 3, found));
        double half = Math.Sqrt(1e-8 - 4e-10);
        Assert.Equal([1 - half, 1 + half], found.Select(c => c.W).Order(), (a, b) => Math.Abs(a - b) < 1e-10);
        Assert.NotEqual(found[0].Leaving, found[1].Leaving);
    }

    [Fact]
    public void A_line_that_touches_or_lies_in_the_surface_is_not_settled()
    {
        var axis = new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
        Face torus = Rect(new RevolutionSurface(Profile("circle"), axis), 0, 2 * Math.PI, 0, 2 * Math.PI);
        SweptProof proof = Assert.IsType<SweptProof>(SweptProof.Of(torus));
        // along y at the torus's outer equator, and along x over its top
        Assert.Equal(RayProof.Outcome.Unproved, proof.Crossings(new Line3D(new Point3D(7, -9, 0), new Direction3D(0, 1, 0)), 0, 20, []));
        Assert.Equal(RayProof.Outcome.Unproved, proof.Crossings(new Line3D(new Point3D(-9, 0, 2), new Direction3D(1, 0, 0)), 0, 20, []));
        // clear of the touch, or short of it
        Assert.Equal(RayProof.Outcome.Proved, proof.Crossings(new Line3D(new Point3D(7, -9, 0), new Direction3D(0, 1, 0)), 0, 5, []));
        Assert.Equal(RayProof.Outcome.Proved, proof.Crossings(new Line3D(new Point3D(7.001, -9, 0), new Direction3D(0, 1, 0)), 0, 20, []));

        // a line along an extrusion, in it and clear of it
        Face wall = Rect(new ExtrusionSurface(Profile("circle"), new Direction3D(0, 1, 0)), 0, 2 * Math.PI, 0, 4);
        SweptProof along = Assert.IsType<SweptProof>(SweptProof.Of(wall));
        Assert.Equal(RayProof.Outcome.Unproved, along.Crossings(new Line3D(new Point3D(7, -9, 0), new Direction3D(0, 1, 0)), 0, 20, []));
        var found = new List<RayProof.Crossing>();
        Assert.Equal(RayProof.Outcome.Proved, along.Crossings(new Line3D(new Point3D(5, -9, 0), new Direction3D(0, 1, 0)), 0, 20, found));
        Assert.Empty(found);
    }
}
