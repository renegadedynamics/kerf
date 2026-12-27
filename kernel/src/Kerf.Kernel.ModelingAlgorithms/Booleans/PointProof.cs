// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// A Boolean's result asked for at points: points are classified in the inputs and in the result, and the result must hold
/// just what the operation says (decision 86703). It shares nothing with the Boolean's own intersections, so it sees a
/// crossing lost by every Boolean of the same inputs, whose volumes agree with one another: a ball two fifths in a ring,
/// whose common came out the whole ball, and whose cut lost as much. It proves only what its points reach, so it says no
/// wherever they don't reach enough: each solid of one side and each of the other whose boxes meet have points of their own,
/// some of them in both solids and some in each without the other, and each two of their faces whose boxes meet have more.
/// </summary>
internal static class PointProof
{
    // The points asked about for two solids: the least, and the most while a part of the two is still met too seldom
    private const int Least = 512, Most = 4096;

    // How often the points must fall in both of two solids, and in each without the other
    private const int Hits = 16;

    // The share of two solids' points that the result may have on its boundary though the inputs haven't: its tolerance covers them,
    // and what it covers can be missing. Four balls joined to a bar with an edge of 0.166 lost a tenth of what one shares, 9% of the
    // points in its tolerance; results made right had 2% at most
    private const double Covered = 0.03;

    // The points asked about where two faces' boxes meet, and how many such pairs two solids may have
    private const int FacePoints = 128, FacePairs = 256;

    /// <summary>
    /// Whether the proof can speak of these inputs at all: solids only, as a sheet or a wire has no inside, and no two solids of
    /// one side whose boxes meet, whose volumes together are then the sum that the other Boolean's volume is compared with.
    /// </summary>
    internal static bool Covers(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools) =>
        SolidsOf(arguments) is { } first && SolidsOf(tools) is { } second && Apart(first) && Apart(second);

    /// <summary>
    /// Whether <paramref name="result"/> is proved to hold just what <paramref name="rule"/> of the inputs says, at every point
    /// asked. False where a point differs or can't be decided, or where the points don't reach enough of two solids to say.
    /// </summary>
    internal static bool Holds(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result) =>
        Holds(rule, arguments, tools, result, out _);

    // As above; tooThin says whether the points didn't reach a part of the inputs often enough, so that no other result of theirs
    // can be proved either
    internal static bool Holds(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, out bool tooThin)
    {
        tooThin = false;
        try
        {
            return HoldsAsked(rule, arguments, tools, result, out tooThin);
        }
        catch (Exception e) when (Engine.Foundation.Refusal.IsFailure(e))
        {
            return false;   // a result a point can't be classified in isn't proved
        }
    }

    private static bool HoldsAsked(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, out bool tooThin)
    {
        tooThin = false;
        if (SolidsOf(arguments) is not { } first || SolidsOf(tools) is not { } second || SolidsOf([result]) is not { } made)
        {
            return false;
        }
        var asked = new Asked(rule, Of(first), Of(second), Of(made));
        try
        {
            bool any = false;
            foreach (Classified one in asked.Arguments)
            {
                foreach (Classified other in asked.Tools)
                {
                    if (!one.Box.Intersects(other.Box))
                    {
                        continue;
                    }
                    any = true;
                    if (!asked.Of(one, other))
                    {
                        tooThin = asked.Short;
                        return false;
                    }
                }
            }
            return any;
        }
        finally
        {
            foreach (Classified solid in asked.Arguments.Concat(asked.Tools).Concat(asked.Result))
            {
                solid.Classifier.Destroy();
            }
        }
    }

    // How many points must say a result is wrong before it is refused for them, so that no one point misjudged does it
    private const int Against = 2;

    // The points asked for the boxes two solids share, and the most for a result's loose places: a bound on what asking costs,
    // whatever the inputs' faces and solids
    private const int InBoxes = 64, AtSpots = 2048;

    // The points for the loose places: enough that a part of the least volume that counts holds this many, and the fewest and the
    // most about one place. A tolerance barely loose hides little, and few points tell what they need to
    private const int OnLeast = 4, FewestAtSpots = 96, FewestInSpot = 16, MostInSpot = 2048;

    // How far from a loose place, of its tolerance, the points about it lie
    private const double Reach = 1.5;

    /// <summary>
    /// A place of a result where an edge's or a vertex's tolerance may hide a part: a point of it, the tolerance, how far from the
    /// inputs' faces a point must lie to say anything there, and the volume within the tolerance.
    /// </summary>
    internal readonly record struct Spot(Point3D Center, double Tolerance, double Slack, double Volume);

    /// <summary>
    /// The volume by which points say <paramref name="result"/> is wrong about its loose places, where it holds what the operation
    /// says it shouldn't or lacks what it should, clear of the inputs' faces (decisions 87403 and 87407): measured by the points'
    /// shares, so good to a factor of two or so, 0 where it is under <paramref name="least"/>, and no more than is needed to pass
    /// <paramref name="enough"/>. Infinity where <see cref="Against"/> points of the boxes its solids share, further than
    /// <paramref name="slack"/> from the inputs' faces, say so. 0 isn't a proof: the points may not reach what is wrong.
    /// </summary>
    internal static double WrongVolume(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, double slack, IReadOnlyList<Spot> spots,
                                       double least, double enough)
    {
        if (SolidsOf(arguments) is not { } first || SolidsOf(tools) is not { } second || SolidsOf([result]) is not { } made)
        {
            return 0;
        }
        var asked = new Asked(rule, Of(first), Of(second), Of(made));
        try
        {
            // A union's tools are asked about against each other too
            List<Classified> ones = rule == BooleanKind.Fuse ? [.. asked.Arguments, .. asked.Tools] : asked.Arguments;
            var pairs = new List<(Classified One, Classified Other)>();
            for (int i = 0; i < ones.Count; i++)
            {
                Classified one = ones[i];
                pairs.AddRange((rule == BooleanKind.Fuse ? ones.Skip(i + 1) : asked.Tools).Where(t => one.Box.Intersects(t.Box)).Select(t => (one, t)));
            }
            double about = WrongAbout(asked, spots, [.. first, .. second], [.. pairs.Select(static p => Shared(p.One.Box, p.Other.Box))], least, enough);
            if (about >= enough)
            {
                return about;
            }
            int against = 0, each = Math.Max(1, InBoxes / Math.Max(1, pairs.Count));
            foreach ((Classified one, Classified other) in pairs.Take(InBoxes))
            {
                for (int i = 1; i <= each; i++)
                {
                    if (asked.Wrong(At(i, one.Box, other.Box), slack) && ++against >= Against)
                    {
                        return double.PositiveInfinity;
                    }
                }
            }
            return about;
        }
        catch (Exception e) when (Engine.Foundation.Refusal.IsFailure(e))
        {
            return 0;
        }
        finally
        {
            foreach (Classified solid in asked.Arguments.Concat(asked.Tools).Concat(asked.Result))
            {
                solid.Classifier.Destroy();
            }
        }
    }

    // The box two boxes that meet share
    private static BoundingBox Shared(in BoundingBox a, in BoundingBox b) =>
        new(new(Math.Max(a.Minimum.X, b.Minimum.X), Math.Max(a.Minimum.Y, b.Minimum.Y), Math.Max(a.Minimum.Z, b.Minimum.Z)),
            new(Math.Min(a.Maximum.X, b.Maximum.X), Math.Min(a.Maximum.Y, b.Maximum.Y), Math.Min(a.Maximum.Z, b.Maximum.Z)));

    // The volume wrong about the loose places. Each place is asked at points of the box round it, of
    // what that shares with the boxes two solids share, where a crossing lost under a tolerance as large as the tool lies, and, where those
    // find nothing, of the thin layers under the part of each input's face that passes through it, where a thin part it hides lies.
    // A wrong point stands for its share of the volume asked; one in several places' boxes is the nearest's
    private static double WrongAbout(Asked asked, IReadOnlyList<Spot> spots, List<Solid> inputs, List<BoundingBox> crossings, double least, double enough)
    {
        var context = new Engine.Intersection.Tools.IntersectionContext();
        (Face Face, BoundingBox Box)[] faces = [.. inputs.SelectMany(static s => s.SubShapes<Face>()).Select(static f => (f, f.BoundsOrThrow(optimal: false)))];
        // What all the tolerances together could hide doesn't count
        if (spots.Sum(static s => s.Volume) < least)
        {
            return 0;
        }
        // Where there are more places than the points go round, every so many is asked, the loosest first, and stands for the rest
        double all = spots.Sum(BoxOf), total = Math.Clamp(OnLeast * all / least, FewestAtSpots, AtSpots), wrong = 0;
        int every = Math.Max(1, (int)Math.Ceiling(spots.Count * FewestInSpot / total)), against = 0, k = 0;
        List<Spot> chosen = [.. spots.Where((_, i) => i % every == 0)];
        double chosenVolume = chosen.Sum(BoxOf), scale = all / chosenVolume;
        foreach (Spot spot in chosen)
        {
            double reach = Reach * spot.Tolerance, volume = BoxOf(spot);
            int points = (int)Math.Clamp(total * volume / chosenVolume, FewestInSpot, MostInSpot) / 2;
            BoundingBox box = new BoundingBox(spot.Center, spot.Center).Enlarged(reach);
            double about = WrongIn(spot, box, points / 2);
            List<BoundingBox> through = [.. crossings.Where(c => c.Intersects(box)).Select(c => Shared(c, box))];
            about = Math.Max(about, through.Sum(shared => WrongIn(spot, shared, Math.Max(1, points / 2 / through.Count))));
            (Face Face, double U, double V)[] near = about > 0 ? [] : [.. Near(spot, box, reach)];
            int grid = Math.Clamp((int)Math.Sqrt(points / (4.0 * Math.Max(1, near.Length))), 1, Coarse);
            double[] depths = [Math.Max(2 * spot.Slack, spot.Tolerance / 32), Math.Max(4 * spot.Slack, spot.Tolerance / 8)];
            foreach ((Face face, double u, double v) in near)
            {
                foreach ((Point3D point, double depth) in Under(face, grid, depths, (u, v, reach)))
                {
                    if (IsNearest(spot, point) && asked.Wrong(point, spot.Slack))
                    {
                        against++;
                        about += depth * 4 * reach * reach / (grid * grid);
                    }
                }
            }
            wrong += scale * about;
            if (against >= Against && wrong >= enough)
            {
                return wrong;
            }
        }
        return against >= Against && wrong >= least ? wrong : 0;

        bool IsNearest(Spot spot, Point3D point)
        {
            double near = From(spot, point);
            return chosen.All(other => From(other, point) >= near);
        }

        static double From(Spot spot, Point3D point) =>
            Math.Max(Math.Abs(point.X - spot.Center.X), Math.Max(Math.Abs(point.Y - spot.Center.Y), Math.Abs(point.Z - spot.Center.Z))) / spot.Tolerance;

        double WrongIn(Spot spot, BoundingBox box, int points)
        {
            int hits = 0;
            for (int i = 1; i <= points; i++)
            {
                Point3D point = At(++k, box, box);
                hits += IsNearest(spot, point) && asked.Wrong(point, spot.Slack) ? 1 : 0;
            }
            against += hits;
            return hits * box.Size.X * box.Size.Y * box.Size.Z / points;
        }

        static double BoxOf(Spot spot) => Math.Pow(2 * Reach * spot.Tolerance, 3);

        IEnumerable<(Face, double, double)> Near(Spot spot, BoundingBox box, double reach)
        {
            foreach ((Face face, BoundingBox bounds) in faces)
            {
                if (!bounds.Intersects(box))
                {
                    continue;
                }
                var projection = context.ProjPS(face);
                projection.Perform(spot.Center);
                if (projection.IsDone && projection.NbPoints() > 0 && projection.LowerDistance() <= reach)
                {
                    projection.LowerDistanceParameters(out double u, out double v);
                    yield return (face, u, v);
                }
            }
        }
    }

    // The solids of shapes that are nothing else; null where one holds a sheet, a wire or a vertex of its own, or there are none
    private static List<Solid>? SolidsOf(IReadOnlyList<Shape> shapes)
    {
        var solids = new List<Solid>();
        return shapes.All(Add) && solids.Count > 0 ? solids : null;

        bool Add(Shape shape)
        {
            if (shape.IsDefault)
            {
                return false;
            }
            if (shape.Type == ShapeKind.Solid)
            {
                solids.AddRange(shape.SubShapes<Solid>());
                return true;
            }
            return shape.Type is ShapeKind.Compound or ShapeKind.CompositeSolid && shape.Children.All(Add);
        }
    }

    private static bool Apart(List<Solid> solids)
    {
        BoundingBox[] boxes = [.. solids.Select(static s => s.BoundsOrThrow(optimal: false))];
        for (int i = 0; i < boxes.Length; i++)
        {
            Cancellation.ThrowIfRequested();
            for (int j = i + 1; j < boxes.Length; j++)
            {
                if (boxes[i].Intersects(boxes[j]))
                {
                    return false;
                }
            }
        }
        return true;
    }

    // The points each way on a face, the finer grid only where the first reached a part too seldom, and how deep under it, of
    // the solid's size. The finer one is asked in steps of a prime, so that its first points are spread over the face
    private const int Coarse = 24, Fine = 53, Step = 1009;
    private static readonly double[] Depths = [1e-3, 1e-4, 1e-5];

    // The points at each depth on both sides of a grid on each of a solid's faces
    internal static IEnumerable<Point3D> Under(Shape solid, int grid, double[] depths) =>
        solid.SubShapes<Face>().Take(FacePairs).SelectMany(face => Under(face, grid, depths)).Select(static p => p.Point);

    // The same for one face, or for the part of it within a distance of a place on it, each with its depth
    private static IEnumerable<(Point3D Point, double Depth)> Under(Face face, int grid, double[] depths, (double U, double V, double Reach)? about = null)
    {
        var surface = new Engine.Topology.Adaptors.FaceSurfaceAdaptor(face, true);
        double u0 = surface.FirstUParameter(), u1 = surface.LastUParameter(), v0 = surface.FirstVParameter(), v1 = surface.LastVParameter();
        if (about is { } place)
        {
            surface.D1(place.U, place.V, out _, out Vector3D alongU, out Vector3D alongV);
            // Round a pole or a tip the whole of the range is near
            if (alongU.Magnitude > 0)
            {
                (u0, u1) = (Math.Max(u0, place.U - place.Reach / alongU.Magnitude), Math.Min(u1, place.U + place.Reach / alongU.Magnitude));
            }
            if (alongV.Magnitude > 0)
            {
                (v0, v1) = (Math.Max(v0, place.V - place.Reach / alongV.Magnitude), Math.Min(v1, place.V + place.Reach / alongV.Magnitude));
            }
        }
        if (!(double.Abs(u0) < 1e10 && double.Abs(u1) < 1e10 && double.Abs(v0) < 1e10 && double.Abs(v1) < 1e10 && u0 < u1 && v0 < v1))
        {
            yield break;
        }
        for (int n = 0; n < grid * grid; n++)
        {
            int k = (int)((long)n * Step % (grid * grid));
            surface.D1(u0 + (u1 - u0) * (k / grid + 0.5) / grid, v0 + (v1 - v0) * (k % grid + 0.5) / grid, out Point3D on, out Vector3D du, out Vector3D dv);
            Vector3D normal = du.Cross(dv);
            if (!(normal.Magnitude > 0))
            {
                continue;
            }
            foreach (double depth in depths)
            {
                yield return (on.Translated(normal * (depth / normal.Magnitude)), depth);
                yield return (on.Translated(normal * (-depth / normal.Magnitude)), depth);
            }
        }
    }

    // Last: the point asked about last and what was said of it, as it's asked about for its side and by itself
    private sealed record Classified(Solid Solid, BoundingBox Box, SolidClassifier Classifier)
    {
        public (Point3D Point, double Tolerance, Containment State)? Last { get; set; }
    }

    private static List<Classified> Of(List<Solid> solids) =>
        [.. solids.Select(static s => new Classified(s, s.BoundsOrThrow(optimal: false), new SolidClassifier(s)))];

    private sealed record Asked(BooleanKind Rule, List<Classified> Arguments, List<Classified> Tools, List<Classified> Result)
    {
        /// <summary>Whether the points didn't reach a part of two solids often enough, which no other result of the same inputs changes.</summary>
        public bool Short { get; private set; }

        // One solid of each side: points of the box they share until enough fall in each part of the two, then points of the box
        // each two of their faces share, where their crossing runs
        public bool Of(Classified one, Classified other)
        {
            _asked = _covered = 0;
            int both = 0, first = 0, second = 0;
            int i = 1;
            // One that none of the first points fell in gains little in the rest (a vase and a rod's 4,096 took 17 s), so it is
            // asked for under the faces first, and in the rest only at the points that fall in what is short
            for (; i <= Least || (i <= Most && Lowest() is > 0 and < Hits); i++)
            {
                if (!Counted(At(i, one.Box, other.Box), all: true))
                {
                    return false;
                }
            }
            bool few = Lowest() < Hits;
            // A part too thin for those to fall in often is asked for just inside each solid's own faces, where it lies (decision
            // 87401): a ball of 5 in a ring's tube of 5, all but 0.014 of its 524
            foreach (int grid in (ReadOnlySpan<int>)[Coarse, Fine])
            {
                if ((Math.Min(both, first) < Hits && !UnderFaces(one, other, grid, ref both, ref first))
                    || (Math.Min(both, second) < Hits && !UnderFaces(other, one, grid, ref both, ref second)))
                {
                    return false;
                }
            }
            for (; i <= Most && Lowest() < Hits; i++)
            {
                if (!Counted(At(i, one.Box, other.Box), all: false))
                {
                    return false;
                }
            }
            if (Lowest() < Hits)
            {
                Short = true;
                return false;
            }

            BoundingBox[] others = [.. other.Solid.SubShapes<Face>().Select(static f => f.BoundsOrThrow(optimal: false))];
            int pairs = 0;
            foreach (Face face in one.Solid.SubShapes<Face>())
            {
                BoundingBox box = face.BoundsOrThrow(optimal: false);
                foreach (BoundingBox near in others)
                {
                    if (!box.Intersects(near))
                    {
                        continue;
                    }
                    if (++pairs > FacePairs)
                    {
                        return false;
                    }
                    for (int n = 1; n <= FacePoints; n++)
                    {
                        if (!Right(At(n, box, near)))
                        {
                            return false;
                        }
                    }
                }
            }
            // Where the first points were ended early, the rest of them are among those the covered ones are a share of: the 512
            // alone, with those along the crossings, refused a right union of a square boss and an oval one's foot
            for (; few && i <= Most && _covered > Covered * _asked; i++)
            {
                if (!Counted(At(i, one.Box, other.Box), all: true))
                {
                    return false;
                }
            }
            return _covered <= Covered * _asked;

            int Lowest() => Math.Min(both, Math.Min(first, second));

            // Whether the result is right at a point, which is counted for the part it's in
            bool Counted(Point3D point, bool all)
            {
                bool inOne = StateOf(one, point) == Containment.In, inOther = StateOf(other, point) == Containment.In;
                if (!all && !(inOne && inOther ? both < Hits : inOne ? first < Hits : inOther && second < Hits))
                {
                    return true;
                }
                if (!Right(point))
                {
                    return false;
                }
                both += inOne && inOther ? 1 : 0;
                first += inOne && !inOther ? 1 : 0;
                second += inOther && !inOne ? 1 : 0;
                return true;
            }
        }

        // Whether a point is in two solids of a union's result, which then holds what they share twice: a cone and a ring left whole
        // through each other hold each point of their union, and say nothing by that
        private bool Twice(Point3D point) =>
            Rule == BooleanKind.Fuse && Result.Count > 1 && Result.Count(solid => StateOf(solid, point) == Containment.In) > 1;

        // Whether a point clear of the inputs' faces is in the result where it shouldn't be, or isn't where it should. The inputs
        // are asked first, as most points not clear cost no more
        public bool Wrong(in Point3D point, double slack)
        {
            Cancellation.ThrowIfRequested();
            Containment one = StateOf(Arguments, point, slack);
            if (one is not (Containment.In or Containment.Out))
            {
                return false;
            }
            Containment other = StateOf(Tools, point, slack);
            if (other is not (Containment.In or Containment.Out))
            {
                return false;
            }
            return StateOf(Result, point) switch
            {
                Containment.In => !Expected(one, other) || Twice(point),
                Containment.Out => Expected(one, other),
                _ => false,
            };
        }

        private bool Expected(Containment one, Containment other) => Rule switch
        {
            BooleanKind.Intersect => one == Containment.In && other == Containment.In,
            BooleanKind.Fuse => one == Containment.In || other == Containment.In,
            _ => one == Containment.In && other != Containment.In,
        };

        // Points just inside a solid under a grid on each of its faces, at each depth: how many are in the other too, and how many
        // aren't; false where the result is wrong at one
        private bool UnderFaces(Classified solid, Classified other, int grid, ref int both, ref int alone)
        {
            double size = solid.Box.Minimum.DistanceTo(solid.Box.Maximum);
            foreach (Point3D point in Under(solid.Solid, grid, [.. Depths.Select(d => d * size)]))
            {
                if (Math.Min(both, alone) >= Hits)
                {
                    return true;
                }
                // Only what is short is asked about: the result's own classifying costs the most
                if (StateOf(solid, point) != Containment.In)
                {
                    continue;
                }
                Containment there = StateOf(other, point);
                if (!(there == Containment.In && both < Hits) && !(there == Containment.Out && alone < Hits))
                {
                    continue;
                }
                // One the result's tolerance covers reaches nothing, and isn't counted among those covered: these lie by the boundary
                (int askedBefore, int coveredBefore) = (_asked, _covered);
                bool right = Right(point), covers = _covered > coveredBefore;
                (_asked, _covered) = (askedBefore, coveredBefore);
                if (!right)
                {
                    return false;
                }
                if (covers)
                {
                    continue;
                }
                both += there == Containment.In ? 1 : 0;
                alone += there == Containment.Out ? 1 : 0;
            }
            return true;
        }

        // For the two solids being asked about
        private int _asked, _covered;

        // Whether the result has the point just where the operation says; a point on a boundary says nothing, and is counted
        private bool Right(in Point3D point)
        {
            Cancellation.ThrowIfRequested();
            Containment one = StateOf(Arguments, point), other = StateOf(Tools, point);
            if (one == Containment.Unknown || other == Containment.Unknown)
            {
                return false;
            }
            if (one == Containment.On || other == Containment.On)
            {
                return true;
            }
            bool expected = Expected(one, other);
            _asked++;
            switch (StateOf(Result, point))
            {
                case Containment.On:
                    _covered++;
                    return true;
                case Containment.In:
                    return expected && !Twice(point);
                case Containment.Out:
                    return !expected;
                default:
                    return false;
            }
        }
    }

    // The i-th of a fixed spread of points in the box two boxes share: Halton's sequence, i's digits in 2, 3 and 5 turned about
    // the point
    private static Point3D At(int i, in BoundingBox a, in BoundingBox b)
    {
        return new Point3D(Between(a.Minimum.X, b.Minimum.X, a.Maximum.X, b.Maximum.X, 2), Between(a.Minimum.Y, b.Minimum.Y, a.Maximum.Y, b.Maximum.Y, 3),
                           Between(a.Minimum.Z, b.Minimum.Z, a.Maximum.Z, b.Maximum.Z, 5));

        double Between(double low, double otherLow, double high, double otherHigh, int numeral)
        {
            low = Math.Max(low, otherLow);
            high = Math.Min(high, otherHigh);
            double at = 0, part = 1;
            for (int left = i; left > 0; left /= numeral)
            {
                part /= numeral;
                at += part * (left % numeral);
            }
            return low + (high - low) * at;
        }
    }

    // In where one of the solids holds the point; otherwise unknown where one can't say, and on where one has it on its boundary
    private static Containment StateOf(List<Classified> solids, in Point3D point, double tolerance = Tolerances.Linear)
    {
        Containment state = Containment.Out;
        foreach (Classified solid in solids)
        {
            Containment here = StateOf(solid, point, tolerance);
            if (here == Containment.In)
            {
                return here;
            }
            if (here == Containment.Unknown || (here == Containment.On && state == Containment.Out))
            {
                state = here;
            }
        }
        return state;
    }

    private static Containment StateOf(Classified solid, in Point3D point, double tolerance = Tolerances.Linear)
    {
        if (!solid.Box.Contains(point))
        {
            return Containment.Out;
        }
        if (solid.Last is { } last && last.Point == point && last.Tolerance == tolerance)
        {
            return last.State;
        }
        solid.Classifier.Perform(point, tolerance);
        Containment state = solid.Classifier.StateOrUnknown();
        solid.Last = (point, tolerance, state);
        return state;
    }
}
