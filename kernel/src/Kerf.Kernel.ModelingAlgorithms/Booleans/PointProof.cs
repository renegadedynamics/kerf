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

    /// <summary>
    /// Whether points say <paramref name="result"/> is wrong: <see cref="Against"/> or more that lie further than
    /// <paramref name="slack"/> from the inputs' faces, where the result holds what the operation says it shouldn't or lacks what it
    /// should (decision 87403). Not the opposite of being proved: a result neither proved nor contradicted stands.
    /// </summary>
    internal static bool Contradicted(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, double slack)
    {
        if (SolidsOf(arguments) is not { } first || SolidsOf(tools) is not { } second || SolidsOf([result]) is not { } made)
        {
            return false;
        }
        var asked = new Asked(rule, Of(first), Of(second), Of(made));
        try
        {
            int against = 0;
            // A union's tools are asked about against each other too
            List<Classified> ones = rule == BooleanKind.Fuse ? [.. asked.Arguments, .. asked.Tools] : asked.Arguments;
            for (int i = 0; i < ones.Count; i++)
            {
                Classified one = ones[i];
                foreach (Classified other in (rule == BooleanKind.Fuse ? ones.Skip(i + 1) : asked.Tools).Where(t => one.Box.Intersects(t.Box)))
                {
                    foreach (Point3D point in Enumerable.Range(1, Most).Select(k => At(k, one.Box, other.Box))
                                 .Concat(Under(one.Solid, Coarse, [2 * slack, 8 * slack])).Concat(Under(other.Solid, Coarse, [2 * slack, 8 * slack])))
                    {
                        if (asked.Wrong(point, slack) && ++against >= Against)
                        {
                            return true;
                        }
                    }
                }
            }
            return false;
        }
        catch (Exception e) when (Engine.Foundation.Refusal.IsFailure(e))
        {
            return false;
        }
        finally
        {
            foreach (Classified solid in asked.Arguments.Concat(asked.Tools).Concat(asked.Result))
            {
                solid.Classifier.Destroy();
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
    internal static IEnumerable<Point3D> Under(Shape solid, int grid, double[] depths)
    {
        foreach (Face face in solid.SubShapes<Face>().Take(FacePairs))
        {
            var surface = new Engine.Topology.Adaptors.FaceSurfaceAdaptor(face, true);
            double u0 = surface.FirstUParameter(), u1 = surface.LastUParameter(), v0 = surface.FirstVParameter(), v1 = surface.LastVParameter();
            if (!(double.Abs(u0) < 1e10 && double.Abs(u1) < 1e10 && double.Abs(v0) < 1e10 && double.Abs(v1) < 1e10))
            {
                continue;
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
                    yield return on.Translated(normal * (depth / normal.Magnitude));
                    yield return on.Translated(normal * (-depth / normal.Magnitude));
                }
            }
        }
    }

    private sealed record Classified(Solid Solid, BoundingBox Box, SolidClassifier Classifier);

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
            for (int i = 1; i <= Least || (i <= Most && Math.Min(both, Math.Min(first, second)) < Hits); i++)
            {
                Point3D point = At(i, one.Box, other.Box);
                if (!Right(point))
                {
                    return false;
                }
                bool inOne = StateOf(one, point) == Containment.In, inOther = StateOf(other, point) == Containment.In;
                both += inOne && inOther ? 1 : 0;
                first += inOne && !inOther ? 1 : 0;
                second += inOther && !inOne ? 1 : 0;
            }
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
            if (Math.Min(both, Math.Min(first, second)) < Hits)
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
                    for (int i = 1; i <= FacePoints; i++)
                    {
                        if (!Right(At(i, box, near)))
                        {
                            return false;
                        }
                    }
                }
            }
            return _covered <= Covered * _asked;
        }

        // Whether a point is in two solids of a union's result, which then holds what they share twice: a cone and a ring left whole
        // through each other hold each point of their union, and say nothing by that
        private bool Twice(Point3D point) =>
            Rule == BooleanKind.Fuse && Result.Count > 1 && Result.Count(solid => StateOf(solid, point) == Containment.In) > 1;

        // Whether a point clear of the inputs' faces is in the result where it shouldn't be, or isn't where it should
        public bool Wrong(in Point3D point, double slack)
        {
            Cancellation.ThrowIfRequested();
            return !Right(point) && StateOf(Arguments, point, slack) is Containment.In or Containment.Out && StateOf(Tools, point, slack) is Containment.In or Containment.Out
                   && StateOf(Result, point) is Containment.In or Containment.Out;
        }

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
            bool expected = Rule switch
            {
                BooleanKind.Intersect => one == Containment.In && other == Containment.In,
                BooleanKind.Fuse => one == Containment.In || other == Containment.In,
                _ => one == Containment.In && other != Containment.In,
            };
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
        solid.Classifier.Perform(point, tolerance);
        return solid.Classifier.StateOrUnknown();
    }
}
