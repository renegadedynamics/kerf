// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Topology.Brep;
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

    // What the edges and vertices grown by the Boolean may hide, of the smallest solid given
    private const double Hidden = 1e-4;

    /// <summary>
    /// Whether <paramref name="result"/> is proved: none of its edges and vertices has a tolerance grown so far that they could
    /// hide a part of it that counts, and it holds what it should at points (<see cref="Holds"/>). Tolerances first, as they cost
    /// nothing, and as what lies in one is on the boundary to every point asked.
    /// </summary>
    internal static bool Proves(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result) =>
        !Hides(arguments, tools, result) && Holds(rule, arguments, tools, result);

    // Whether the edges and vertices of a result whose tolerance grew past ten times its inputs' largest could hide more than a
    // ten-thousandth of the smallest solid given: the pipe round each edge and the ball round each vertex (decision 86705). A
    // rod's fuse had an edge of 0.32, and lost a hundredth of the ball in it
    private static bool Hides(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result)
    {
        double band = TurnedSpheres.Band * Math.Max(BooleanVolumes.LargestTolerance(arguments, tools, null), Tolerances.Linear);
        double hidden = 0;
        foreach (Vertex vertex in result.SubShapes<Vertex>())
        {
            double tolerance = Tool.Tolerance(vertex);
            hidden += tolerance > band ? 4 * Math.PI / 3 * tolerance * tolerance * tolerance : 0;
        }
        foreach (Edge edge in result.SubShapes<Edge>())
        {
            double tolerance = Tool.Tolerance(edge);
            if (tolerance > band && !Tool.Degenerated(edge))
            {
                hidden += Math.PI * tolerance * tolerance * BooleanVolumes.RoughLength(edge);
            }
        }
        if (hidden == 0)
        {
            return false;
        }
        double smallest = arguments.Concat(tools).SelectMany(static s => s.SubShapes<Solid>()).Select(static s => Math.Abs(BooleanVolumes.VolumeOf(s)))
                                   .DefaultIfEmpty(0).Min();
        return !(hidden <= Hidden * smallest);
    }

    /// <summary>
    /// Whether <paramref name="result"/> is proved to hold just what <paramref name="rule"/> of the inputs says, at every point
    /// asked. False where a point differs or can't be decided, or where the points don't reach enough of two solids to say.
    /// </summary>
    internal static bool Holds(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result)
    {
        try
        {
            return HoldsAsked(rule, arguments, tools, result);
        }
        catch (Exception e) when (Engine.Foundation.Refusal.IsFailure(e))
        {
            return false;   // a result a point can't be classified in isn't proved
        }
    }

    private static bool HoldsAsked(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result)
    {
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

    // Last: the point asked about last and what was said of it, as it's asked about for its side and by itself
    private sealed record Classified(Solid Solid, BoundingBox Box, SolidClassifier Classifier)
    {
        public (Point3D Point, Containment State)? Last { get; set; }
    }

    private static List<Classified> Of(List<Solid> solids) =>
        [.. solids.Select(static s => new Classified(s, s.BoundsOrThrow(optimal: false), new SolidClassifier(s)))];

    private sealed record Asked(BooleanKind Rule, List<Classified> Arguments, List<Classified> Tools, List<Classified> Result)
    {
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
                // One that none of the first points fell in can hardly gain enough in the rest: a vase and a rod's 4,096 took 17 s
                if (i == Least && Math.Min(both, Math.Min(first, second)) == 0)
                {
                    return false;
                }
            }
            if (Math.Min(both, Math.Min(first, second)) < Hits)
            {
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
                    return expected;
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
    private static Containment StateOf(List<Classified> solids, in Point3D point)
    {
        Containment state = Containment.Out;
        foreach (Classified solid in solids)
        {
            Containment here = StateOf(solid, point);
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

    private static Containment StateOf(Classified solid, in Point3D point)
    {
        if (!solid.Box.Contains(point))
        {
            return Containment.Out;
        }
        if (solid.Last is { } last && last.Point == point)
        {
            return last.State;
        }
        solid.Classifier.Perform(point, Tolerances.Linear);
        Containment state = solid.Classifier.StateOrUnknown();
        solid.Last = (point, state);
        return state;
    }
}
