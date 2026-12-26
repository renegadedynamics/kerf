// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// A Boolean's result asked for at points: each of a fixed spread of points in the box its inputs share is classified in the
/// inputs and in the result, and the result must hold just what the operation says (decision 86703). It shares nothing with
/// the Boolean's own intersections, so it sees a crossing lost by every Boolean of the same inputs, whose volumes agree with
/// one another: a ball a third in a ring, whose common came out the whole ball, and whose cut lost as much.
/// </summary>
internal static class PointProof
{
    /// <summary>How many points are asked about: a part missing or over is met where it fills much over 1/512 of the box.</summary>
    internal const int Points = 512;

    /// <summary>
    /// Whether every point is in <paramref name="result"/> just where <paramref name="rule"/> of the inputs says. A point on a
    /// boundary says nothing; one that can't be decided proves nothing, and is false.
    /// </summary>
    internal static bool Holds(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result)
    {
        BoundingBox a = BoxOf(arguments), b = BoxOf(tools);
        if (a.IsEmpty || b.IsEmpty || !a.Intersects(b))
        {
            return true;
        }
        var low = new Point3D(Math.Max(a.Minimum.X, b.Minimum.X), Math.Max(a.Minimum.Y, b.Minimum.Y), Math.Max(a.Minimum.Z, b.Minimum.Z));
        var high = new Point3D(Math.Min(a.Maximum.X, b.Maximum.X), Math.Min(a.Maximum.Y, b.Maximum.Y), Math.Min(a.Maximum.Z, b.Maximum.Z));
        List<SolidClassifier> inArguments = Of(arguments), inTools = Of(tools), inResult = Of([result]);
        try
        {
            for (int i = 1; i <= Points; i++)
            {
                Cancellation.ThrowIfRequested();
                var point = new Point3D(low.X + (high.X - low.X) * Spread(i, 2), low.Y + (high.Y - low.Y) * Spread(i, 3),
                                        low.Z + (high.Z - low.Z) * Spread(i, 5));
                Containment first = StateOf(inArguments, point), second = StateOf(inTools, point);
                if (first == Containment.On || second == Containment.On)
                {
                    continue;
                }
                Containment made = StateOf(inResult, point);
                if (made == Containment.On)
                {
                    continue;
                }
                bool one = first == Containment.In, other = second == Containment.In;
                bool expected = rule switch
                {
                    BooleanKind.Intersect => one && other,
                    BooleanKind.Fuse => one || other,
                    _ => one && !other,
                };
                if (first == Containment.Unknown || second == Containment.Unknown || made == Containment.Unknown
                    || expected != (made == Containment.In))
                {
                    return false;
                }
            }
            return true;
        }
        finally
        {
            foreach (SolidClassifier classifier in inArguments.Concat(inTools).Concat(inResult))
            {
                classifier.Destroy();
            }
        }
    }

    // Halton's sequence: i's digits in the base, turned about the point
    private static double Spread(int i, int numeral)
    {
        double at = 0, part = 1;
        for (; i > 0; i /= numeral)
        {
            part /= numeral;
            at += part * (i % numeral);
        }
        return at;
    }

    private static BoundingBox BoxOf(IReadOnlyList<Shape> shapes) =>
        shapes.Aggregate(BoundingBox.Empty, static (box, shape) => box.Union(shape.BoundsOrThrow(optimal: false)));

    private static List<SolidClassifier> Of(IReadOnlyList<Shape> shapes) =>
        [.. shapes.SelectMany(static s => s.SubShapes<Solid>()).Select(static s => new SolidClassifier(s))];

    // In where any of the solids holds the point, on where one has it on its boundary and none holds it
    private static Containment StateOf(List<SolidClassifier> solids, in Point3D point)
    {
        Containment state = Containment.Out;
        foreach (SolidClassifier solid in solids)
        {
            solid.Perform(point, Tolerances.Linear);
            Containment here = solid.StateOrUnknown();
            if (here == Containment.In)
            {
                return here;
            }
            if (here != Containment.Out && state != Containment.On)
            {
                state = here;
            }
        }
        return state;
    }
}
