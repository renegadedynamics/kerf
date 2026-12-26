// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Measurement;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// Looks for two solids that go through each other among many (decision 84804). Pairs whose boxes, along the axes and then
/// oriented, share no more than a depth are passed over, and so are those an axis tells apart by formula. The rest are crossed by lines: seven by seven of them each way along
/// the axes of the smaller solid's oriented box, over the part of it the other's box reaches. Where a line runs inside both
/// solids for more than twice the depth, by where it crosses their faces, the middle of that stretch is offered as a point deep
/// inside both. The lines only choose the points: what is asked of a point proves it or doesn't.
/// </summary>
internal sealed partial class SolidsCrossing(IReadOnlyList<Shape> solids, IReadOnlyList<BoundingBox> boxes, Func<int, double> size) : IDisposable
{
    // The lines each way over a region: together 147 a pair, most of which cross nothing
    private const int Lines = 7;

    private readonly SolidClassifier?[] _classifiers = new SolidClassifier?[solids.Count];
    private readonly Obb?[] _oriented = new Obb?[solids.Count];
    private readonly FaceOf[]?[] _faces = new FaceOf[]?[solids.Count];
    private readonly double[]?[] _spans = new double[]?[solids.Count];

    /// <summary>The pairs whose boxes meet, each once: the boxes in the order of where they start along X.</summary>
    internal IEnumerable<(int First, int Second)> Near()
    {
        int[] order = [.. Enumerable.Range(0, solids.Count).Where(i => !boxes[i].IsEmpty).OrderBy(i => boxes[i].Minimum.X)];
        for (int a = 0; a < order.Length; a++)
        {
            double end = boxes[order[a]].Maximum.X;
            for (int b = a + 1; b < order.Length && boxes[order[b]].Minimum.X <= end; b++)
            {
                if (boxes[order[a]].Intersects(boxes[order[b]]))
                {
                    yield return (order[a], order[b]);
                }
            }
        }
    }

    /// <summary>The points to ask of the pair, each the middle of a stretch of a line that seems to run deep inside both.</summary>
    internal IEnumerable<Point3D> Points(int i, int j, double least)
    {
        BoundingBox a = boxes[i], b = boxes[j];
        Point3D low = new(Math.Max(a.Minimum.X, b.Minimum.X), Math.Max(a.Minimum.Y, b.Minimum.Y), Math.Max(a.Minimum.Z, b.Minimum.Z));
        Point3D high = new(Math.Min(a.Maximum.X, b.Maximum.X), Math.Min(a.Maximum.Y, b.Maximum.Y), Math.Min(a.Maximum.Z, b.Maximum.Z));
        Vector3D span = high - low;
        double thinnest = Math.Min(span.X, Math.Min(span.Y, span.Z));
        if (!double.IsFinite(span.X + span.Y + span.Z) || thinnest < 2 * least)
        {
            yield break;
        }
        // A point as deep as this in both has a ball of that radius about it in both, and in every box of either
        double depth = Math.Min(size(i), size(j)) + least;
        if (!(thinnest >= 2 * depth))
        {
            yield break;
        }
        if (ApartAboutAnAxis(i, j, low, high, depth))
        {
            yield break;
        }
        Obb first = Oriented(i), second = Oriented(j);
        if (first.IsVoid || second.IsVoid || first.IsOut(second))
        {
            yield break;
        }
        Obb frame = Room(first) <= Room(second) ? first : second, other = Room(first) <= Room(second) ? second : first;
        var centre = new Point3D(frame.Center());
        Vector3D[] axes = [Of(frame.XDirection()), Of(frame.YDirection()), Of(frame.ZDirection())];
        var from = new double[3];
        var to = new double[3];
        for (int k = 0; k < 3; k++)
        {
            double half = k == 0 ? frame.XHSize() : k == 1 ? frame.YHSize() : frame.ZHSize();
            Vector3D axis = axes[k];
            double middle = (new Point3D(other.Center()) - centre).Dot(axis);
            double reach = other.XHSize() * Math.Abs(Of(other.XDirection()).Dot(axis)) + other.YHSize() * Math.Abs(Of(other.YDirection()).Dot(axis))
                           + other.ZHSize() * Math.Abs(Of(other.ZDirection()).Dot(axis));
            double common = (low + span * 0.5 - centre).Dot(axis);
            double within = 0.5 * (span.X * Math.Abs(axis.X) + span.Y * Math.Abs(axis.Y) + span.Z * Math.Abs(axis.Z));
            from[k] = Math.Max(-half, Math.Max(middle - reach, common - within));
            to[k] = Math.Min(half, Math.Min(middle + reach, common + within));
            if (!(to[k] - from[k] >= 2 * depth))
            {
                yield break;
            }
        }
        // The solid with fewer faces first: only the lines that run inside it are put to the other
        FaceOf[] some = Faces(i), rest = Faces(j);
        int more = j;
        if (some.Length > rest.Length)
        {
            (some, rest, more) = (rest, some, i);
        }
        // Past both solids at either end, so that where a line starts it is outside them
        double far = 1 + a.Minimum.DistanceTo(a.Maximum) + b.Minimum.DistanceTo(b.Maximum);
        // A peg loose in its pocket: the plate has no face in the region, so it is all in it or all out of it there
        if (Clear())
        {
            yield break;
        }
        for (int k = 0; k < 3; k++)
        {
            int u = (k + 1) % 3, v = (k + 2) % 3;
            // Of a plate with many holes, only the faces these lines can meet, by their boxes seen along them
            CurveSurfaceIntersector[] ofSome = Met(some), ofRest = Met(rest);
            if (ofSome.Length == 0 || ofRest.Length == 0)
            {
                continue;
            }
            CurveSurfaceIntersector[] Met(FaceOf[] faces) =>
                [.. faces.Where(face => face.Box.IsEmpty || (Reaches(face.Box, u) && Reaches(face.Box, v))).Select(static face => face.Crossed)];
            for (int n = 0; n < Lines * Lines; n++)
            {
                Cancellation.ThrowIfRequested();
                Line3D line = Line(k, n);
                Point3D origin = line.Origin;
                List<(double From, double To)> one = Inside(ofSome, line, far, out _);
                if (one.Count == 0)
                {
                    continue;
                }
                List<(double From, double To)> two = Inside(ofRest, line, far, out _);
                foreach (var (start, end) in one)
                {
                    foreach (var (begin, finish) in two)
                    {
                        double t0 = Math.Max(start, begin), t1 = Math.Min(end, finish);
                        if (t1 - t0 >= 2 * depth)
                        {
                            yield return origin + axes[k] * (0.5 * (t0 + t1));
                        }
                    }
                }
            }
        }

        // Off the middle, where a solid's edges, seams and poles are apt to be
        Line3D Line(int k, int n)
        {
            int u = (k + 1) % 3, v = (k + 2) % 3;
            double p = from[u] + (to[u] - from[u]) * (n % Lines + 0.463) / Lines, q = from[v] + (to[v] - from[v]) * (n / Lines + 0.463) / Lines;
            return new Line3D(centre + axes[u] * p + axes[v] * q, new Direction3D(axes[k]));
        }

        bool Reaches(in BoundingBox box, int along, double less = 0)
        {
            Vector3D size = box.Maximum - box.Minimum, axis = axes[along];
            double middle = (box.Minimum + size * 0.5 - centre).Dot(axis);
            double half = 0.5 * (size.X * Math.Abs(axis.X) + size.Y * Math.Abs(axis.Y) + size.Z * Math.Abs(axis.Z));
            // One that isn't finite is met
            return !(middle - half > to[along] - less || middle + half < from[along] + less);
        }

        // Whether the solid with more faces has no face in the whole region, less the depth at each end of it, and is out of it
        bool Clear()
        {
            Point3D middle = centre + axes[0] * (0.5 * (from[0] + to[0])) + axes[1] * (0.5 * (from[1] + to[1])) + axes[2] * (0.5 * (from[2] + to[2]));
            foreach (FaceOf face in rest)
            {
                if (face.Box.IsEmpty)
                {
                    return false;
                }
                if (Reaches(face.Box, 0, depth) && Reaches(face.Box, 1, depth) && Reaches(face.Box, 2, depth)
                    && !(face.IsFlat(middle, out double off) && off > 0.5 * Enumerable.Range(0, 3).Sum(k => (to[k] - from[k] - 2 * depth) * Math.Abs(axes[k].Dot(face.Normal)))))
                {
                    return false;
                }
            }
            return IsOut(more, middle, axes);
        }
    }

    /// <summary>The solid's classifier, made when first asked.</summary>
    internal SolidClassifier Classifier(int i) => _classifiers[i] ??= new SolidClassifier(solids[i]);

    // Whether the point is known to be outside the solid: on it, or undecided, it isn't. One with an open way out along one of
    // the directions is; the classifier, whose rays meet many of a plate's faces, is asked of the rest
    private bool IsOut(int i, in Point3D point, params ReadOnlySpan<Vector3D> ways)
    {
        if (IsOpen(i, point, ways))
        {
            return true;
        }
        SolidClassifier classifier = Classifier(i);
        classifier.Perform(point, Tolerances.Linear);
        return classifier.StateOrUnknown() == Containment.Out;
    }

    public void Dispose()
    {
        foreach (SolidClassifier? classifier in _classifiers)
        {
            classifier?.Destroy();
        }
    }

    // The stretches of the line that seem to be inside the solid: between each odd crossing and the next, or, where a crossing
    // on an edge or an odd count leaves that in doubt, between every two
    private static List<(double From, double To)> Inside(CurveSurfaceIntersector[] faces, in Line3D line, double far, out bool doubt)
    {
        var at = new List<double>();
        doubt = false;
        foreach (CurveSurfaceIntersector face in faces)
        {
            face.Perform(line, -far, far);
            for (int k = 1; face.IsDone && k <= face.PntCount; k++)
            {
                at.Add(face.WParameter(k));
                doubt |= face.State(k) != Containment.In;
            }
        }
        at.Sort();
        doubt |= at.Count % 2 != 0;
        var inside = new List<(double From, double To)>();
        for (int k = 0; k + 1 < at.Count; k += doubt ? 1 : 2)
        {
            inside.Add((at[k], at[k + 1]));
        }
        return inside;
    }

    // From the solid's own faces and edges, not a mesh of it, which may lie inside it
    private Obb Oriented(int i) => _oriented[i] ??= Bounds.OBB(solids[i], isTriangulationUsed: false);

    private FaceOf[] Faces(int i) => _faces[i] ??= [.. solids[i].AllFaces().Select(static face => new FaceOf(face))];

    private static double Room(in Obb box) => box.XHSize() * box.YHSize() * box.ZHSize();

    private static Vector3D Of(in Xyz axis) => new(axis.X(), axis.Y(), axis.Z());
}
