// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Meshing.Model;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Kerf: takes the crossings out of faces' outlines by halving the chords that cross, and only those, until none does, or until
/// a face's crossings show that more won't help (decision 84406).
/// </summary>
/// <remarks>
/// Two edges nearer each other than the deflection have chords that cross where they are nearest. Halving a chord brings it
/// four times nearer its curve, so the crossings go after a few rounds, and elsewhere the edges keep the points they have:
/// a circle standing on an ellipse that touches it is divided about where they touch, not all round. The points are the edge's,
/// so the faces on both its sides take them.
/// <para>
/// Where a node only lies on a chord, that chord alone is halved (decision 84451). As a post stands on a foot whose circle it touches
/// from inside, with the points of the two at even angles, each second node of the one is on the middle of a chord of the other.
/// Halving both leaves the same figure at half the size.
/// </para>
/// <para>
/// The same holds beside a place where two curves touch, whose chords cross however often both are halved. Once the crossings have
/// stopped falling away only one of two chords is halved, where that alone parts them (decision 84452).
/// </para>
/// </remarks>
internal static class CrossedOutlines
{
    // Each round takes a chord four times nearer its curve: 1,024 times in all
    internal const int Rounds = 12;

    /// <summary>
    /// The rounds that may pass without a face's crossings doubling or falling away, before it is given up. Where the ring
    /// between two edges is about as wide all round, every chord still crosses, so the crossings double, until a round brings
    /// the chords nearer their curves than the ring is wide, and then nearly all go at once. Each round is good for four times
    /// the width, so a ring whose widest place is 256 times its narrowest takes four rounds from the first chord clear to the
    /// last. Where the ring narrows to nothing, as where a circle touches an oval, the part that still crosses halves in length
    /// each round while its chords double: their number stays about the same, however many rounds there are.
    /// </summary>
    internal const int SlowRounds = 4;

    // The rounds in which no chords cross and nodes on chords are parted from them. Where those don't do it the triangulator is left
    // to try: it meshes some such faces, as where two edges leave a vertex along each other
    private const int TouchRounds = 2;

    /// <summary>
    /// The most a face's outline may grow, as a multiple of its links: as if every chord were halved four times, which brings
    /// them 256 times nearer their curves. That ties an attempt to the size of the first mesh, however narrow the ring is.
    /// </summary>
    internal const int MostGrowth = 16;

    /// <summary>
    /// The links an outline may have, its crossings divided once more, whatever it had and however they go: so small a face costs
    /// next to nothing, and one of a few dozen links can need more than sixteen times as many.
    /// </summary>
    internal const int SmallOutline = 2000;

    // The links of an outline whose nodes only lie on other links that may be left to the triangulator, which meshes some such. Where
    // it can't, its walks take up to about a quarter of the cube of the links: for this many, the work in vain an attempt may do
    private const int TouchingOutline = 500;

    // How a face's crossings have gone: its outline's links before any was halved, the crossings of the round before, and the
    // rounds in which they neither doubled nor fell away
    private sealed class Progress(int links)
    {
        private int _last, _slow, _touchRounds;

        // Whether halving both of two chords that cross has stopped helping
        public bool IsStalled => _slow > 0;

        // Whether there may be another round for nodes on chords, no chords crossing
        public bool MayPart() => _touchRounds++ < TouchRounds;

        // Whether another round is worth its cost, with these crossings on an outline of so many links
        public bool IsWorthwhile(int crossings, int now)
        {
            // (doubled, or halved as where the ring narrows evenly to a corner, with room for chance on both sides)
            if (_last > 0 && 5 * crossings > 2 * _last && 2 * crossings <= 3 * _last)
            {
                _slow++;
            }

            _last = crossings;
            // An outline that has hardly grown costs little, so it has all its rounds
            return now + crossings <= SmallOutline || (!(_slow >= SlowRounds && HasGrown(now)) && now + crossings <= MostGrowth * links);
        }

        // Whether the outline has grown by over half. Until then a node on another link isn't taken for a crossing: the
        // triangulator meshes most such faces whole, costs little on them, and where two edges leave a vertex along each other
        // the nodes beside it lie on each other's links however short those are
        public bool HasGrown(int now) => 2 * now > 3 * links;
    }

    // The links of the face's outline
    internal static int Links(FaceModel dFace)
    {
        int links = 0;
        for (int wire = 0; wire < dFace.WiresNb(); wire++)
        {
            WireModel dWire = dFace.GetWire(wire);
            for (int edge = 0; edge < dWire.EdgesNb(); edge++)
            {
                links += dWire.GetEdge(edge).GetCurve().ParametersNb() - 1;
            }
        }

        return links;
    }

    /// <summary>Halves the chords that cross on the faces' outlines; the faces whose outlines were changed.</summary>
    public static HashSet<FaceModel> Divide(IEnumerable<FaceModel> faces, in ToolParameters parameters)
    {
        var changed = new HashSet<FaceModel>(ReferenceEqualityComparer.Instance);
        List<FaceModel> crossed = [.. faces.Where(f => !f.IsSet(StatusModel.Failure))];
        var progress = new Dictionary<FaceModel, Progress>(ReferenceEqualityComparer.Instance);
        foreach (FaceModel dFace in crossed)
        {
            progress[dFace] = new Progress(Links(dFace));
        }

        for (int round = 0; crossed.Count > 0; round++)
        {
            var chords = new Dictionary<EdgeModel, SortedSet<int>>(ReferenceEqualityComparer.Instance);
            var left = new List<FaceModel>();
            var touching = new HashSet<FaceModel>(ReferenceEqualityComparer.Instance);
            foreach (FaceModel dFace in crossed)
            {
                Cancellation.ThrowIfRequested();
                try
                {
                    if (IsLeft(dFace, parameters))
                    {
                        left.Add(dFace);
                    }
                }
                catch (MeshAttemptOverException) when (dFace.Share is { IsOnlyShareOver: true })
                {
                    dFace.CrossedStill = true;
                }
            }

            // Whether the face's outline still has chords to halve, which are added to the others'
            bool IsLeft(FaceModel dFace, in ToolParameters parameters)
            {
                bool isClear = IsClear(dFace, parameters, progress[dFace].HasGrown(Links(dFace)), out FaceChecker checker);
                if (isClear)
                {
                    if (!progress[dFace].MayPart() || IsClear(dFace, parameters, touching: true, out checker))
                    {
                        return false;
                    }

                    touching.Add(dFace);
                }
                else if (!progress[dFace].IsWorthwhile(checker.Crossings.Count, Links(dFace)))
                {
                    dFace.CrossedStill = IsHopeless(dFace, parameters);
                    return false;
                }

                MeshWork? work = WorkOf(dFace, parameters);
                foreach ((EdgeModel dEdge, int chord) in ToHalve(dFace, checker, progress[dFace].IsStalled && !dFace.HalvesBoth, work))
                {
                    if (!chords.TryGetValue(dEdge, out SortedSet<int>? of))
                    {
                        chords[dEdge] = of = [];
                    }

                    if (of.Add(chord))
                    {
                        long steps = MeshWork.Point * (1L + dEdge.PCurvesNb());
                        work?.Count(steps, steps);
                    }
                }

                return true;
            }

            bool any = false;
            foreach ((EdgeModel dEdge, SortedSet<int> of) in chords)
            {
                if (round < Rounds && Halve(dEdge, of, parameters.MinSize))
                {
                    any = true;
                    for (int i = 0; i < dEdge.PCurvesNb(); i++)
                    {
                        changed.Add(dEdge.GetPCurve(i).GetFace());
                    }
                }
            }

            if (!any)
            {
                // No more to be had by halving, as where two edges touch: the outline crosses however it is divided
                foreach (FaceModel dFace in left)
                {
                    try
                    {
                        dFace.CrossedStill = !touching.Contains(dFace) && IsHopeless(dFace, parameters);
                    }
                    catch (MeshAttemptOverException) when (dFace.Share is { IsOnlyShareOver: true })
                    {
                        dFace.CrossedStill = true;
                    }
                }
            }

            crossed = any ? left : [];
        }

        return changed;
    }

    // Whether no chords of the outline cross, nor any node lies on another chord if that is asked too
    private static bool IsClear(FaceModel dFace, in ToolParameters parameters, bool touching, out FaceChecker checker)
    {
        checker = new FaceChecker(dFace, parameters, strict: true, touching);
        bool isClear = checker.Perform();
        WorkOf(dFace, parameters)?.Count(checker.Steps, checker.Steps);
        return isClear;
    }

    // What counts the work done for the face: its share of the attempt's, if it has one
    private static MeshWork? WorkOf(FaceModel dFace, in ToolParameters parameters) => dFace.Share ?? parameters.Work;

    // The chords to halve, by their edges and their places on them: of two that touch, the one a node of the other lies on; of two that
    // cross both, or once that has stalled the one whose halving alone parts them, if only one's does
    private static HashSet<(EdgeModel, int)> ToHalve(FaceModel dFace, FaceChecker checker, bool isStalled, MeshWork? work)
    {
        var chords = new HashSet<(EdgeModel, int)>();
        foreach ((FaceChecker.Segment one, FaceChecker.Segment other, bool isOnOne, bool isOnOther) in checker.Meetings)
        {
            (bool onOne, bool onOther) = isStalled && !isOnOne && !isOnOther
                ? (IsParted(dFace, one, other, work), IsParted(dFace, other, one, work))
                : (isOnOne, isOnOther);
            dFace.HalvedOne |= isStalled && !isOnOne && !isOnOther && onOne != onOther;
            if (onOne || !onOther)
            {
                chords.Add((one.EdgePtr!, one.Index));
            }

            if (onOther || !onOne)
            {
                chords.Add((other.EdgePtr!, other.Index));
            }
        }

        return chords;
    }

    // Whether the first of two chords that cross no longer crosses the other once halved
    private static bool IsParted(FaceModel dFace, in FaceChecker.Segment halved, in FaceChecker.Segment whole, MeshWork? work)
    {
        EdgeModel dEdge = halved.EdgePtr!;
        CurveModel curve = dEdge.GetCurve();
        const int steps = MeshWork.Point + (2 * MeshWork.Pair);
        work?.Count(steps, steps);
        for (int i = 0; i < dEdge.PCurvesNb(); i++)
        {
            // (a seam has two pcurves on the face: the one the chord is of)
            PCurveModel pCurve = dEdge.GetPCurve(i);
            if (!ReferenceEquals(pCurve.GetFace(), dFace) || pCurve.ParametersNb() != curve.ParametersNb()
                || !IsSame(pCurve.GetPoint(halved.Index), halved.Point1) || !IsSame(pCurve.GetPoint(halved.Index + 1), halved.Point2))
            {
                continue;
            }

            var provider = new EdgeParameterProvider<ParametersListArrayAdaptorModel<CurveModel>>(
                dEdge, pCurve.GetOrientation(), pCurve.GetFace(), new ParametersListArrayAdaptorModel<CurveModel>(curve));
            provider.GetPCurve()!.D0(0.5 * (pCurve.GetParameter(halved.Index) + pCurve.GetParameter(halved.Index + 1)), out Point2D middle);
            return !Cross(halved.Point1, middle, whole) && !Cross(middle, halved.Point2, whole);
        }

        return false;

        static bool IsSame(in Point2D p, in Point2D q) => p.X == q.X && p.Y == q.Y;

        static bool Cross(in Point2D p, in Point2D q, in FaceChecker.Segment with)
        {
            Point2D at = new();
            return GeomTool.IntSegSeg(p.XY(), q.XY(), with.Point1.XY(), with.Point2.XY(), false, false, ref at) == GeomTool.IntFlag.Cross;
        }
    }

    // Whether the outline isn't worth meshing, its crossings not gone: they aren't of nodes on links alone, or it is a long one
    private static bool IsHopeless(FaceModel dFace, in ToolParameters parameters) =>
        Links(dFace) > TouchingOutline || !IsClear(dFace, parameters, touching: false, out _);

    // Puts a point in the middle of these chords of the edge, by the numbers of their first points, on its curve and on each of
    // its pcurves, as the edge's own are; false where every one is too short
    private static bool Halve(EdgeModel dEdge, SortedSet<int> chords, double least)
    {
        CurveModel curve = dEdge.GetCurve();
        for (int i = 0; i < dEdge.PCurvesNb(); i++)
        {
            if (dEdge.GetPCurve(i).ParametersNb() != curve.ParametersNb())
            {
                return false;
            }
        }

        PCurveModel own = dEdge.GetPCurve(0);
        EdgeCurveAdaptor adaptor = dEdge.GetSameParam()
            ? new EdgeCurveAdaptor(dEdge.GetEdge())
            : new EdgeCurveAdaptor(ShapeCasts.Edge(dEdge.GetEdge().Oriented(own.GetOrientation())), own.GetFace().GetFace());
        bool any = false;
        foreach (int chord in chords.Reverse())
        {
            double middle = 0.5 * (curve.GetParameter(chord) + curve.GetParameter(chord + 1));
            Point3D point = adaptor.Value(middle);
            if (point.DistanceTo(curve.GetPoint(chord)) <= 2 * least || point.DistanceTo(curve.GetPoint(chord + 1)) <= 2 * least)
            {
                continue;
            }

            any = true;
            curve.InsertPoint(chord + 1, point, middle);
            for (int i = 0; i < dEdge.PCurvesNb(); i++)
            {
                PCurveModel pCurve = dEdge.GetPCurve(i);
                var provider = new EdgeParameterProvider<ParametersListArrayAdaptorModel<CurveModel>>(
                    dEdge, pCurve.GetOrientation(), pCurve.GetFace(), new ParametersListArrayAdaptorModel<CurveModel>(curve));
                double along = provider.Parameter(chord + 1, point);
                provider.GetPCurve()!.D0(along, out Point2D at);
                pCurve.InsertPoint(chord + 1, at, along);
            }
        }

        return any;
    }
}
