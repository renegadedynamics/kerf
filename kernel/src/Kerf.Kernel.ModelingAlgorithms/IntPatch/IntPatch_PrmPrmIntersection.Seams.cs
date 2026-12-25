// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).
// Kerf's own (decision 84801): a line that ends on the seam of a closed surface goes on from its other side.

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Intersection.Walking;
using Kerf.Geometry;

namespace Kerf.Engine.Intersection.Patches;

internal partial class PrmPrmIntersection
{
    // The most lines walked on across seams for a pair of surfaces, so a walk that never closes ends
    private const int MostAcrossSeams = 64;

    /// <summary>
    /// Walks on, from the other side of the seam, each line that ends on the seam of a surface closed that way where no line
    /// begins (decision 84801). A line is walked within the surfaces' ranges, so a loop that crosses a seam comes as a line on
    /// each side of it, each found only if the start points fell on it: of a loop with 7% of its length past a seam the short
    /// piece could be missed, and the loop left open, silently, in OCCT too. The point where it goes on is known exactly, so
    /// nothing is searched for: where every line that reaches a seam already has its other side, this only compares ends.
    /// </summary>
    private void WalkAcrossSeams(SurfaceAdaptorBase surf1, TopolTool d1, SurfaceAdaptorBase surf2, TopolTool d2,
                                 double tolTangency, double epsilon, double deflection, double increment)
    {
        // The seams: each coordinate's two ends where the surface is closed that way, NaN where it isn't
        Span<double> low = [double.NaN, double.NaN, double.NaN, double.NaN], high = [double.NaN, double.NaN, double.NaN, double.NaN];
        bool closed = false;
        for (int k = 0; k < 4; k++)
        {
            SurfaceAdaptorBase surface = k < 2 ? surf1 : surf2;
            if (k % 2 == 0 ? surface.IsUClosed : surface.IsVClosed)
            {
                low[k] = k % 2 == 0 ? surface.FirstUParameter() : surface.FirstVParameter();
                high[k] = k % 2 == 0 ? surface.LastUParameter() : surface.LastVParameter();
                closed = true;
            }
        }
        if (!closed || _sLin.Length() == 0)
        {
            return;
        }
        double near = global::Kerf.Engine.Foundation.Precision.PConfusion();
        // With the pair's steps, then a tenth and a hundredth of them: a piece between two seams can be shorter than a step
        // (7e-4 of a loop 1.6 long)
        var walkings = new PWalking?[3];
        int walked = 0;
        Span<double> at = stackalloc double[4], before = stackalloc double[4], over = stackalloc double[4];
        for (int i = 1; i <= _sLin.Length(); i++)
        {
            if (_sLin.Value(i) is not WLine line || line.NbPnts() < 2)
            {
                continue;
            }
            foreach (int end in (ReadOnlySpan<int>)[1, line.NbPnts()])
            {
                line.Point(end).Parameters(out at[0], out at[1], out at[2], out at[3]);
                line.Point(end == 1 ? 2 : end - 1).Parameters(out before[0], out before[1], out before[2], out before[3]);
                // The seams the line ends across: on one, and not running along it. Over each, and over more than one together
                // where it ends on more than one
                int seams = 0;
                for (int k = 0; k < 4; k++)
                {
                    if ((Math.Abs(at[k] - low[k]) <= near || Math.Abs(at[k] - high[k]) <= near) && Math.Abs(before[k] - at[k]) > near)
                    {
                        seams |= 1 << k;
                    }
                }
                if (seams == 0 || GoesOn(at, low, high, seams, line, end, tolTangency))
                {
                    continue;
                }
                for (int k = 0; k < 16 * walkings.Length && walked < MostAcrossSeams; k++)
                {
                    int set = k % 16, finer = k / 16;
                    if (set == 0 || (set & ~seams) != 0)
                    {
                        continue;
                    }
                    for (int c = 0; c < 4; c++)
                    {
                        over[c] = (set & (1 << c)) == 0 ? at[c] : Math.Abs(at[c] - low[c]) <= near ? high[c] : low[c];
                    }
                    double step = finer switch { 0 => 1, 1 => 0.1, _ => 0.01 };
                    walkings[finer] ??= new PWalking(surf1, surf2, tolTangency, epsilon, deflection * step, increment * step);
                    if (WalkFrom(walkings[finer]!, over, surf1, d1, surf2, d2, tolTangency, deflection))
                    {
                        walked++;
                        break;
                    }
                }
            }
        }
    }

    // Whether another line's end, or the line's own other end, lies where the end is, over some of the seams it is on: in
    // space within a thousandth of the shorter line, as two walks end apart by more than the walk's tolerance where they
    // reach the seam at a small angle, and by the parameters on the same side of the seams it isn't on
    private bool GoesOn(ReadOnlySpan<double> at, ReadOnlySpan<double> low, ReadOnlySpan<double> high, int seams, WLine line, int end, double tolerance)
    {
        Point3D here = line.Point(end).Value();
        double length = LengthOf(line);
        Span<double> there = stackalloc double[4];
        for (int i = 1; i <= _sLin.Length(); i++)
        {
            if (_sLin.Value(i) is not WLine other)
            {
                continue;
            }
            foreach (int e in (ReadOnlySpan<int>)[1, other.NbPnts()])
            {
                if ((ReferenceEquals(other, line) && e == end)
                    || other.Point(e).Value().DistanceTo(here) > Math.Max(100 * tolerance, 1e-3 * Math.Min(length, LengthOf(other))))
                {
                    continue;
                }
                other.Point(e).Parameters(out there[0], out there[1], out there[2], out there[3]);
                bool across = false;
                for (int k = 0; k < 4; k++)
                {
                    across |= (seams & (1 << k)) != 0 && Math.Abs(there[k] - at[k]) > 0.5 * (high[k] - low[k]);
                }
                if (across)
                {
                    return true;
                }
            }
        }
        return false;
    }

    private static double LengthOf(WLine line)
    {
        double length = 0;
        for (int i = 2; i <= line.NbPnts(); i++)
        {
            length += line.Point(i - 1).Value().DistanceTo(line.Point(i).Value());
        }
        return length;
    }

    // Walks a line from the start given and adds it, if one is found that no line already runs along
    private bool WalkFrom(PWalking walking, ReadOnlySpan<double> from, SurfaceAdaptorBase surf1, TopolTool d1, SurfaceAdaptorBase surf2,
                          TopolTool d2, double tolTangency, double deflection)
    {
        NCollection_Array1<double> start = new(1, 4);
        for (int k = 0; k < 4; k++)
        {
            start[k + 1] = from[k];
        }
        walking.Perform(start, surf1.FirstUParameter(), surf1.FirstVParameter(), surf2.FirstUParameter(), surf2.FirstVParameter(),
                        surf1.LastUParameter(), surf1.LastVParameter(), surf2.LastUParameter(), surf2.LastVParameter());
        if (!walking.IsDone || walking.PointCount <= 2)
        {
            return false;
        }
        walking.PutToBoundary(surf1, surf2);
        KeepOneArm(walking.Line(), from);
        EndOnKnownEnds(walking.Line(), from, tolTangency);
        if (walking.PointCount < 3)
        {
            return false;
        }
        const int leastPoints = 40;
        bool added = walking.PointCount < leastPoints && walking.SeekAdditionalPoints(surf1, surf2, leastPoints);
        Point3D first = walking.Value(1).Value(), last = walking.Value(walking.PointCount).Value();

        // The transitions, from the way the walk goes at its middle point and the normals there
        LineOn2S points = walking.Line();
        int middleAt = (points.PointCount + 1) / 2;
        Vector3D tangent = points.Value(middleAt + 1).Value() - points.Value(middleAt - 1).Value();
        points.Value(middleAt).ParametersOnS1(out double u, out double v);
        surf1.D1(u, v, out _, out Vector3D du, out Vector3D dv);
        Vector3D normal1 = du.Cross(dv);
        points.Value(middleAt).ParametersOnS2(out u, out v);
        surf2.D1(u, v, out _, out du, out dv);
        bool outward = tangent.ScalarTripleProduct(du.Cross(dv), normal1) >= 0.0;
        WLine line = new(walking.Line(), false, outward ? WalkingTypeTrans.Out : WalkingTypeTrans.In, outward ? WalkingTypeTrans.In : WalkingTypeTrans.Out);
        line.SetCreatingWayInfo(WLine.IntPatch_WLType.WLPrmPrm);
        line.EnablePurging(!added);
        RstInt.PutVertexOnLine(line, surf1, d1, surf2, true, tolTangency);
        if (line.NbPnts() < 2)
        {
            return false;
        }
        RstInt.PutVertexOnLine(line, surf2, d2, surf1, false, tolTangency);
        if (line.NbPnts() < 2)
        {
            return false;
        }
        if (line.VertexCount == 0)
        {
            AddEndVertices(line, walking, first, last, tolTangency);
        }
        // Along a line there already, on its side of the seams, it's that line again: within what a line's chords, a fortieth of
        // it or less, stray from it
        PntOn2S middle = line.Point((line.NbPnts() + 1) / 2);
        for (int i = 1; i <= _sLin.Length(); i++)
        {
            if (_sLin.Value(i) is WLine there && IsPointOnLine(middle, there, Math.Max(tolTangency, Math.Min(deflection, 0.02 * LengthOf(there)))))
            {
                return false;
            }
        }
        _sLin.Append(line);
        _empt = false;
        return true;
    }

    // Ends a walked line on the end of a line already there, where it stops a hair from it: where the surfaces are tangent, as
    // where the two ellipses of two equal tubes cross, a walk stops where it can, 6e-5 from the next one's end, and the two
    // pieces would have a vertex each and not join. Points nearer that end than twice the gap are dropped, so the line doesn't
    // turn back
    private void EndOnKnownEnds(LineOn2S line, ReadOnlySpan<double> from, double tolerance)
    {
        double length = 0;
        for (int i = 2; i <= line.PointCount; i++)
        {
            length += line.Value(i - 1).Value().DistanceTo(line.Value(i).Value());
        }
        Span<double> here = stackalloc double[4], there = stackalloc double[4];
        foreach (bool atFirst in (ReadOnlySpan<bool>)[true, false])
        {
            if (line.PointCount < 3)
            {
                return;
            }
            PntOn2S end = line.Value(atFirst ? 1 : line.PointCount);
            end.Parameters(out here[0], out here[1], out here[2], out here[3]);
            if (Math.Abs(here[0] - from[0]) + Math.Abs(here[1] - from[1]) + Math.Abs(here[2] - from[2]) + Math.Abs(here[3] - from[3])
                <= global::Kerf.Engine.Foundation.Precision.PConfusion())
            {
                continue; // the start, on the seam, which is exact
            }
            PntOn2S? known = null;
            double gap = double.MaxValue;
            for (int i = 1; i <= _sLin.Length(); i++)
            {
                if (_sLin.Value(i) is not WLine other)
                {
                    continue;
                }
                double near = Math.Max(100 * tolerance, 1e-3 * Math.Min(length, LengthOf(other)));
                foreach (int e in (ReadOnlySpan<int>)[1, other.NbPnts()])
                {
                    PntOn2S point = other.Point(e);
                    double off = point.Value().DistanceTo(end.Value());
                    if (off > near || off >= gap)
                    {
                        continue;
                    }
                    // On this side of the seams, not across one
                    point.Parameters(out there[0], out there[1], out there[2], out there[3]);
                    if (SameSide(line, there, here))
                    {
                        known = point;
                        gap = off;
                    }
                }
            }
            if (known is not { } stop || gap == 0)
            {
                continue;
            }
            while (line.PointCount >= 3 && line.Value(atFirst ? 1 : line.PointCount).Value().DistanceTo(stop.Value()) <= 2 * gap)
            {
                line.RemovePoint(atFirst ? 1 : line.PointCount);
            }
            if (atFirst)
            {
                line.InsertBefore(1, stop);
            }
            else
            {
                line.Add(stop);
            }
        }
    }

    // Whether two points' parameters differ by less than the line's own spread of them, so no seam lies between
    private static bool SameSide(LineOn2S line, ReadOnlySpan<double> one, ReadOnlySpan<double> other)
    {
        Span<double> low = [double.MaxValue, double.MaxValue, double.MaxValue, double.MaxValue], high = [double.MinValue, double.MinValue, double.MinValue, double.MinValue];
        Span<double> at = stackalloc double[4];
        for (int i = 1; i <= line.PointCount; i++)
        {
            line.Value(i).Parameters(out at[0], out at[1], out at[2], out at[3]);
            for (int k = 0; k < 4; k++)
            {
                low[k] = Math.Min(low[k], at[k]);
                high[k] = Math.Max(high[k], at[k]);
            }
        }
        for (int k = 0; k < 4; k++)
        {
            if (Math.Abs(one[k] - other[k]) > 0.1 * (high[k] - low[k]) + global::Kerf.Engine.Foundation.Precision.PConfusion())
            {
                return false;
            }
        }
        return true;
    }

    // A walk goes both ways from its start; from a start on a seam the line leaves one way only, and the walk could go that way
    // twice, back over itself (293 points for 147). Where the walk leaves its start the same way on both sides, one is kept
    private static void KeepOneArm(LineOn2S line, ReadOnlySpan<double> from)
    {
        int at = 0;
        double nearest = double.MaxValue;
        Span<double> here = stackalloc double[4];
        for (int i = 1; i <= line.PointCount; i++)
        {
            line.Value(i).Parameters(out here[0], out here[1], out here[2], out here[3]);
            double off = Math.Abs(here[0] - from[0]) + Math.Abs(here[1] - from[1]) + Math.Abs(here[2] - from[2]) + Math.Abs(here[3] - from[3]);
            if (off < nearest)
            {
                nearest = off;
                at = i;
            }
        }
        if (at <= 1 || at >= line.PointCount)
        {
            return;
        }
        Point3D start = line.Value(at).Value();
        if ((line.Value(at - 1).Value() - start).Dot(line.Value(at + 1).Value() - start) <= 0)
        {
            return;
        }
        bool first = at > line.PointCount / 2;
        for (int i = line.PointCount; i >= 1; i--)
        {
            if (first ? i > at : i < at)
            {
                line.RemovePoint(i);
            }
        }
    }
}
