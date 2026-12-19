// Kerf: the crossings of a classifier's ray with a B-spline or Bézier face, found by the hulls of the surface's poles, so
// that none is missed (not a port of an OCCT file; Swarf's request 43).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Conversion;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Classification;

/// <summary>
/// A B-spline or Bézier face's surface as Bézier patches, their poles placed and in homogeneous form, over the face's
/// parameter box: what <see cref="RayProof"/> reads to find where a line crosses the surface.
/// </summary>
/// <remarks>
/// A working object, made once for a face by its classifier's explorer and kept with it; it only reads the face.
/// </remarks>
internal sealed class SplinePatches
{
    /// <summary>
    /// A patch: its poles (x·w, y·w, z·w, w for each, the U index running slowest), its degrees and its range on the surface;
    /// and how many times its poles' rounding may have grown past a patch cut from the surface's own range (decision 96302:
    /// a patch carried on past it), by which every rounding guard that reads its poles is widened. 1 for any other patch.
    /// </summary>
    internal readonly record struct Patch(double[] Poles, int UDegree, int VDegree, double U0, double U1, double V0, double V1, double Growth = 1);

    private SplinePatches(Surface surface, Transform3D placement, bool reversed, Patch[] patches, bool carriedOn)
    {
        CarriedOn = carriedOn;
        Surface = surface;
        Placement = placement;
        Reversed = reversed;
        Patches = patches;
    }

    /// <summary>The face's surface, for points on it and its derivatives (in its own frame).</summary>
    public Surface Surface { get; }

    /// <summary>The face's placement.</summary>
    public Transform3D Placement { get; }

    /// <summary>True when the face is reversed: its material is on the side its surface's normal points to.</summary>
    public bool Reversed { get; }

    /// <summary>The patches.</summary>
    public Patch[] Patches { get; }

    /// <summary>
    /// Kerf (decision 96302): true where some patch was carried on past the surface's range: those lie outside the hull of
    /// the surface's own poles, which <see cref="RayProof.MayCross(in Face, in Line3D, double, double)"/> reads, so a line's
    /// reach must be asked of the patches' (<see cref="RayProof.MayCross(SplinePatches, in Line3D, double, double)"/>).
    /// </summary>
    public bool CarriedOn { get; }

    /// <summary>
    /// The face's surface as patches over its parameter box, or null where it isn't a B-spline or Bézier surface, an edge has
    /// no pcurve on it, or its box passes the surface's own range (other than by turns of a periodic surface, at most
    /// <see cref="MaxTurns"/>), or the surface can't be cut into patches there.
    /// </summary>
    public static SplinePatches? Of(in Face face)
    {
        Surface? surface = Tool.Surface(face, out Placement location);
        Surface? basis = surface is TrimmedSurface trimmed ? trimmed.BasisSurface : surface;
        // Kerf (decision 2748): nor where an edge has no pcurve, whose part of the face no range read from the others need
        // hold, and whose face no classifier reads rightly: no proof
        if (basis is not (BSplineSurface or BezierSurface) || BrepTools.HasUnreadEdge(face))
        {
            return null;
        }

        // The range the face's pcurves reach, past their own knots by rounding too: the proof needs every crossing covered
        BrepTools.ReachedUVBounds(face, out double u0, out double u1, out double v0, out double v1);
        basis.ParameterBounds(out double su0, out double su1, out double sv0, out double sv1);
        // A face's box may pass its surface's range by its pcurves' rounding. Kerf (decision 96301): on a periodic surface it
        // may pass by more, a turn other than the first (a face across the seam: a cleaned loft's merged faces, on trimmed
        // surfaces from 0.62 to 1.38 of a period 1); the box is then cut at the turns, each piece made into patches on the
        // surface's own range and placed back on the face's by the period, which the surface evaluates at as well
        double slackU = 1e-9 * (Math.Abs(su0) + Math.Abs(su1) + 1), slackV = 1e-9 * (Math.Abs(sv0) + Math.Abs(sv1) + 1);
        if (!(u1 > u0) || !(v1 > v0)
            || Turns(u0, u1, su0, su1, slackU, basis.IsUPeriodic) is not { } uTurns
            || Turns(v0, v1, sv0, sv1, slackV, basis.IsVPeriodic) is not { } vTurns)
        {
            return null;
        }

        Transform3D trsf = location.Transform;
        var patches = new List<Patch>();
        try
        {
            foreach ((double a, double b, double uShift, double uBefore, double uAfter) in uTurns)
            {
                foreach ((double c, double d, double vShift, double vBefore, double vAfter) in vTurns)
                {
                    int first = patches.Count;
                    if (basis is BSplineSurface bspline)
                    {
                        var converter = new BSplineSurfaceToBezierSurface(bspline, a, b, c, d, global::Kerf.Engine.Foundation.Precision.PConfusion());
                        var uKnots = new NCollection_Array1<double>(1, converter.UPatchCount + 1);
                        var vKnots = new NCollection_Array1<double>(1, converter.VPatchCount + 1);
                        converter.UKnots(uKnots);
                        converter.VKnots(vKnots);
                        for (int i = 1; i <= converter.UPatchCount; i++)
                        {
                            for (int j = 1; j <= converter.VPatchCount; j++)
                            {
                                patches.Add(Homogeneous(converter.Patch(i, j), trsf, uKnots[i] + uShift, uKnots[i + 1] + uShift,
                                    vKnots[j] + vShift, vKnots[j + 1] + vShift));
                            }
                        }
                    }
                    else
                    {
                        // A Bézier surface is one patch on [0, 1] x [0, 1], cut down to the face's box (never periodic)
                        Patch whole = Homogeneous((BezierSurface)basis, trsf, 0, 1, 0, 1);
                        patches.Add(Restricted(whole, a, b, c, d));
                    }

                    if (uBefore > 0 || uAfter > 0 || vBefore > 0 || vAfter > 0)
                    {
                        for (int k = first; k < patches.Count; k++)
                        {
                            if (Extended(patches[k], a, b, c, d, uBefore, uAfter, vBefore, vAfter) is not { } extended)
                            {
                                return null;
                            }

                            patches[k] = extended;
                        }
                    }
                }
            }
        }
        catch (global::Kerf.Engine.Foundation.FailureException)
        {
            return null;
        }

        bool carriedOn = uTurns.Any(t => t.Before > 0 || t.After > 0) || vTurns.Any(t => t.Before > 0 || t.After > 0);
        return new SplinePatches(basis, trsf, face.Orientation == Orientation.Reversed, [.. patches], carriedOn);
    }

    /// <summary>
    /// Kerf (decision 96302): true where the face is a B-spline or Bézier face whose box passes its surface's range past the
    /// rounding slack along a parameter that isn't periodic: its patches would be carried on there. Read from the pcurves'
    /// reach, without cutting the surface into patches.
    /// </summary>
    public static bool ReachesPast(in Face face)
    {
        Surface? surface = Tool.Surface(face, out _);
        Surface? basis = surface is TrimmedSurface trimmed ? trimmed.BasisSurface : surface;
        if (basis is not (BSplineSurface or BezierSurface))
        {
            return false;
        }

        BrepTools.ReachedUVBounds(face, out double u0, out double u1, out double v0, out double v1);
        basis.ParameterBounds(out double su0, out double su1, out double sv0, out double sv1);
        double slackU = 1e-9 * (Math.Abs(su0) + Math.Abs(su1) + 1), slackV = 1e-9 * (Math.Abs(sv0) + Math.Abs(sv1) + 1);
        return (!basis.IsUPeriodic && (u0 < su0 - slackU || u1 > su1 + slackU)) || (!basis.IsVPeriodic && (v0 < sv0 - slackV || v1 > sv1 + slackV));
    }

    // Most turns of a periodic surface a face's box is cut into; a box wider is no face's, and has no proof
    private const int MaxTurns = 4;

    // Kerf (decision 96301): the face's range [lo, hi] on the surface's [s0, s1] as pieces inside [s0, s1], each with the
    // shift that places it back: one piece, unshifted, where the range is inside the surface's (past it by the slack only,
    // which is clamped); on a periodic surface, a piece for each turn the range reaches, slivers of the slack or less
    // dropped (a seam's rounding); null where the range passes a surface that isn't periodic, or reaches more turns than
    // MaxTurns
    private static List<(double Lo, double Hi, double Shift, double Before, double After)>? Turns(double lo, double hi, double s0, double s1,
        double slack, bool periodic)
    {
        if (lo >= s0 - slack && hi <= s1 + slack)
        {
            return [(Math.Max(lo, s0), Math.Min(hi, s1), 0, 0, 0)];
        }

        if (!double.IsFinite(lo) || !double.IsFinite(hi))
        {
            return null;
        }

        // Kerf (decision 96302): past a surface that isn't periodic, the face's box reaches where the surface is evaluated
        // by its end spans' polynomials carried on (as its intersector and the classifier's 2D tests evaluate it there);
        // the end patches are carried on as far, by the caller (Extended), and the proof asks their poles' reach where the
        // face reaches past (MayCross of the patches). Within the face's range only
        if (!periodic)
        {
            double a = Math.Max(lo, s0), b = Math.Min(hi, s1);
            return b > a ? [(a, b, 0, Math.Max(0, s0 - lo), Math.Max(0, hi - s1))] : null;
        }

        double period = s1 - s0;
        if (!(period > 0) || (hi - lo) > MaxTurns * period)
        {
            return null;
        }

        var pieces = new List<(double, double, double, double, double)>();
        for (double k = Math.Floor((lo - s0) / period); s0 + (k * period) < hi; k++)
        {
            double shift = k * period, a = Math.Max(lo, s0 + shift), b = Math.Min(hi, s1 + shift);
            if (b - a > slack)
            {
                pieces.Add((Math.Max(a - shift, s0), Math.Min(b - shift, s1), shift, 0, 0));
            }
        }

        return pieces.Count is > 0 and <= MaxTurns + 1 ? pieces : null;
    }

    // The most a carried-on patch's rounding may grow: de Casteljau's split at t outside [0, 1] weighs each step by |1 - t| +
    // |t| = 1 + 2r (r how far past, in widths of the patch), so after n steps the poles' rounding is at most (1 + 2r)^n
    // times theirs; past 2^16 (about 1e-11 of the poles' size) no patches
    private const double MostGrowth = 65536;

    // Kerf (decision 96302): a patch at an end of [a, b] x [c, d] carried on past it, by its own polynomial (de Casteljau's
    // split outside [0, 1]), as far as the face's box reaches, its Growth the bound (1 + 2r)^degree on how much its poles'
    // rounding grew, each way it was carried; null where that passes MostGrowth, or a weight comes to 0 or less
    private static Patch? Extended(Patch patch, double a, double b, double c, double d, double uBefore, double uAfter, double vBefore, double vAfter)
    {
        // A patch is at an end where its side is the piece's, to the rounding of the knots the converter cut it at
        double du = patch.U1 - patch.U0, dv = patch.V1 - patch.V0;
        double eu = 1e-12 * (Math.Abs(a) + Math.Abs(b) + 1), ev = 1e-12 * (Math.Abs(c) + Math.Abs(d) + 1);
        bool low = uBefore > 0 && patch.U0 <= a + eu, high = uAfter > 0 && patch.U1 >= b - eu;
        bool below = vBefore > 0 && patch.V0 <= c + ev, above = vAfter > 0 && patch.V1 >= d - ev;
        double growth = 1;
        foreach ((bool carried, double past, double width, int degree) in new[]
                 { (low, uBefore, du, patch.UDegree), (high, uAfter, du, patch.UDegree), (below, vBefore, dv, patch.VDegree), (above, vAfter, dv, patch.VDegree) })
        {
            if (carried)
            {
                growth *= Math.Pow(1 + (2 * past / width), degree);
            }
        }

        if (!(growth <= MostGrowth))
        {
            return null;
        }

        if (low)
        {
            patch = RayProof.Split(patch, true, -uBefore / du).High;
        }

        if (high)
        {
            patch = RayProof.Split(patch, true, (patch.U1 + uAfter - patch.U0) / (patch.U1 - patch.U0)).Low;
        }

        if (below)
        {
            patch = RayProof.Split(patch, false, -vBefore / dv).High;
        }

        if (above)
        {
            patch = RayProof.Split(patch, false, (patch.V1 + vAfter - patch.V0) / (patch.V1 - patch.V0)).Low;
        }

        // Carried on, a rational patch's weights may reach 0 or below, where its points leave the hull of its poles, which
        // the proof and the Boolean's cones (SectionPieces) stand on: no patches then
        for (int k = 3; k < patch.Poles.Length; k += 4)
        {
            if (!(patch.Poles[k] > 0))
            {
                return null;
            }
        }

        return patch with { Growth = patch.Growth * growth };
    }

    private static Patch Homogeneous(BezierSurface bezier, in Transform3D trsf, double u0, double u1, double v0, double v1)
    {
        NCollection_Array2<Point3D> poles = bezier.InternalPoles();
        bool rational = bezier.IsURational || bezier.IsVRational;
        NCollection_Array2<double>? weights = rational ? bezier.InternalWeightsArray() : null;
        int nu = poles.ColLength(), nv = poles.RowLength();
        var h = new double[nu * nv * 4];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                Point3D p = poles[poles.LowerRow() + i, poles.LowerCol() + j].Transformed(trsf);
                double w = weights is null ? 1.0 : weights[weights.LowerRow() + i, weights.LowerCol() + j];
                int k = ((i * nv) + j) * 4;
                h[k] = p.X * w;
                h[k + 1] = p.Y * w;
                h[k + 2] = p.Z * w;
                h[k + 3] = w;
            }
        }

        return new Patch(h, nu - 1, nv - 1, u0, u1, v0, v1);
    }

    // The part of a patch over [a, b] x [c, d], inside its own range
    private static Patch Restricted(Patch patch, double a, double b, double c, double d)
    {
        if (a > patch.U0)
        {
            patch = RayProof.Split(patch, true, (a - patch.U0) / (patch.U1 - patch.U0)).High;
        }

        if (b < patch.U1)
        {
            patch = RayProof.Split(patch, true, (b - patch.U0) / (patch.U1 - patch.U0)).Low;
        }

        if (c > patch.V0)
        {
            patch = RayProof.Split(patch, false, (c - patch.V0) / (patch.V1 - patch.V0)).High;
        }

        if (d < patch.V1)
        {
            patch = RayProof.Split(patch, false, (d - patch.V0) / (patch.V1 - patch.V0)).Low;
        }

        return patch;
    }
}

/// <summary>
/// Where a line crosses a B-spline or Bézier surface over a range of the line's parameter, found without missing any: the
/// surface's Bézier patches are halved until each is either clear of the line or shown to hold at most one crossing, which
/// Newton's method then finds. Swarf's request 43: the face intersectors a solid classifier reads find a line's crossings
/// from a polyhedron of each face, and miss one where the line grazes a thin face (a thread's flank, at 5°), so a point a
/// hundredth of a millimetre into a thread's groove read IN.
/// </summary>
/// <remarks>
/// <para>
/// Why it misses none: a Bézier patch with positive weights lies in the hull of its poles, so inside their box measured
/// across the line and along it; a patch whose box doesn't reach the line within the range holds no crossing. A crossing is
/// where the patch, seen along the line, covers the line's point: the map (u, v) to the patch's point seen so. The
/// derivatives of the map's numerators over the patch are inside the boxes of their own control points (differences of the
/// poles), so the Jacobian determinant is inside an interval worked out from them; where that interval excludes 0, the map
/// is one to one on the patch (the mean value theorem, row by row), so the patch holds at most one crossing, and Newton's
/// method from its middle finds it or the patch is halved again. Halving shrinks the boxes towards the surface, so a line
/// that passes clear is shown clear, and one that crosses is shown to cross once.
/// </para>
/// <para>
/// What it can't settle: a line tangent to the surface, or lying in it, never gives a patch shown to cross once, nor one
/// shown clear; after <see cref="MaxDepth"/> halvings, or <see cref="Budget"/> patches, the range is unproved, and the
/// classifier takes another line.
/// </para>
/// </remarks>
internal static class RayProof
{
    /// <summary>What a search found.</summary>
    internal enum Outcome
    {
        /// <summary>Every crossing in the range was found (perhaps none).</summary>
        Proved,

        /// <summary>The range couldn't be settled: the line may touch the surface.</summary>
        Unproved,

        /// <summary>The work allowed for the point, all its lines together, ran out: the point is undecided.</summary>
        Exhausted,
    }

    /// <summary>A crossing: the line's parameter there, the surface's, and whether the line leaves the material.</summary>
    internal readonly record struct Crossing(double W, double U, double V, bool Leaving);

    // The unit in the last place of 1
    private const double Eps = 2.220446049250313e-16;

    // Halvings of a patch, in U and V together, before the range is unproved
    private const int MaxDepth = 48;

    // Patches looked at in one search before the range is unproved
    private const int Budget = 20000;

    // The searches whose range was unproved, and the patches searches looked at, on this thread: for the tests
    [ThreadStatic]
    internal static int s_unproved;

    [ThreadStatic]
    internal static int s_patches;

    /// <summary>For tests: every search on this thread is unproved, as where every line touches a surface.</summary>
    [ThreadStatic]
    internal static bool s_proveNothing;

    /// <summary>
    /// Kerf (decision 2702): true if the face's surface is a B-spline or Bézier surface (trimmed or not), the only faces
    /// <see cref="MayCross(in Face, in Line3D, double, double)"/> can be true for: the face index lists them for the classifier's proof.
    /// </summary>
    public static bool IsSpline(in Face face) => SplineSurface(face, out _) is BSplineSurface or BezierSurface;

    // The face's surface, unwrapped from a trimmed surface, and its placement
    private static Surface? SplineSurface(in Face face, out Placement location)
    {
        Surface? surface = Tool.Surface(face, out location);
        if (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }
        return surface;
    }

    /// <summary>
    /// False if the face's surface isn't a B-spline or Bézier surface, or the box of all its poles, seen along the line,
    /// keeps clear of the line over [<paramref name="from"/>, <paramref name="to"/>]: then no crossing is there. Read from
    /// the poles, without cutting the surface into patches.
    /// </summary>
    public static bool MayCross(in Face face, in Line3D line, double from, double to)
    {
        Surface? surface = SplineSurface(face, out Placement location);

        NCollection_Array2<Point3D> poles;
        if (surface is BSplineSurface bspline)
        {
            poles = bspline.InternalPoles();
        }
        else if (surface is BezierSurface bezier)
        {
            poles = bezier.InternalPoles();
        }
        else
        {
            return false;
        }

        var frame = new Frame(line, from, to);
        Transform3D trsf = location.Transform;
        bool moved = !location.IsIdentity;
        double aMin = double.MaxValue, aMax = double.MinValue, bMin = double.MaxValue, bMax = double.MinValue;
        double cMin = double.MaxValue, cMax = double.MinValue;
        double size = Math.Max(Math.Abs(frame.O.X), Math.Max(Math.Abs(frame.O.Y), Math.Abs(frame.O.Z)));
        for (int i = poles.LowerRow(); i <= poles.UpperRow(); i++)
        {
            for (int j = poles.LowerCol(); j <= poles.UpperCol(); j++)
            {
                Point3D pole = moved ? poles[i, j].Transformed(trsf) : poles[i, j];
                var p = new Vector3D(pole.X - frame.O.X, pole.Y - frame.O.Y, pole.Z - frame.O.Z);
                double a = p.Dot(frame.E1), b = p.Dot(frame.E2), c = p.Dot(frame.D);
                aMin = Math.Min(aMin, a);
                aMax = Math.Max(aMax, a);
                bMin = Math.Min(bMin, b);
                bMax = Math.Max(bMax, b);
                cMin = Math.Min(cMin, c);
                cMax = Math.Max(cMax, c);
                size = Math.Max(size, Math.Max(Math.Abs(pole.X), Math.Max(Math.Abs(pole.Y), Math.Abs(pole.Z))));
            }
        }

        // The rounding of the coordinates, absolute, as the patches' boxes are widened
        double reach = 1e-12 * (1 + size);
        return !(aMin > reach || aMax < -reach || bMin > reach || bMax < -reach || cMin > to + reach || cMax < from - reach);
    }

    /// <summary>
    /// Kerf (decision 96302): false if the box of all the patches' poles, seen along the line, keeps clear of it over
    /// [<paramref name="from"/>, <paramref name="to"/>]: for a face whose patches were carried on past its surface's range,
    /// which lie outside the hull of the surface's own poles.
    /// </summary>
    public static bool MayCross(SplinePatches patches, in Line3D line, double from, double to)
    {
        var frame = new Frame(line, from, to);
        double aMin = double.MaxValue, aMax = double.MinValue, bMin = double.MaxValue, bMax = double.MinValue;
        double cMin = double.MaxValue, cMax = double.MinValue, growth = 1;
        double size = Math.Max(Math.Abs(frame.O.X), Math.Max(Math.Abs(frame.O.Y), Math.Abs(frame.O.Z)));
        foreach (SplinePatches.Patch patch in patches.Patches)
        {
            growth = Math.Max(growth, patch.Growth);
            double[] h = patch.Poles;
            for (int k = 0; k < h.Length; k += 4)
            {
                double w = h[k + 3];
                if (!(w > 0))
                {
                    return true;
                }

                var p = new Vector3D((h[k] / w) - frame.O.X, (h[k + 1] / w) - frame.O.Y, (h[k + 2] / w) - frame.O.Z);
                double a = p.Dot(frame.E1), b = p.Dot(frame.E2), c = p.Dot(frame.D);
                (aMin, aMax, bMin, bMax, cMin, cMax) = (Math.Min(aMin, a), Math.Max(aMax, a), Math.Min(bMin, b), Math.Max(bMax, b), Math.Min(cMin, c), Math.Max(cMax, c));
                size = Math.Max(size, Math.Max(Math.Abs(h[k] / w), Math.Max(Math.Abs(h[k + 1] / w), Math.Abs(h[k + 2] / w))));
            }
        }

        double reach = 1e-12 * (1 + size) * growth;
        return !(aMin > reach || aMax < -reach || bMin > reach || bMax < -reach || cMin > to + reach || cMax < from - reach);
    }

    /// <summary>
    /// Adds to <paramref name="found"/> each crossing of the line with the surface of <paramref name="patches"/> whose
    /// parameter on the line is in [<paramref name="from"/>, <paramref name="to"/>], each once (on the surface, not
    /// necessarily on the face: the caller classifies its (u, v) in the face).
    /// </summary>
    public static Outcome Crossings(SplinePatches patches, in Line3D line, double from, double to, List<Crossing> found)
    {
        int budget = int.MaxValue;
        return Crossings(patches, line, from, to, found, ref budget);
    }

    /// <summary>
    /// As the other <c>Crossings</c>, <paramref name="budget"/> being the patches the point's searches may still look at, all
    /// its lines together: each patch looked at takes one, and where none is left the outcome is
    /// <see cref="Outcome.Exhausted"/>.
    /// </summary>
    public static Outcome Crossings(SplinePatches patches, in Line3D line, double from, double to, List<Crossing> found, ref int budget)
    {
        if (s_proveNothing)
        {
            s_unproved++;
            return Outcome.Unproved;
        }

        var frame = new Frame(line, from, to);
        int visited = 0;
        int before = found.Count;
        foreach (SplinePatches.Patch patch in patches.Patches)
        {
            if (!Search(patches, patch, frame, 0, ref visited, ref budget, found, before))
            {
                if (budget <= 0)
                {
                    return Outcome.Exhausted;
                }

                s_unproved++;
                return Outcome.Unproved;
            }
        }

        return Outcome.Proved;
    }

    // The line's frame: its point, its direction and two across it, and the range along it
    private readonly struct Frame
    {
        public readonly Point3D O;
        public readonly Vector3D D, E1, E2;
        public readonly double From, To;

        public Frame(in Line3D line, double from, double to)
        {
            O = line.Origin;
            D = new Vector3D(line.Direction);
            E1 = D.Cross(Math.Abs(D.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Normalized();
            E2 = D.Cross(E1);
            From = from;
            To = to;
        }
    }

    private static bool Search(SplinePatches surface, in SplinePatches.Patch patch, in Frame frame, int depth, ref int visited,
                               ref int budget, List<Crossing> found, int firstFound)
    {
        s_patches++;
        if (++visited > Budget || --budget < 0)
        {
            return false;
        }

        // Kerf (decision 97201): a point's search may look at up to 200,000 patches; the caller's cancellation is honoured
        // every 256 of them
        if ((visited & 255) == 0)
        {
            Cancellation.ThrowIfRequested();
        }

        int nu = patch.UDegree + 1, nv = patch.VDegree + 1, n = nu * nv;
        double[] h = patch.Poles;
        // Each pole across the line (a, b) and along it (c)
        Span<double> a = n <= 64 ? stackalloc double[n] : new double[n];
        Span<double> b = n <= 64 ? stackalloc double[n] : new double[n];
        double aMin = double.MaxValue, aMax = double.MinValue, bMin = double.MaxValue, bMax = double.MinValue;
        double cMin = double.MaxValue, cMax = double.MinValue;
        // The size of the numbers the poles and the line's point are held in: their rounding is relative to it, not to the
        // distance from the line's point (far from the origin, a patch near the point is still held in large numbers)
        double size = Math.Max(Math.Abs(frame.O.X), Math.Max(Math.Abs(frame.O.Y), Math.Abs(frame.O.Z))), weight = 0;
        bool rational = false;
        double w0 = h[3];
        for (int k = 0; k < n; k++)
        {
            double w = h[(4 * k) + 3];
            if (!(w > 0))
            {
                return false;
            }

            rational |= w != w0;
            var p = new Vector3D((h[4 * k] / w) - frame.O.X, (h[(4 * k) + 1] / w) - frame.O.Y, (h[(4 * k) + 2] / w) - frame.O.Z);
            a[k] = p.Dot(frame.E1);
            b[k] = p.Dot(frame.E2);
            double c = p.Dot(frame.D);
            aMin = Math.Min(aMin, a[k]);
            aMax = Math.Max(aMax, a[k]);
            bMin = Math.Min(bMin, b[k]);
            bMax = Math.Max(bMax, b[k]);
            cMin = Math.Min(cMin, c);
            cMax = Math.Max(cMax, c);
            size = Math.Max(size, Math.Max(Math.Abs(h[4 * k] / w), Math.Max(Math.Abs(h[(4 * k) + 1] / w), Math.Abs(h[(4 * k) + 2] / w))));
            weight = Math.Max(weight, w);
        }

        // The rounding of the poles' sums over the halvings, and of their coordinates seen along the line, absolute: the box
        // is widened by it, and by its growth where the patch was carried on (decision 96302)
        double reach = 1e-12 * (1 + size) * patch.Growth;
        if (aMin > reach || aMax < -reach || bMin > reach || bMax < -reach || cMin > frame.To + reach || cMax < frame.From - reach)
        {
            return true;
        }

        if (OneToOne(h, a, b, nu, nv, rational, size, weight, patch.Growth))
        {
            if (Newton(surface, patch, frame, size, out Crossing crossing))
            {
                if (crossing.W >= frame.From && crossing.W <= frame.To)
                {
                    Add(found, firstFound, crossing);
                }

                return true;
            }
        }

        if (depth >= MaxDepth)
        {
            return false;
        }

        // Halved across its longer way, measured by its poles' rows
        bool alongU = patch.UDegree > 0 && (patch.VDegree == 0 || Spread(h, nu, nv, true) >= Spread(h, nu, nv, false));
        var (low, high) = Split(patch, alongU, 0.5);
        return Search(surface, low, frame, depth + 1, ref visited, ref budget, found, firstFound)
               && Search(surface, high, frame, depth + 1, ref visited, ref budget, found, firstFound);
    }

    // A crossing found twice (on two patches' common side) is added once
    private static void Add(List<Crossing> found, int first, in Crossing crossing)
    {
        for (int i = first; i < found.Count; i++)
        {
            if (Math.Abs(found[i].W - crossing.W) <= 1e-9 * (1 + Math.Abs(crossing.W)))
            {
                return;
            }
        }

        found.Add(crossing);
    }

    // The largest distance between neighbouring poles along U (or V)
    private static double Spread(double[] h, int nu, int nv, bool alongU)
    {
        double most = 0;
        int steps = alongU ? nu - 1 : nv - 1, rows = alongU ? nv : nu;
        for (int r = 0; r < rows; r++)
        {
            double length = 0;
            for (int s = 0; s < steps; s++)
            {
                int k1 = alongU ? (s * nv) + r : (r * nv) + s;
                int k2 = alongU ? ((s + 1) * nv) + r : (r * nv) + s + 1;
                double x = (h[4 * k2] / h[(4 * k2) + 3]) - (h[4 * k1] / h[(4 * k1) + 3]);
                double y = (h[(4 * k2) + 1] / h[(4 * k2) + 3]) - (h[(4 * k1) + 1] / h[(4 * k1) + 3]);
                double z = (h[(4 * k2) + 2] / h[(4 * k2) + 3]) - (h[(4 * k1) + 2] / h[(4 * k1) + 3]);
                length += Math.Sqrt((x * x) + (y * y) + (z * z));
            }

            most = Math.Max(most, length);
        }

        return most;
    }

    // Whether the map from the patch's (u, v) to its point seen along the line is one to one: its Jacobian determinant's
    // interval, from the boxes of the numerators' and their derivatives' control points, excludes 0. The point seen so is
    // (A / W, B / W), A and B the homogeneous poles' coordinates across the line; a row's derivative is (A' W - A W') / W²,
    // and W² > 0 scales a row without changing whether the matrix is singular. Each derivative's control points are the
    // differences of neighbouring poles (times the degree, which scales both terms of the determinant alike, so is left out)
    private static bool OneToOne(double[] h, ReadOnlySpan<double> a, ReadOnlySpan<double> b, int nu, int nv, bool rational, double size,
                                 double weight, double growth)
    {
        if (nu < 2 || nv < 2)
        {
            return false;
        }

        // The numerators' poles: A = a·w, B = b·w, W = w
        int n = nu * nv;
        Span<double> ah = n <= 64 ? stackalloc double[n] : new double[n];
        Span<double> bh = n <= 64 ? stackalloc double[n] : new double[n];
        for (int k = 0; k < n; k++)
        {
            double w = h[(4 * k) + 3];
            ah[k] = a[k] * w;
            bh[k] = b[k] * w;
        }

        // Each coefficient's rounding, absolute: of a coordinate held in numbers of `size`, times its weight, over the halvings;
        // a weight's own over the halvings. Each interval is widened by it, and each product and difference by its own rounding
        double slack = 64 * Eps * (1 + size) * weight * growth, slackW = 64 * Eps * weight * growth;
        Interval au = Differences(ah, nu, nv, true).Widened(2 * slack), av = Differences(ah, nu, nv, false).Widened(2 * slack);
        Interval bu = Differences(bh, nu, nv, true).Widened(2 * slack), bv = Differences(bh, nu, nv, false).Widened(2 * slack);
        Interval det;
        if (!rational)
        {
            det = (au * bv) - (av * bu);
        }
        else
        {
            Span<double> wh = n <= 64 ? stackalloc double[n] : new double[n];
            for (int k = 0; k < n; k++)
            {
                wh[k] = h[(4 * k) + 3];
            }

            Interval aa = Interval.Of(ah).Widened(slack), bb = Interval.Of(bh).Widened(slack), ww = Interval.Of(wh).Widened(slackW);
            Interval wu = Differences(wh, nu, nv, true).Widened(2 * slackW), wv = Differences(wh, nu, nv, false).Widened(2 * slackW);
            Interval rowAu = (au * ww) - (aa * wu), rowAv = (av * ww) - (aa * wv);
            Interval rowBu = (bu * ww) - (bb * wu), rowBv = (bv * ww) - (bb * wv);
            det = (rowAu * rowBv) - (rowAv * rowBu);
        }

        return det.Low > 0 || det.High < 0;
    }

    // The box of the control points of a polynomial's derivative along U (or V): the differences of neighbouring coefficients
    private static Interval Differences(ReadOnlySpan<double> f, int nu, int nv, bool alongU)
    {
        double low = double.MaxValue, high = double.MinValue;
        for (int i = 0; i < (alongU ? nu - 1 : nu); i++)
        {
            for (int j = 0; j < (alongU ? nv : nv - 1); j++)
            {
                double d = alongU ? f[((i + 1) * nv) + j] - f[(i * nv) + j] : f[(i * nv) + j + 1] - f[(i * nv) + j];
                low = Math.Min(low, d);
                high = Math.Max(high, d);
            }
        }

        return new Interval(low, high);
    }

    private readonly record struct Interval(double Low, double High)
    {
        public static Interval Of(ReadOnlySpan<double> values)
        {
            double low = double.MaxValue, high = double.MinValue;
            foreach (double v in values)
            {
                low = Math.Min(low, v);
                high = Math.Max(high, v);
            }

            return new Interval(low, high);
        }

        // Widened outwards by an absolute amount
        public Interval Widened(double by) => new(Low - by, High + by);

        // Each result widened by its own rounding, a few units in the last place of the largest of its ends
        private Interval Rounded() => Widened(4 * Eps * Math.Max(Math.Abs(Low), Math.Abs(High)));

        public static Interval operator *(Interval x, Interval y)
        {
            double p1 = x.Low * y.Low, p2 = x.Low * y.High, p3 = x.High * y.Low, p4 = x.High * y.High;
            return new Interval(Math.Min(Math.Min(p1, p2), Math.Min(p3, p4)), Math.Max(Math.Max(p1, p2), Math.Max(p3, p4))).Rounded();
        }

        public static Interval operator -(Interval x, Interval y) => new Interval(x.Low - y.High, x.High - y.Low).Rounded();
    }

    // Newton's method on the patch, from its middle, for the point the line passes through: true with the crossing if it
    // converges on the patch (to a hair past its sides, where a neighbour's crossing is found by both)
    private static bool Newton(SplinePatches surface, in SplinePatches.Patch patch, in Frame frame, double size, out Crossing crossing)
    {
        crossing = default;
        double u = 0.5 * (patch.U0 + patch.U1), v = 0.5 * (patch.V0 + patch.V1);
        double du = patch.U1 - patch.U0, dv = patch.V1 - patch.V0;
        double hairU = 1e-9 * du, hairV = 1e-9 * dv;
        // Close enough: the rounding of a point evaluated in numbers of `size`, a few hundred units in its last place
        double close = 1e-13 * (1 + size);
        for (int iteration = 0; iteration < 40; iteration++)
        {
            surface.Surface.D1(u, v, out Point3D p, out Vector3D su, out Vector3D sv);
            p = p.Transformed(surface.Placement);
            su = su.Transformed(surface.Placement);
            sv = sv.Transformed(surface.Placement);
            var r = new Vector3D(p.X - frame.O.X, p.Y - frame.O.Y, p.Z - frame.O.Z);
            double fa = r.Dot(frame.E1), fb = r.Dot(frame.E2);
            if (Math.Abs(fa) <= close && Math.Abs(fb) <= close)
            {
                // A hair past the sides: of the patch's width, and of the parameters the point's rounding leaves unsettled,
                // absolute, so a small patch far from the origin keeps a crossing on its side
                double settledU = hairU + (4 * close / Math.Max(su.Magnitude, double.Epsilon));
                double settledV = hairV + (4 * close / Math.Max(sv.Magnitude, double.Epsilon));
                if (u < patch.U0 - settledU || u > patch.U1 + settledU || v < patch.V0 - settledV || v > patch.V1 + settledV)
                {
                    return false;
                }

                Vector3D normal = su.Cross(sv);
                double along = normal.Dot(frame.D);
                // Leaving the material: along the outward normal, the surface's for a face forward, against it for one reversed
                crossing = new Crossing(r.Dot(frame.D), u, v, surface.Reversed ? along < 0 : along > 0);
                return true;
            }

            double j11 = su.Dot(frame.E1), j12 = sv.Dot(frame.E1), j21 = su.Dot(frame.E2), j22 = sv.Dot(frame.E2);
            double det = (j11 * j22) - (j12 * j21);
            if (det == 0 || !double.IsFinite(det))
            {
                return false;
            }

            double stepU = ((j22 * fa) - (j12 * fb)) / det, stepV = ((j11 * fb) - (j21 * fa)) / det;
            u -= stepU;
            v -= stepV;
            // Far off the patch, Newton's method is following another sheet of the surface
            if (!double.IsFinite(u) || !double.IsFinite(v) || u < patch.U0 - du || u > patch.U1 + du || v < patch.V0 - dv || v > patch.V1 + dv)
            {
                return false;
            }
        }

        return false;
    }

    /// <summary>The patch cut at <paramref name="t"/> (0 to 1) of its range along U (or V), by de Casteljau's steps on its homogeneous poles.</summary>
    internal static (SplinePatches.Patch Low, SplinePatches.Patch High) Split(in SplinePatches.Patch patch, bool alongU, double t)
    {
        int nu = patch.UDegree + 1, nv = patch.VDegree + 1;
        double[] h = patch.Poles;
        var low = new double[h.Length];
        var high = new double[h.Length];
        int count = alongU ? nu : nv, lines = alongU ? nv : nu;
        Span<double> work = stackalloc double[4 * 26];
        for (int line = 0; line < lines; line++)
        {
            int Index(int s) => alongU ? (s * nv) + line : (line * nv) + s;
            for (int s = 0; s < count; s++)
            {
                for (int c = 0; c < 4; c++)
                {
                    work[(4 * s) + c] = h[(4 * Index(s)) + c];
                }
            }

            for (int c = 0; c < 4; c++)
            {
                low[(4 * Index(0)) + c] = work[c];
                high[(4 * Index(count - 1)) + c] = work[(4 * (count - 1)) + c];
            }

            for (int level = 1; level < count; level++)
            {
                for (int s = 0; s < count - level; s++)
                {
                    for (int c = 0; c < 4; c++)
                    {
                        work[(4 * s) + c] = ((1 - t) * work[(4 * s) + c]) + (t * work[(4 * (s + 1)) + c]);
                    }
                }

                for (int c = 0; c < 4; c++)
                {
                    low[(4 * Index(level)) + c] = work[c];
                    high[(4 * Index(count - 1 - level)) + c] = work[(4 * (count - 1 - level)) + c];
                }
            }
        }

        double cut = alongU ? patch.U0 + (t * (patch.U1 - patch.U0)) : patch.V0 + (t * (patch.V1 - patch.V0));
        return alongU
            ? (patch with { Poles = low, U1 = cut }, patch with { Poles = high, U0 = cut })
            : (patch with { Poles = low, V1 = cut }, patch with { Poles = high, V0 = cut });
    }
}
