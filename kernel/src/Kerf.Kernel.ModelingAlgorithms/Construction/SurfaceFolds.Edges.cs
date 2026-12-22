// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// Kerf (decision 82401, placeholder): where parts of a loft meet at an edge or a crease. The crossing test of
/// <see cref="SurfaceFolds"/> takes the height of one cell's surface above another's from the foot of a point on a smooth
/// stretch of one face, inside it. Where two parts touch at an edge (a corner of the section running along the loft, the
/// circle between two faces of a ruled loft, the ring a loft ends at, the section it closes at in a crease) the nearest
/// point of the other part is on that edge, where no such foot exists, and overlaps there built valid. Two tests, asked
/// once the others have found nothing:
/// <list type="bullet">
/// <item><see cref="Sides"/>: the two sheets that meet along a crease turning by more than a right angle, against each
/// other, right beside it, which the crossing test leaves out as neighbours.</item>
/// <item><see cref="Ridge"/>: the points of every edge between two faces, and of every seam, against the other parts
/// of the result near them, by a height that goes on across the edges of the part it is measured to
/// (<see cref="Probe"/>).</item>
/// </list>
/// </summary>
internal static partial class SurfaceFolds
{
    // The four sides of a face's parameter box
    private const int SideU0 = 0, SideU1 = 1, SideV0 = 2, SideV1 = 3;

    // What to do where parts overlap at an edge
    private const string EdgeAdvice =
        "Two parts of it press into each other there along an edge or a corner of a section: leave them more room, or turn "
        + "the sections so that the corner points elsewhere. ";

    // What to do where the sides cross beside a crease
    private const string SidesAdvice =
        "The surface comes back through itself right beside a sharp crease, as a smooth loft does where its first and last "
        + "sections, or two parts of one section, meet at a sharp angle: open the angle, or put the sections near it closer. ";

    /// <summary>What lies across a stretch of one side of a face: the edge along it, and the face past it where that
    /// face has a grid (the same face, past a seam), on which of its sides.</summary>
    private sealed record Beyond(Edge Edge, double Tolerance, Sampled? Other, int OtherSide, double Lo, double Hi);

    /// <summary>The crossing test's cells, kept for the tests that follow it.</summary>
    private sealed class CellSet
    {
        public Cell[]? All;
        public Box[]? Boxes;
        public Dictionary<(long, long, long), List<int>>? Hash;
        public double Longest;
        public Dictionary<Sampled, int> First { get; } = [];

        // How far the cell's surface strays from its triangles
        public double Sag(Sampled g, int i, int j) =>
            All is not null && First.TryGetValue(g, out int first) ? All[first + 2 * (i * g.CellsV + j)].Sag : 0;
    }

    // Which side of the face's box the edge runs along, and between which parameters along it; -1 where it runs along none
    private static int SideOf(in Edge edge, in Face face, Sampled g, out double lo, out double hi)
    {
        lo = hi = 0;
        if (Tool.CurveOnSurface(edge, face, out double first, out double last) is not { } curve)
        {
            return -1;
        }

        var a = curve.Value(first);
        var m = curve.Value(0.5 * (first + last));
        var b = curve.Value(last);
        double eu = 1e-6 * (g.U1 - g.U0), ev = 1e-6 * (g.V1 - g.V0);
        bool On(double x, double y, double z, double at, double within) => Math.Abs(x - at) <= within && Math.Abs(y - at) <= within && Math.Abs(z - at) <= within;
        int side = On(a.X, m.X, b.X, g.U0, eu) ? SideU0 : On(a.X, m.X, b.X, g.U1, eu) ? SideU1
            : On(a.Y, m.Y, b.Y, g.V0, ev) ? SideV0 : On(a.Y, m.Y, b.Y, g.V1, ev) ? SideV1 : -1;
        if (side < 0)
        {
            return -1;
        }

        (lo, hi) = side <= SideU1 ? (Math.Min(a.Y, b.Y), Math.Max(a.Y, b.Y)) : (Math.Min(a.X, b.X), Math.Max(a.X, b.X));
        return hi > lo ? side : -1;
    }

    // Fills each grid's sides with what lies across them
    private static void Join(List<Sampled> grids, List<Face> faces, List<List<Edge>> edgesOf)
    {
        var gridOf = new Dictionary<int, Sampled>();
        foreach (Sampled g in grids)
        {
            gridOf[g.Face] = g;
        }

        foreach (Sampled g in grids)
        {
            Face face = faces[g.Face - 1];
            List<Edge> own = edgesOf[g.Face - 1];
            for (int k = 0; k < own.Count; k++)
            {
                Edge edge = own[k];
                bool again = false;
                for (int before = 0; before < k && !again; before++)
                {
                    again = own[before].IsSame(edge);
                }

                if (again || Tool.Degenerated(edge) || SideOf(edge, face, g, out double lo, out double hi) is var side && side < 0)
                {
                    continue;
                }

                double tolerance = Tool.Tolerance(edge);
                if (Tool.IsClosed(edge, face))
                {
                    // A seam: the face itself, past its opposite side
                    g.Joins[side].Add(new Beyond(edge, tolerance, g, side ^ 1, lo, hi));
                    g.Joins[side ^ 1].Add(new Beyond(edge, tolerance, g, side, lo, hi));
                    continue;
                }

                Sampled? other = null;
                int otherSide = -1;
                for (int b = 0; b < edgesOf.Count && other is null; b++)
                {
                    if (b == g.Face - 1 || !edgesOf[b].Any(e => e.IsSame(edge)))
                    {
                        continue;
                    }

                    if (gridOf.TryGetValue(b + 1, out Sampled? past))
                    {
                        otherSide = SideOf(edge, faces[b], past, out _, out _);
                        other = otherSide < 0 ? null : past;
                    }

                    break;
                }

                g.Joins[side].Add(new Beyond(edge, tolerance, other, otherSide, lo, hi));
            }
        }
    }

    // A stretch of a face's surface: a box of its parameters, and which of the box's sides are the face's own (bits by side)
    private readonly record struct Patch(Sampled G, double U0, double U1, double V0, double V1, int Own)
    {
        public bool Holds(double u, double v) => u >= U0 && u <= U1 && v >= V0 && v <= V1;
    }

    // The cells from (i0, j0) to (i1, j1), out to the face's bounds where they are its first or last
    private static Patch Cells(Sampled g, int i0, int i1, int j0, int j1)
    {
        i0 = Math.Max(0, i0);
        j0 = Math.Max(0, j0);
        i1 = Math.Min(g.CellsU - 1, i1);
        j1 = Math.Min(g.CellsV - 1, j1);
        int own = (i0 == 0 ? 1 << SideU0 : 0) | (i1 == g.CellsU - 1 ? 1 << SideU1 : 0) | (j0 == 0 ? 1 << SideV0 : 0) | (j1 == g.CellsV - 1 ? 1 << SideV1 : 0);
        return new Patch(g,
            i0 == 0 ? g.U0 : g.U[i0 * Stride], i1 == g.CellsU - 1 ? g.U1 : g.U[Math.Min((i1 + 1) * Stride, g.U.Length - 1)],
            j0 == 0 ? g.V0 : g.V[j0 * Stride], j1 == g.CellsV - 1 ? g.V1 : g.V[Math.Min((j1 + 1) * Stride, g.V.Length - 1)], own);
    }

    // The cell a parameter falls in, along samples
    private static int CellAt(double[] samples, int cells, double t)
    {
        int lo = 0, hi = samples.Length - 1;
        while (hi - lo > 1)
        {
            int mid = (lo + hi) / 2;
            if (samples[mid] <= t)
            {
                lo = mid;
            }
            else
            {
                hi = mid;
            }
        }

        return Math.Min(lo / Stride, cells - 1);
    }

    // The cells beside a side of a face about a parameter along it: two deep, and one each way along
    private static Patch Beside(Sampled g, int side, double along)
    {
        if (side <= SideU1)
        {
            int j = CellAt(g.V, g.CellsV, along);
            return side == SideU0 ? Cells(g, 0, 1, j - 1, j + 1) : Cells(g, g.CellsU - 2, g.CellsU - 1, j - 1, j + 1);
        }

        int i = CellAt(g.U, g.CellsU, along);
        return side == SideV0 ? Cells(g, i - 1, i + 1, 0, 1) : Cells(g, i - 1, i + 1, g.CellsV - 2, g.CellsV - 1);
    }

    private enum Landed
    {
        Nowhere,
        Inside,
        OnSide,
    }

    /// <summary>
    /// The nearest point of the patch to q (in the surface's own frame), by Newton's method on the distance kept within
    /// the box: a step that would leave it stops at its bound, and goes on along the bound. <see cref="Landed.Inside"/>
    /// where it settles off the bounds, the foot of q there; <see cref="Landed.OnSide"/> where it settles on one bound
    /// that is the face's own, with q past it (<paramref name="side"/>); <see cref="Landed.Nowhere"/> where it settles on
    /// a bound that only ends the patch (the surface goes on, perhaps nearer), in a corner, or not at all.
    /// </summary>
    private static Landed Nearest(in Patch patch, Point3D q, ref double u, ref double v, out int side, out Point3D point, out Vector3D normal)
    {
        Surface surface = patch.G.Surface;
        side = -1;
        point = default;
        normal = default;
        double su = 1e-12 * (patch.U1 - patch.U0), sv = 1e-12 * (patch.V1 - patch.V0);
        double noise = 64 * 2.220446049250313e-16 * Math.Max(Math.Abs(q.X), Math.Max(Math.Abs(q.Y), Math.Abs(q.Z)));
        double wu = Math.Clamp(u, patch.U0, patch.U1), wv = Math.Clamp(v, patch.V0, patch.V1);
        bool settled = false;
        for (int k = 0; k < 40 && !settled; k++)
        {
            var d = surface.EvalD2(wu, wv);
            Vector3D r = new(q, d.Point);
            double gu = r.Dot(d.D1U), gv = r.Dot(d.D1V);
            bool heldU = wu <= patch.U0 && gu > 0 || wu >= patch.U1 && gu < 0, heldV = wv <= patch.V0 && gv > 0 || wv >= patch.V1 && gv < 0;
            double a = d.D1U.Dot(d.D1U) + r.Dot(d.D2U), b = d.D1U.Dot(d.D1V) + r.Dot(d.D2UV), c = d.D1V.Dot(d.D1V) + r.Dot(d.D2V);
            double du = 0, dv = 0;
            if (heldU && heldV)
            {
                break;
            }

            if (heldU)
            {
                if (!(c > 0))
                {
                    return Landed.Nowhere;
                }

                dv = -gv / c;
            }
            else if (heldV)
            {
                if (!(a > 0))
                {
                    return Landed.Nowhere;
                }

                du = -gu / a;
            }
            else
            {
                double det = a * c - b * b;
                if (!(a > 0) || !(det > 0))
                {
                    return Landed.Nowhere;
                }

                du = -(c * gu - b * gv) / det;
                dv = -(a * gv - b * gu) / det;
            }

            double nu = Math.Clamp(wu + du, patch.U0, patch.U1), nv = Math.Clamp(wv + dv, patch.V0, patch.V1);
            settled = Math.Abs(nu - wu) <= su && Math.Abs(nv - wv) <= sv || (d.D1U * (nu - wu) + d.D1V * (nv - wv)).Magnitude <= noise;
            (wu, wv) = (nu, nv);
        }

        if (!settled)
        {
            return Landed.Nowhere;
        }

        // Which bounds hold it: those it is on with the distance still falling past them
        surface.D1(wu, wv, out Point3D at, out Vector3D d1u, out Vector3D d1v);
        Vector3D back = new(q, at);
        double reach = back.Magnitude, hu = back.Dot(d1u), hv = back.Dot(d1v), lu = d1u.Magnitude, lv = d1v.Magnitude;
        int held = 0, count = 0;
        void Hold(bool on, int which)
        {
            if (on)
            {
                held = which;
                count++;
            }
        }

        Hold(wu <= patch.U0 && hu > 1e-9 * lu * reach, SideU0);
        Hold(wu >= patch.U1 && hu < -1e-9 * lu * reach, SideU1);
        Hold(wv <= patch.V0 && hv > 1e-9 * lv * reach, SideV0);
        Hold(wv >= patch.V1 && hv < -1e-9 * lv * reach, SideV1);
        if (count > 1 || count == 1 && (patch.Own & (1 << held)) == 0 || !Normal(surface, wu, wv, out point, out normal))
        {
            return Landed.Nowhere;
        }

        (u, v) = (wu, wv);
        side = count == 1 ? held : -1;
        return count == 1 ? Landed.OnSide : Landed.Inside;
    }

    // The parameter along a side of a face nearest a point (in the face's frame), by Newton's method from `along`, or from
    // the nearest of the grid's samples along the side where `along` is not a number; and how far the point is from it
    private static double AlongSide(Sampled g, int side, Point3D local, ref double along)
    {
        bool alongV = side <= SideU1;
        double at = side switch { SideU0 => g.U0, SideU1 => g.U1, SideV0 => g.V0, _ => g.V1 };
        double lo = alongV ? g.V0 : g.U0, hi = alongV ? g.V1 : g.U1;
        if (double.IsNaN(along))
        {
            double[] samples = alongV ? g.V : g.U;
            int fixedIndex = side is SideU0 or SideV0 ? 0 : (alongV ? g.U.Length : g.V.Length) - 1;
            double best = double.PositiveInfinity;
            for (int k = 0; k < samples.Length; k++)
            {
                double d = local.DistanceTo(alongV ? g.Points[fixedIndex, k] : g.Points[k, fixedIndex]);
                if (d < best)
                {
                    (best, along) = (d, samples[k]);
                }
            }
        }

        double t = Math.Clamp(along, lo, hi);
        for (int k = 0; k < 30; k++)
        {
            var d = alongV ? g.Surface.EvalD2(at, t) : g.Surface.EvalD2(t, at);
            Vector3D d1 = alongV ? d.D1V : d.D1U, d2 = alongV ? d.D2V : d.D2U, r = new(local, d.Point);
            double slope = r.Dot(d1), bend = d1.Dot(d1) + r.Dot(d2);
            if (!(bend > 0))
            {
                break;
            }

            double next = Math.Clamp(t - slope / bend, lo, hi);
            bool done = Math.Abs(next - t) <= 1e-13 * (hi - lo);
            t = next;
            if (done)
            {
                break;
            }
        }

        along = t;
        return local.DistanceTo(alongV ? g.Surface.Value(at, t) : g.Surface.Value(t, at));
    }

    // The point in the grid's own frame
    private static Point3D Local(Sampled g, Point3D placed) => g.Placement.IsIdentity ? placed : placed.Transformed(g.Placement.Transform.Inverted());

    private static Vector3D Placed(Sampled g, Vector3D v) => g.Placement.IsIdentity ? v : v.Transformed(g.Placement.Transform);

    // The stretch of a face's side a ridge is tested about: cells of the face within one of it across and along are its own
    private readonly record struct OwnCells(Sampled? G, int Side, int Along)
    {
        public bool Has(Sampled g, int i, int j) => Reaches(g, i, i, j, j);

        // Whether cells i0 to i1, j0 to j1 of the grid come within one cell of the ridge's point, across and along
        public bool Reaches(Sampled g, int i0, int i1, int j0, int j1)
        {
            if (!ReferenceEquals(g, G))
            {
                return false;
            }

            bool alongV = Side <= SideU1;
            int cross = Side switch { SideU0 => i0, SideU1 => g.CellsU - 1 - i1, SideV0 => j0, _ => g.CellsV - 1 - j1 };
            int a0 = alongV ? j0 : i0, a1 = alongV ? j1 : i1, cells = alongV ? g.CellsV : g.CellsU;
            int apart = Along < a0 ? a0 - Along : Along > a1 ? Along - a1 : 0;
            if (alongV ? g.ClosedV : g.ClosedU)
            {
                apart = Math.Min(apart, Math.Min(Math.Abs(Along + cells - a1), Math.Abs(a0 + cells - Along)));
            }

            return cross <= 1 && apart <= 1;
        }
    }

    /// <summary>
    /// The height of a point above a part of the result near a cell, out of the solid: its distance from the nearest
    /// point of the cell's face, over the cell and its neighbours, signed by the face's outward normal there. It goes on
    /// across the face's own sides (decision 82401, placeholder). Where the nearest point is on a side, the face past that
    /// side is asked, over its cells beside the edge: the nearer of the two answers stands; where both end on the edge
    /// the point is nearest the edge itself, outside the solid past an edge that sticks out and inside it past one that
    /// is sunk in. Where the nearest point is inside the face but in a cell beside a side, the face past the side is asked
    /// too, as it can fold back nearer. Null where it can't be told: the nearest point is on a bound that only ends the
    /// cells asked, the side has no face with a grid past it (an end's plane), or that face is the ridge's own beside
    /// the point the ridge is tested at.
    /// </summary>
    private sealed class Probe(Sampled on, Cell cell, OwnCells first, OwnCells second, double policy)
    {
        private readonly Patch _main = Cells(on, cell.I - 1, cell.I + 1, cell.J - 1, cell.J + 1);
        private double _u = 0.5 * (on.U[cell.I * Stride] + on.U[Math.Min((cell.I + 1) * Stride, on.U.Length - 1)]);
        private double _v = 0.5 * (on.V[cell.J * Stride] + on.V[Math.Min((cell.J + 1) * Stride, on.V.Length - 1)]);
        private readonly double[] _along = [double.NaN, double.NaN, double.NaN, double.NaN];

        // What the heights are told apart by: the policy's value, and the tolerances of the faces and edges asked
        public double Tolerance { get; private set; } = Math.Max(policy, on.Tolerance);

        // Where on the cell's face the last height's nearest point was
        public (double U, double V) Foot => (_u, _v);

        public Patch Main => _main;

        public double? At(Point3D placed)
        {
            Point3D q = Local(on, placed);
            Landed landed = Nearest(_main, q, ref _u, ref _v, out int side, out Point3D foot, out Vector3D normal);
            if (landed == Landed.Nowhere)
            {
                return null;
            }

            Vector3D up = new(foot, q);
            double height = up.Dot(normal) * on.Outward;
            if (landed == Landed.Inside)
            {
                // In a cell beside a side of the face: the face past it can come nearer
                double best = height;
                for (int s = 0; s < 4; s++)
                {
                    if ((_main.Own & (1 << s)) == 0 || on.Joins[s].Count == 0 || !BesideSide(s))
                    {
                        continue;
                    }

                    var (how, past, _, _) = Past(s, placed);
                    if (how == Landed.Inside && Math.Abs(past) < Math.Abs(best))
                    {
                        best = past;
                    }
                    else if (how == Landed.Nowhere && past < Math.Abs(best))
                    {
                        // Somewhere past the side the surface may come nearer than this, and it can't be told how
                        return null;
                    }
                }

                return best;
            }

            var (across, other, pastNormal, away) = Past(side, placed);
            if (across == Landed.Inside)
            {
                return other;
            }

            if (across != Landed.OnSide)
            {
                return null;
            }

            // Nearest the edge itself. Into the face from the edge, square to the edge; against the other face's normal
            // it tells an edge that sticks out (the other face falls away behind this one) from one sunk in
            on.Surface.D1(_u, _v, out _, out Vector3D d1u, out Vector3D d1v);
            Vector3D into = side switch { SideU0 => d1u, SideU1 => -d1u, SideV0 => d1v, _ => -d1v };
            Vector3D run = side <= SideU1 ? d1v : d1u;
            double length = run.Dot(run);
            if (length > 0)
            {
                into -= run * (into.Dot(run) / length);
            }

            into = Placed(on, into);
            double size = into.Magnitude;
            double turn = size > 0 ? into.Dot(pastNormal) / size : 0;
            double distance = Math.Min(up.Magnitude, away);
            return Math.Abs(turn) < 1e-3 ? height : turn < 0 ? distance : -distance;
        }

        // Whether the last nearest point is in the first cell from the side
        private bool BesideSide(int side) => side switch
        {
            SideU0 => _u <= on.U[Math.Min(Stride, on.U.Length - 1)],
            SideU1 => _u >= on.U[(on.CellsU - 1) * Stride],
            SideV0 => _v <= on.V[Math.Min(Stride, on.V.Length - 1)],
            _ => _v >= on.V[(on.CellsV - 1) * Stride],
        };

        // The height above the face past the side, over its cells beside the edge about where this face's nearest point
        // lies along it: Inside with the height; OnSide, on the same edge from its side, with that face's outward normal
        // there and the distance; Nowhere with the distance to the nearest point found (or infinity) where it can't be told
        private (Landed How, double Height, Vector3D Normal, double Away) Past(int side, Point3D placed)
        {
            double along = side <= SideU1 ? _v : _u;
            Beyond? joined = null;
            foreach (Beyond j in on.Joins[side])
            {
                double slack = 1e-9 * (j.Hi - j.Lo);
                if (along >= j.Lo - slack && along <= j.Hi + slack)
                {
                    joined = j;
                    break;
                }
            }

            if (joined?.Other is not { } other)
            {
                return (Landed.Nowhere, double.PositiveInfinity, default, 0);
            }

            // Where this face's point on the edge is along the other face's side
            Point3D edgePoint = on.Placed(side switch
            {
                SideU0 => on.Surface.Value(on.U0, _v),
                SideU1 => on.Surface.Value(on.U1, _v),
                SideV0 => on.Surface.Value(_u, on.V0),
                _ => on.Surface.Value(_u, on.V1),
            });
            double there = ReferenceEquals(other, on) ? along : _along[side];
            double apart = AlongSide(other, joined.OtherSide, Local(other, edgePoint), ref there);
            _along[side] = there;
            Tolerance = Math.Max(Tolerance, Math.Max(joined.Tolerance, other.Tolerance));
            if (apart > 2 * joined.Tolerance + 10 * policy)
            {
                return (Landed.Nowhere, double.PositiveInfinity, default, 0);
            }

            Patch patch = Beside(other, joined.OtherSide, there);
            int i0 = CellAt(other.U, other.CellsU, patch.U0 + 1e-9 * (patch.U1 - patch.U0)), i1 = CellAt(other.U, other.CellsU, patch.U1 - 1e-9 * (patch.U1 - patch.U0));
            int j0 = CellAt(other.V, other.CellsV, patch.V0 + 1e-9 * (patch.V1 - patch.V0)), j1 = CellAt(other.V, other.CellsV, patch.V1 - 1e-9 * (patch.V1 - patch.V0));
            if (first.Reaches(other, i0, i1, j0, j1) || second.Reaches(other, i0, i1, j0, j1))
            {
                // The ridge's own face, beside the point it is tested at
                return (Landed.Nowhere, 0, default, 0);
            }

            Point3D q = Local(other, placed);
            double u = joined.OtherSide switch { SideU0 => other.U0, SideU1 => other.U1, _ => there };
            double v = joined.OtherSide switch { SideV0 => other.V0, SideV1 => other.V1, _ => there };
            Landed landed = Nearest(patch, q, ref u, ref v, out int held, out Point3D foot, out Vector3D normal);
            if (landed == Landed.Nowhere)
            {
                // How near the nearest point found is: nothing nearer can be vouched for
                double near = q.DistanceTo(other.Surface.Value(Math.Clamp(u, patch.U0, patch.U1), Math.Clamp(v, patch.V0, patch.V1)));
                return (Landed.Nowhere, near, default, 0);
            }

            Vector3D up = new(foot, q);
            Vector3D outward = Placed(other, normal) * other.Outward;
            if (landed == Landed.Inside)
            {
                return (Landed.Inside, up.Dot(normal) * other.Outward, outward, up.Magnitude);
            }

            return held == joined.OtherSide ? (Landed.OnSide, 0, outward, up.Magnitude) : (Landed.Nowhere, up.Magnitude, default, 0);
        }
    }

    // The parameters a ridge is sampled at between lo and hi along a side: four to each span of the surface's knots, the
    // grid's samples and the middles between them
    private static double[] RidgeParameters(Sampled g, bool alongU, double lo, double hi)
    {
        var all = new List<double> { lo, hi };
        Surface basis = g.Surface is TrimmedSurface trimmed ? trimmed.BasisSurface : g.Surface;
        if (basis is BSplineSurface spline)
        {
            int count = alongU ? spline.UKnotCount : spline.VKnotCount;
            for (int i = 1; i < count; i++)
            {
                double from = alongU ? spline.UKnot(i) : spline.VKnot(i), span = (alongU ? spline.UKnot(i + 1) : spline.VKnot(i + 1)) - from;
                for (int k = 0; k < 4; k++)
                {
                    all.Add(from + span * k / 4);
                }
            }
        }

        double[] samples = alongU ? g.U : g.V;
        for (int k = 0; k < samples.Length; k++)
        {
            all.Add(samples[k]);
            if (k + 1 < samples.Length)
            {
                all.Add(0.5 * (samples[k] + samples[k + 1]));
            }
        }

        all.Sort();
        var kept = new List<double>();
        double least = 1e-12 * (hi - lo);
        foreach (double t in all)
        {
            if (t >= lo && t <= hi && (kept.Count == 0 || t - kept[^1] > least))
            {
                kept.Add(t);
            }
        }

        return [.. kept];
    }

    /// <summary>The first place parts of the result cross at an edge or beside a crease, or null.</summary>
    private static Finding? EdgeContact(List<Sampled> grids, CellSet cells, double policy)
    {
        if (cells.All is null)
        {
            return null;
        }

        for (int pass = 0; pass < 2; pass++)
        {
            foreach (Sampled g in grids)
            {
                for (int side = 0; side < 4; side++)
                {
                    foreach (Beyond joined in g.Joins[side])
                    {
                        Cancellation.ThrowIfRequested();
                        // Each edge once: from the face of the lower number, a seam from its first side
                        if (joined.Other is { } other && (other.Face < g.Face || ReferenceEquals(other, g) && (side & 1) == 1))
                        {
                            continue;
                        }

                        Finding? found = pass == 0 ? Sides(g, side, joined, policy) : Ridge(g, side, joined, cells, policy);
                        if (found is not null)
                        {
                            return found;
                        }
                    }
                }
            }
        }

        return null;
    }

    // The shares of the first cell's width across at which Sides takes its points
    private static readonly double[] SidesAt = [1.0 / 4096, 1.0 / 1024, 1.0 / 256, 1.0 / 64, 1.0 / 16, 1.0 / 4];

    /// <summary>
    /// Kerf (decision 82401, placeholder): whether the two sheets that meet along an edge pass through each other right
    /// beside it. Where the sheets fold back on each other (their outward normals more than a right angle apart), points
    /// of each a little way from the edge have feet on the other, and their heights above it have one sign all along: below,
    /// where the solid is the thin wedge between the sheets, or above, where it is everything but a thin slit. Along a
    /// stretch of the edge where such feet exist throughout, the sheets can't go from the one to the other without passing
    /// through each other. So: heights of both signs, each by more than the tolerance, within one such stretch.
    /// </summary>
    private static Finding? Sides(Sampled g, int side, Beyond joined, double policy)
    {
        if (joined.Other is not { } other)
        {
            return null;
        }

        bool alongV = side <= SideU1;
        double at = side switch { SideU0 => g.U0, SideU1 => g.U1, SideV0 => g.V0, _ => g.V1 };
        double tolerance = Math.Max(Math.Max(policy, joined.Tolerance), Math.Max(g.Tolerance, other.Tolerance));
        double there = double.NaN;
        double least = 0, most = 0;
        Point3D leastAt = default, mostAt = default;
        foreach (double t in RidgeParameters(g, !alongV, joined.Lo, joined.Hi))
        {
            double u = alongV ? at : t, v = alongV ? t : at;
            bool feet = false;
            if (Normal(g.Surface, u, v, out Point3D point, out Vector3D normal))
            {
                Point3D placed = g.Placed(point);
                double along = ReferenceEquals(other, g) ? t : there;
                double apart = AlongSide(other, joined.OtherSide, Local(other, placed), ref along);
                there = along;
                double ou = joined.OtherSide switch { SideU0 => other.U0, SideU1 => other.U1, _ => along };
                double ov = joined.OtherSide switch { SideV0 => other.V0, SideV1 => other.V1, _ => along };
                if (apart <= 2 * joined.Tolerance + 10 * policy && Normal(other.Surface, ou, ov, out _, out Vector3D otherNormal)
                    && (Placed(g, normal) * g.Outward).Dot(Placed(other, otherNormal) * other.Outward) < 0)
                {
                    feet |= Over(g, side, u, v, other, joined.OtherSide, ou, ov);
                    feet |= Over(other, joined.OtherSide, ou, ov, g, side, u, v);
                }
            }

            if (!feet)
            {
                least = most = 0;
                continue;
            }

            if (least < -tolerance && most > tolerance)
            {
                Point3D where = new(0.5 * (leastAt.X + mostAt.X), 0.5 * (leastAt.Y + mostAt.Y), 0.5 * (leastAt.Z + mostAt.Z));
                return new Finding(g.Face, where,
                    ReferenceEquals(other, g) ? "passes through itself beside the edge it closes at" : $"passes through face {other.Face} beside the edge they share",
                    SidesAdvice);
            }
        }

        return null;

        // Heights of the first sheet's points near the edge above the second sheet; whether any had a foot
        bool Over(Sampled a, int aSide, double au, double av, Sampled b, int bSide, double bu, double bv)
        {
            bool aAlongV = aSide <= SideU1;
            Patch aCells = Beside(a, aSide, aAlongV ? av : au), bCells = Beside(b, bSide, bSide <= SideU1 ? bv : bu);
            // One cell's width across, from the edge
            double width = aSide switch
            {
                SideU0 => a.U[Math.Min(Stride, a.U.Length - 1)] - a.U0,
                SideU1 => a.U[(a.CellsU - 1) * Stride] - a.U1,
                SideV0 => a.V[Math.Min(Stride, a.V.Length - 1)] - a.V0,
                _ => a.V[(a.CellsV - 1) * Stride] - a.V1,
            };
            double bWidth = bSide switch
            {
                SideU0 => b.U[Math.Min(Stride, b.U.Length - 1)] - b.U0,
                SideU1 => b.U[(b.CellsU - 1) * Stride] - b.U1,
                SideV0 => b.V[Math.Min(Stride, b.V.Length - 1)] - b.V0,
                _ => b.V[(b.CellsV - 1) * Stride] - b.V1,
            };
            bool any = false;
            foreach (double share in SidesAt)
            {
                double pu = aAlongV ? au + share * width : au, pv = aAlongV ? av : av + share * width;
                Point3D placed = a.Placed(a.Surface.Value(pu, pv));
                double fu = bSide <= SideU1 ? bu + share * bWidth : bu, fv = bSide <= SideU1 ? bv : bv + share * bWidth;
                Point3D q = Local(b, placed);
                if (Nearest(bCells, q, ref fu, ref fv, out _, out Point3D foot, out Vector3D footNormal) != Landed.Inside)
                {
                    continue;
                }

                any = true;
                double height = new Vector3D(foot, q).Dot(footNormal) * b.Outward;
                if (height < least)
                {
                    (least, leastAt) = (height, placed);
                }

                if (height > most)
                {
                    (most, mostAt) = (height, placed);
                }
            }

            _ = aCells;
            return any;
        }
    }

    /// <summary>
    /// Kerf (decision 82401, placeholder): whether the edge along a side of a face passes into another part of the result.
    /// The edge's points (<see cref="RidgeParameters"/>) are each asked against the cells whose triangles come within
    /// their sags of it, but for the cells of the edge's own two faces beside the point: by the height of
    /// <see cref="Probe"/>. A height is a distance, so between two samples it falls by no more than their spacing: only a
    /// sample lower than that above the tolerance is searched about for the least height (golden section between its
    /// neighbours). A point below the part by more than the tolerance is inside it or behind a thin wall of it; it is
    /// inside it where the edge, or one of its two faces, passes above the part by more than the tolerance nearby
    /// (<see cref="Leaves"/>), as two sheets on either side of a wall never do.
    /// </summary>
    private static Finding? Ridge(Sampled g, int side, Beyond joined, CellSet cells, double policy)
    {
        bool alongV = side <= SideU1;
        double at = side switch { SideU0 => g.U0, SideU1 => g.U1, SideV0 => g.V0, _ => g.V1 };
        double[] parameters = RidgeParameters(g, !alongV, joined.Lo, joined.Hi);
        var points = new Point3D[parameters.Length];
        for (int k = 0; k < parameters.Length; k++)
        {
            points[k] = PointAt(parameters[k]);
        }

        Point3D PointAt(double t) => g.Placed(alongV ? g.Surface.Value(at, t) : g.Surface.Value(t, at));

        Sampled? other = joined.Other;
        double there = double.NaN, longest = cells.Longest;
        Cell[] all = cells.All!;
        Box[] boxes = cells.Boxes!;
        double ownTolerance = Math.Max(joined.Tolerance, Math.Max(g.Tolerance, other?.Tolerance ?? 0));
        var seen = new HashSet<(int, int, int)>();
        var feet = new List<(Sampled G, double U, double V)>();
        var passed = new Dictionary<(int, int, int), double>();
        for (int k = 0; k < parameters.Length; k++)
        {
            if ((k & 15) == 0)
            {
                Cancellation.ThrowIfRequested();
            }

            Point3D p = points[k];
            double t = parameters[k];
            int alongCell = alongV ? CellAt(g.V, g.CellsV, t) : CellAt(g.U, g.CellsU, t);
            var first = new OwnCells(g, side, alongCell);
            var second = default(OwnCells);
            if (other is not null)
            {
                double along = ReferenceEquals(other, g) ? t : there;
                if (!ReferenceEquals(other, g))
                {
                    AlongSide(other, joined.OtherSide, Local(other, p), ref along);
                    there = along;
                }

                second = new OwnCells(other, joined.OtherSide, joined.OtherSide <= SideU1 ? CellAt(other.V, other.CellsV, along) : CellAt(other.U, other.CellsU, along));
            }

            double ownSag = cells.Sag(g, alongV ? (side == SideU0 ? 0 : g.CellsU - 1) : alongCell, alongV ? alongCell : (side == SideV0 ? 0 : g.CellsV - 1));
            double spacing = Math.Max(k > 0 ? p.DistanceTo(points[k - 1]) : 0, k + 1 < points.Length ? p.DistanceTo(points[k + 1]) : 0);
            seen.Clear();
            feet.Clear();
            long kx = (long)Math.Floor(p.X / longest), ky = (long)Math.Floor(p.Y / longest), kz = (long)Math.Floor(p.Z / longest);
            if (!cells.Hash!.TryGetValue((kx, ky, kz), out List<int>? bucket))
            {
                continue;
            }

            foreach (int index in bucket)
            {
                Cell c = all[index];
                if (c.Grid is not { } on || first.Has(on, c.I, c.J) || second.Has(on, c.I, c.J))
                {
                    continue;
                }

                double reach = c.Sag + ownSag + policy;
                Box box = boxes[index];
                if (p.X < box.X0 - reach || p.X > box.X1 + reach || p.Y < box.Y0 - reach || p.Y > box.Y1 + reach || p.Z < box.Z0 - reach || p.Z > box.Z1 + reach
                    || !seen.Add((c.Face, c.I, c.J)))
                {
                    continue;
                }

                if (passed.TryGetValue((c.Face, c.I, c.J), out double until) && t <= until)
                {
                    continue;
                }

                var probe = new Probe(on, c, first, second, policy);
                bool again = false;
                foreach (var (fg, fu, fv) in feet)
                {
                    again |= ReferenceEquals(fg, on) && probe.Main.Holds(fu, fv);
                }

                if (again || probe.At(p) is not { } height)
                {
                    continue;
                }

                feet.Add((on, probe.Foot.U, probe.Foot.V));
                double tolerance = Math.Max(probe.Tolerance, ownTolerance);
                double best = t;
                if (!(height < -tolerance))
                {
                    if (height > tolerance + spacing)
                    {
                        continue;
                    }

                    // The least height between the neighbouring samples, by golden section
                    double lo = parameters[Math.Max(0, k - 1)], hi = parameters[Math.Min(parameters.Length - 1, k + 1)];
                    const double golden = 0.6180339887498949;
                    double x1 = hi - golden * (hi - lo), x2 = lo + golden * (hi - lo);
                    double h1 = probe.At(PointAt(x1)) ?? double.PositiveInfinity, h2 = probe.At(PointAt(x2)) ?? double.PositiveInfinity;
                    for (int it = 0; it < 28 && !(Math.Min(h1, h2) < -Math.Max(probe.Tolerance, ownTolerance)); it++)
                    {
                        if (h1 < h2)
                        {
                            (hi, x2, h2) = (x2, x1, h1);
                            x1 = hi - golden * (hi - lo);
                            h1 = probe.At(PointAt(x1)) ?? double.PositiveInfinity;
                        }
                        else
                        {
                            (lo, x1, h1) = (x1, x2, h2);
                            x2 = lo + golden * (hi - lo);
                            h2 = probe.At(PointAt(x2)) ?? double.PositiveInfinity;
                        }
                    }

                    (best, height) = h1 < h2 ? (x1, h1) : (x2, h2);
                    tolerance = Math.Max(probe.Tolerance, ownTolerance);
                    if (!(height < -tolerance))
                    {
                        continue;
                    }
                }

                Tr(FormattableString.Invariant($"RIDGE f{g.Face} side {side} t {best:G8} below f{c.Face}[{c.I},{c.J}] by {height:E4} tol {tolerance:E2}"));
                if (Leaves(probe, g, side, other, joined.OtherSide, best, height, tolerance))
                {
                    return new Finding(g.Face, PointAt(best), c.Face == g.Face ? "passes into another part of itself at an edge" : $"passes into face {c.Face} at an edge", EdgeAdvice);
                }

                // Behind a wall of that part here: not asked again along the next cell of the edge
                double[] samples = alongV ? g.V : g.U;
                double next = samples[Math.Min(samples.Length - 1, (alongCell + 1) * Stride)];
                for (int di = -1; di <= 1; di++)
                {
                    for (int dj = -1; dj <= 1; dj++)
                    {
                        passed[(c.Face, c.I + di, c.J + dj)] = next;
                    }
                }
            }
        }

        return null;
    }

    /// <summary>
    /// Whether the edge at <paramref name="t"/>, below a part by <paramref name="depth"/>, comes out above it nearby by
    /// more than the tolerance: along the edge both ways, and into each of its two faces square to the edge and at 45° to
    /// it, by steps from the depth growing by half each time, as far as two cells.
    /// </summary>
    private static bool Leaves(Probe probe, Sampled g, int side, Sampled? other, int otherSide, double t, double depth, double tolerance)
    {
        double first = Math.Max(-depth, tolerance);
        if (Walk(g, side, t, true))
        {
            return true;
        }

        if (other is null)
        {
            return false;
        }

        double there = ReferenceEquals(other, g) ? t : double.NaN;
        if (!ReferenceEquals(other, g))
        {
            bool alongV = side <= SideU1;
            Point3D p = g.Placed(alongV ? g.Surface.Value(side == SideU0 ? g.U0 : g.U1, t) : g.Surface.Value(t, side == SideV0 ? g.V0 : g.V1));
            AlongSide(other, otherSide, Local(other, p), ref there);
        }

        return Walk(other, otherSide, there, false);

        bool Walk(Sampled s, int sd, double along, bool ridge)
        {
            bool alongV = sd <= SideU1;
            double at = sd switch { SideU0 => s.U0, SideU1 => s.U1, SideV0 => s.V0, _ => s.V1 };
            double inward = sd is SideU0 or SideV0 ? 1 : -1;
            double u = alongV ? at : along, v = alongV ? along : at;
            s.Surface.D1(u, v, out _, out Vector3D d1u, out Vector3D d1v);
            double la = (alongV ? d1v : d1u).Magnitude, lc = (alongV ? d1u : d1v).Magnitude;
            if (!(la > 0) || !(lc > 0))
            {
                return false;
            }

            // As far as two cells across and along
            double[] across = alongV ? s.U : s.V, run = alongV ? s.V : s.U;
            double deep = Math.Abs(across[Math.Min(2 * Stride, across.Length - 1)] - across[0]);
            int cell = CellAt(run, alongV ? s.CellsV : s.CellsU, along);
            double back = along - run[Math.Max(0, (cell - 2) * Stride)], on = run[Math.Min(run.Length - 1, (cell + 3) * Stride)] - along;
            double lowest = alongV ? s.V0 : s.U0, highest = alongV ? s.V1 : s.U1;
            ReadOnlySpan<(double Along, double Across)> ways = ridge
                ? [(0, 1), (0.7071067811865476, 0.7071067811865476), (-0.7071067811865476, 0.7071067811865476), (1, 0), (-1, 0)]
                : [(0, 1), (0.7071067811865476, 0.7071067811865476), (-0.7071067811865476, 0.7071067811865476)];
            foreach (var (wa, wc) in ways)
            {
                Cancellation.ThrowIfRequested();
                for (double reach = first; ; reach *= Stride3D)
                {
                    double da = reach * wa / la, dc = reach * wc / lc;
                    bool last = da > on || -da > back || dc > deep;
                    da = Math.Clamp(da, -back, on);
                    dc = Math.Min(dc, deep);
                    double pa = Math.Clamp(along + da, lowest, highest), pc = at + inward * dc;
                    Point3D q = s.Placed(alongV ? s.Surface.Value(pc, pa) : s.Surface.Value(pa, pc));
                    if (probe.At(q) is { } height && height > tolerance)
                    {
                        return true;
                    }

                    if (last)
                    {
                        break;
                    }
                }
            }

            return false;
        }
    }
}
