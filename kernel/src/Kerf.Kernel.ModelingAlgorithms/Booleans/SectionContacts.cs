// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// Whether a section of faces one of which isn't elementary (a B-spline, Bezier, offset, extruded or revolved surface) is
/// proved incomplete near a tangential contact (decision 91201, placeholder). The intersector traces a tangential contact on
/// such faces only where it crosses their edges, if at all: a curve along which a NURBS cylinder lies on a plane came back as
/// its two ends, a paraboloid touching a plane at its apex as nothing, each a success (the 17 tangential cases of jyviko's
/// SSI corpus). This proves a miss, never suspects one: it finds a point where the faces are within their tolerances of each
/// other, their normals parallel within <see cref="LeastSine"/>, inside both faces and clear of their edges, where they
/// part around it, and that no edge or vertex of the section comes near. Every step of the proof is one that can only say
/// "no proof" when it isn't sure (review 1, B1): a projection that doesn't settle, a distance that boxes can't bound.
/// </summary>
internal static class SectionContacts
{
    // Samples of each face's surface, each way, from which a contact is sought: the minima of the distance between the
    // two grids, refined
    internal const int Samples = 24;

    // The most starts refined for a pair of faces whose refinement ends inside both ranges (those that stay on a range's end
    // don't count: review 1, S1), and the most tried in all
    internal const int MostStarts = 32;
    internal const int MostTries = 3 * MostStarts;

    // How many samples apart, either way, the starts spread over the grid are
    internal const int Spacing = 3;

    // The steps of one refinement, at most
    internal const int MostSteps = 100;

    // The sine of the angle between the normals below which a contact is tangential (SectionEdgesLost's LeastSine)
    internal const double LeastSine = SectionEdgesLost.LeastSine;

    // How far, as a share of the smaller face's size, a contact must be from the section, from the faces' edges, and how
    // far around it the faces must part, for it to be a miss: near a tangency a distance within tolerance fixes where the
    // contact is only to about the root of that tolerance, so this is wide on purpose
    internal const double Reach = 1e-2;

    // How many tolerances apart the faces must be, around a contact, for them not to coincide there
    internal const double Parting = 1;

    // How many halvings of an edge's parameter range bound its distance from a point by boxes before giving up (unsure)
    internal const int MostHalvings = 16;

    /// <summary>The error if the section of <paramref name="arguments"/> by <paramref name="tools"/>, <paramref name="section"/>, is
    /// proved incomplete near a tangential contact; otherwise null.</summary>
    internal static Diagnostic? Find(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape section, double fuzzyValue)
    {
        // In a scope of its own (full run of trial cf633a14a): Section calls this after its operation's scope has closed, so
        // a fit kept past its tolerance while reading a face (its parameters' reach, on a face with an edge it can't read)
        // threw where nothing watched. Watched, such a fit is only recorded, and the search goes on as it would; its warning
        // is the check's own and is dropped. Any other expected failure met on the way ends the check with no proof: the
        // section is returned as made, as before this check, never refused for it
        Result<(Diagnostic? Missed, bool)> found = ExpectedFailures.Run((arguments, tools, section, fuzzyValue),
            static s => (Search(s.arguments, s.tools, s.section, s.fuzzyValue), true));
        return found.TryGetValue(out var result) ? result.Missed : null;
    }

    private static Diagnostic? Search(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape section, double fuzzyValue)
    {
        List<Face> objects = Faces(arguments), others = Faces(tools);
        var walking = new HashSet<Shape>(objects.Concat(others).Where(Parametric).Select(f => (Shape)f), ShapeHasher.Instance);
        if (walking.Count == 0)
        {
            // No intersection here walks: none of this costs anything
            return null;
        }
        var context = new IntersectionContext();
        var grids = new Dictionary<Shape, Grid>(ShapeHasher.Instance);
        Grid GridOf(Face face)
        {
            if (!grids.TryGetValue(face, out Grid? grid))
            {
                grid = new Grid(face, context);
                grids[face] = grid;
            }
            return grid;
        }

        // Each face cut into pieces with their hulls and normal cones (decision 91201: review 1's cut 2)
        var pieces = new Dictionary<Shape, SectionPieces>(ShapeHasher.Instance);
        SectionPieces PiecesOf(Face face)
        {
            if (!pieces.TryGetValue(face, out SectionPieces? cut))
            {
                cut = SectionPieces.Of(face, context);
                pieces[face] = cut;
            }
            return cut;
        }

        // Each face's box, as the Booleans bound it, so that faces far apart are never sampled
        var boxes = new Dictionary<Shape, Box>(ShapeHasher.Instance);
        Box BoxOf(Face face)
        {
            if (!boxes.TryGetValue(face, out Box box))
            {
                box = new Box();
                Bounds.Add(face, ref box, false);
                boxes[face] = box;
            }
            return box;
        }

        // The section's and each face's edges and vertices, boxed once per check (review 1, B2 cut 5)
        Near? sectionNear = null;
        var faceNear = new Dictionary<Shape, Near>(ShapeHasher.Instance);
        Near NearOf(Face face)
        {
            if (!faceNear.TryGetValue(face, out Near? near))
            {
                near = new Near(face);
                faceNear[face] = near;
            }
            return near;
        }

        int pairs = 0;
        (Face Object, Face Tool, Point3D Where)? first = null;
        foreach (Face f1 in objects)
        {
            foreach (Face f2 in others)
            {
                Cancellation.Current.ThrowIfCancellationRequested();
                if (!walking.Contains(f1) && !walking.Contains(f2))
                {
                    continue;
                }
                double touching = Tool.Tolerance(f1) + Tool.Tolerance(f2) + fuzzyValue;
                if (BoxOf(f1).IsOut(BoxOf(f2).Enlarged(touching)))
                {
                    continue;
                }
                // The pieces of either face that may touch some piece of the other tangentially: where none may, the pair can't
                // hold a contact and needs nothing more; elsewhere, starts only in or beside a piece that may
                SectionPieces p1 = PiecesOf(f1), p2 = PiecesOf(f2);
                if (SectionPieces.Live(p1, p2, touching) is not { } live)
                {
                    continue;
                }
                Grid g1 = GridOf(f1), g2 = GridOf(f2);
                if (g1.Empty || g2.Empty || g1.Box.IsOut(g2.Box.Enlarged(touching + g1.Step + g2.Step)))
                {
                    continue;
                }
                var m1 = new Mask(p1, live.First, g1);
                var m2 = new Mask(p2, live.Second, g2);
                double reach = Math.Max(Reach * Math.Min(g1.Size, g2.Size), 100 * touching);
                foreach (Contact c in Contacts(g1, g2, m1, m2, touching))
                {
                    sectionNear ??= new Near(section);
                    if (!sectionNear.Clear(c.Where, reach) || !NearOf(f1).Clear(c.Where, reach) || !NearOf(f2).Clear(c.Where, reach)
                        || !Parts(g1, g2, c, reach, touching, out Point3D crossing, out double clearOf)
                        || (clearOf > 0 && !sectionNear.Clear(crossing, clearOf)))
                    {
                        continue;
                    }
                    // One proof is enough for the pair (review 1, B2 cut 6)
                    pairs++;
                    first ??= (f1, f2, c.Where);
                    break;
                }
            }
        }
        if (first is { } one)
        {
            string near = !new Explorer(section, ShapeKind.Vertex).More() ? "the section is empty"
                : new MakeVertex(one.Where).InternalVertex().Distance(section) is { IsSuccess: true } gap
                    ? string.Create(CultureInfo.InvariantCulture, $"the section's nearest edge or vertex is {gap.Value.Value:G3} from it")
                    : "no edge or vertex of the section comes near it";
            string message = string.Create(CultureInfo.InvariantCulture,
                $"The section is incomplete near a tangential contact: the faces touch at ({one.Where.X:G9}, {one.Where.Y:G9}, {one.Where.Z:G9}), inside both, and {near}{(pairs > 1 ? $" ({pairs} pairs of faces touch so)" : "")}."
                + $" Kerf doesn't yet trace where a {Kind(one.Object)} and a {Kind(one.Tool)} touch tangentially: the section may lack a curve or a point there.");
            return Diagnostic.Error(BooleanDiagnostics.SectionContactMissed, message).WithShapes(one.Object, one.Tool).WithValue("contacts", pairs);
        }
        return null;
    }

    // A point where the two faces touch tangentially, with the parameters on each
    private readonly record struct Contact(Point3D Where, double U1, double V1, double U2, double V2);

    // The points where the two faces' surfaces touch tangentially, within the touching distance, inside both faces, the
    // likeliest first
    // Which of a face's samples may start a search: those in or within a sample of its live pieces
    private readonly record struct Mask(SectionPieces Pieces, List<SectionPieces.Piece> Live, Grid Grid)
    {
        internal bool Allows((double U, double V) at) => Pieces.Allows(Live, at.U, at.V, Grid.StepU, Grid.StepV);
    }

    private static IEnumerable<Contact> Contacts(Grid g1, Grid g2, Mask m1, Mask m2, double touching)
    {
        int n = Samples;
        // The nearest of the other grid's samples within the gate, by a hash of them (review 1, B2 cut 4): a sample farther
        // than a grid step from the other surface's samples, and the touching distance, can't hide a contact between samples
        double gate = g1.Step + g2.Step + touching;
        var nearest = new double[n * n];
        var partner = new int[n * n];
        var hash = new SampleHash(g2.Points, Math.Max(g2.Step, 0.5 * gate));
        for (int i = 0; i < n * n; i++)
        {
            (nearest[i], partner[i]) = hash.Nearest(g1.Points[i], gate);
        }
        bool Usable(int i) => nearest[i] <= gate && m1.Allows(g1.Uv(i)) && m2.Allows(g2.Uv(partner[i]));

        // The grid's local minima of the distance, then the other samples near enough, spread over the grid: along a
        // tangential contact the distance is flat, its samples' minima only where the grid happens to fall nearest, often
        // at the contact's ends, which the section has
        var minima = new List<int>();
        var near = new List<int>();
        for (int a = 0; a < n; a++)
        {
            for (int b = 0; b < n; b++)
            {
                int i = a * n + b;
                if (!Usable(i))
                {
                    continue;
                }
                near.Add(i);
                bool least = true;
                for (int da = -1; da <= 1 && least; da++)
                {
                    for (int db = -1; db <= 1 && least; db++)
                    {
                        int aa = a + da, bb = b + db;
                        if ((da != 0 || db != 0) && aa >= 0 && aa < n && bb >= 0 && bb < n && nearest[aa * n + bb] < nearest[i])
                        {
                            least = false;
                        }
                    }
                }
                if (least)
                {
                    minima.Add(i);
                }
            }
        }
        minima.Sort((x, y) => nearest[x].CompareTo(nearest[y]));
        near.Sort((x, y) => nearest[x].CompareTo(nearest[y]));
        var chosen = new List<int>(minima.Take(MostTries));
        foreach (int i in near)
        {
            if (chosen.Count >= MostTries)
            {
                break;
            }
            if (!chosen.Exists(k => Math.Max(Math.Abs(k / n - i / n), Math.Abs(k % n - i % n)) < Spacing))
            {
                chosen.Add(i);
            }
        }
        // Interior samples first: where the faces share an edge, its samples are all at distance 0 and refine onto the
        // edge, which is never a proof (review 1, S1)
        bool Border(int i) => i / n == 0 || i / n == n - 1 || i % n == 0 || i % n == n - 1;
        chosen = [.. chosen.Where(i => !Border(i)), .. chosen.Where(Border)];

        int counted = 0;
        foreach (int i in chosen)
        {
            if (counted >= MostStarts)
            {
                yield break;
            }
            Cancellation.Current.ThrowIfCancellationRequested();
            var (u1, v1) = g1.Uv(i);
            var (u2, v2) = g2.Uv(partner[i]);
            bool done = Refine(g1, g2, ref u1, ref v1, ref u2, ref v2, touching, out Point3D p, out double sine, out bool onEnd);
            if (!onEnd)
            {
                counted++;
            }
            if (done && sine < LeastSine && g1.Inside(u1, v1) && g2.Inside(u2, v2))
            {
                yield return new Contact(p, u1, v1, u2, v2);
            }
        }
    }

    // Levenberg-Marquardt on S1(u1, v1) - S2(u2, v2) from the start, kept within the faces' parameter ranges: true where it
    // ends within the touching distance, not on a range's end, with the midpoint and the sine of the normals' angle there.
    // There is no early exit at a crossing: the angle there depends on the scale and the tolerance, so a tangency of high
    // relative curvature would pass for one (review 1, S2); the sine is judged at the point it converges to
    private static bool Refine(Grid g1, Grid g2, ref double u1, ref double v1, ref double u2, ref double v2, double touching,
                               out Point3D at, out double sine, out bool onEnd)
    {
        at = default;
        sine = 1;
        onEnd = false;
        double[] x = [u1, v1, u2, v2];
        double f = Residual(g1, g2, x, out Vector3D r, out Vector3D a, out Vector3D b, out Vector3D c, out Vector3D d);
        double lambda = 1e-6, least = 1e-12;
        int since = 0;
        Span<double> m = stackalloc double[16];
        Span<double> g = stackalloc double[4];
        Span<double> step = stackalloc double[4];
        Span<double> s = stackalloc double[16];
        Span<double> history = stackalloc double[4];
        double[] trial = new double[4];
        for (int k = 0; k < MostSteps && f > 1e-6 * touching * touching; k++)
        {
            // Stalled well above the touching distance (review 1, B2 cut 3): undamped, f halves at worst every few steps on
            // the way to any contact, even a flat one (Gauss-Newton converges on a contact of order m by (1 - 1/2m) a step),
            // so a search that has stopped closing in is at a minimum of the distance that isn't one. Damped, it isn't so:
            // toward a flat contact the step's direction has a singular value far below the damping (review 2, S1: 4e-10
            // against 1e-4 on a bowl 1e-6 (x^2 + y^2) on a plane, where every start stalled). So a first stall drops the
            // damping to all but none, and only a second one, four steps on, ends the search; a start that does close in
            // once undamped goes on to the contact. This only finds more contacts, each judged by the same proof
            if (k - since >= 4 && f > 100 * touching * touching && f > 0.5 * history[k % 4])
            {
                if (least < 1e-12)
                {
                    break;
                }
                least = 1e-18;
                lambda = least;
                since = k;
            }
            history[k % 4] = f;
            Vector3D[] columns = [a, b, -c, -d];
            for (int p = 0; p < 4; p++)
            {
                g[p] = columns[p].Dot(r);
                for (int q = 0; q < 4; q++)
                {
                    m[p * 4 + q] = columns[p].Dot(columns[q]);
                }
            }
            bool moved = false;
            for (int tries = 0; tries < 12 && !moved; tries++)
            {
                m.CopyTo(s);
                for (int p = 0; p < 4; p++)
                {
                    s[p * 4 + p] += lambda * (m[p * 4 + p] + 1e-12);
                    step[p] = -g[p];
                }
                if (!Solve(s, step))
                {
                    lambda *= 10;
                    continue;
                }
                for (int p = 0; p < 4; p++)
                {
                    trial[p] = x[p] + step[p];
                }
                g1.Clamp(ref trial[0], ref trial[1]);
                g2.Clamp(ref trial[2], ref trial[3]);
                double ft = Residual(g1, g2, trial, out Vector3D rt, out Vector3D at1, out Vector3D bt, out Vector3D ct, out Vector3D dt);
                if (ft < f)
                {
                    bool still = Math.Abs(trial[0] - x[0]) + Math.Abs(trial[1] - x[1]) + Math.Abs(trial[2] - x[2]) + Math.Abs(trial[3] - x[3]) == 0;
                    trial.CopyTo(x, 0);
                    (f, r, a, b, c, d) = (ft, rt, at1, bt, ct, dt);
                    lambda = Math.Max(lambda / 3, least);
                    moved = !still;
                }
                else
                {
                    lambda *= 4;
                }
            }
            if (!moved)
            {
                break;
            }
        }
        (u1, v1, u2, v2) = (x[0], x[1], x[2], x[3]);
        onEnd = g1.OnEnd(u1, v1) || g2.OnEnd(u2, v2);
        if (Math.Sqrt(f) > touching || onEnd)
        {
            return false;
        }
        sine = Sine(a, b, c, d);
        if (double.IsNaN(sine))
        {
            return false;
        }
        g1.Surface.D0(u1, v1, out Point3D p1);
        at = new Point3D(p1.X - 0.5 * r.X, p1.Y - 0.5 * r.Y, p1.Z - 0.5 * r.Z);
        return true;
    }

    // The sine of the angle between the normals of the two surfaces' tangent planes, NaN where either has none
    private static double Sine(Vector3D a, Vector3D b, Vector3D c, Vector3D d)
    {
        Vector3D n1 = a.Cross(b), n2 = c.Cross(d);
        double l1 = n1.Magnitude, l2 = n2.Magnitude;
        return l1 < 1e-12 || l2 < 1e-12 ? double.NaN : n1.Cross(n2).Magnitude / (l1 * l2);
    }

    private static double Residual(Grid g1, Grid g2, double[] x, out Vector3D r, out Vector3D a, out Vector3D b, out Vector3D c, out Vector3D d)
    {
        g1.Surface.D1(x[0], x[1], out Point3D p1, out a, out b);
        g2.Surface.D1(x[2], x[3], out Point3D p2, out c, out d);
        r = new Vector3D(p1.X - p2.X, p1.Y - p2.Y, p1.Z - p2.Z);
        return r.Dot(r);
    }

    // Gaussian elimination with partial pivoting of the n x n system, the solution left in rhs; false where singular
    private static bool Solve(Span<double> m, Span<double> rhs)
    {
        int n = rhs.Length;
        double scale = 0;
        for (int i = 0; i < n * n; i++)
        {
            scale = Math.Max(scale, Math.Abs(m[i]));
        }
        if (!(scale > 0) || !double.IsFinite(scale))
        {
            return false;
        }
        for (int col = 0; col < n; col++)
        {
            int pivot = col;
            for (int row = col + 1; row < n; row++)
            {
                if (Math.Abs(m[row * n + col]) > Math.Abs(m[pivot * n + col]))
                {
                    pivot = row;
                }
            }
            if (Math.Abs(m[pivot * n + col]) <= 1e-300 + 1e-15 * scale)
            {
                return false;
            }
            if (pivot != col)
            {
                for (int k = 0; k < n; k++)
                {
                    (m[col * n + k], m[pivot * n + k]) = (m[pivot * n + k], m[col * n + k]);
                }
                (rhs[col], rhs[pivot]) = (rhs[pivot], rhs[col]);
            }
            for (int row = col + 1; row < n; row++)
            {
                double factor = m[row * n + col] / m[col * n + col];
                for (int k = col; k < n; k++)
                {
                    m[row * n + k] -= factor * m[col * n + k];
                }
                rhs[row] -= factor * rhs[col];
            }
        }
        for (int row = n - 1; row >= 0; row--)
        {
            double sum = rhs[row];
            for (int k = row + 1; k < n; k++)
            {
                sum -= m[row * n + k] * rhs[k];
            }
            rhs[row] = sum / m[row * n + row];
        }
        for (int i = 0; i < n; i++)
        {
            if (!double.IsFinite(rhs[i]))
            {
                return false;
            }
        }
        return true;
    }

    // Whether the faces part around the contact: some point of the first face's surface, as far as the reach from it, is
    // farther than the touching distance from the second's, by a projection that settles. Each projection is local, from
    // the second surface's parameters moved as its tangent plane predicts (review 1, B1: a global projection that settled
    // on a local minimum 0.051 away made coincident faces "part"). A projection that doesn't settle, or settles on a range's
    // end or beyond the reach, makes this false: no proof rests on it.
    // Where a small part makes the tolerance wide (review 1, S2: a tangency scaled by 1e-3 stays within 2e-7 over the
    // reach), the direction that parts most is followed outward, the radius doubling, while the gap grows each time from
    // above the refinement's own floor (it stops at 1e-3 of the touching distance) until it passes the touching distance,
    // within a quarter of the smaller face's size.
    // The gap is measured from the faces' own gap at the contact (review 2, B2): faces whose gap stays within the touching
    // distance of its value at the contact don't part, however far the gap drifts in all, and the outward walk starts only
    // if the reach's widest gap is 1e-2 of the touching distance above it. Faces within the tolerance of each other over a
    // band, the gap growing past it beyond, do part (decision 91204).
    // Where the walk outward proves the parting, the faces may cross on the way: faces that cross so near parallel are
    // within the tolerance over a band about their section line (round 4: c7_angle_planes_1e-6, 0.2 either side of it),
    // and a contact in the band is a proof only if the section is clear of where they cross (Crossing: the point and the
    // clearance, which is 0 where nothing more is asked)
    private static bool Parts(Grid g1, Grid g2, Contact c, double reach, double touching, out Point3D crossing,
                              out double clearOf)
    {
        crossing = c.Where;
        clearOf = 0;
        g1.Surface.D1(c.U1, c.V1, out _, out Vector3D du, out Vector3D dv);
        double lu = du.Magnitude, lv = dv.Magnitude;
        if (lu < 1e-12 || lv < 1e-12)
        {
            return false;
        }
        // Parting is measured from the faces' own gap at the contact (review 2, B2): faces that coincide within the tolerance
        // at a gap of a part of it, and drift past it farther off, are a sub-tolerance offset there, not a touch
        g1.Surface.D0(c.U1, c.V1, out Point3D c1);
        g2.Surface.D0(c.U2, c.V2, out Point3D c2);
        double gap0 = c1.DistanceTo(c2);
        double widest = 0, wu = 0, wv = 0, fu = 0, fv = 0;
        int tried = 0;
        foreach (var (su, sv) in new[] { (1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0), (0.7, 0.7), (-0.7, 0.7), (0.7, -0.7), (-0.7, -0.7) })
        {
            double u2 = c.U2, v2 = c.V2;
            switch (Gap(g1, g2, c.U1, c.V1, su * reach / lu, sv * reach / lv, ref u2, ref v2, reach, out double distance, out _))
            {
                case Probe.Off:
                    continue;
                case Probe.Unsure:
                    return false;
            }
            tried++;
            if (distance - gap0 > Parting * touching)
            {
                return true;
            }
            if (distance > widest)
            {
                (widest, wu, wv, fu, fv) = (distance, su, sv, u2, v2);
            }
        }
        if (tried == 0 || !(widest - gap0 > 1e-2 * touching))
        {
            return false;
        }
        double farthest = 0.25 * Math.Min(g1.Size, g2.Size);
        for (double radius = 2 * reach; radius <= farthest; radius *= 2)
        {
            double u2 = fu, v2 = fv;
            // From the last probe's foot: the step from it, through the first surface's parameters, is the radius's growth
            double uu = c.U1 + wu * 0.5 * radius / lu, vv = c.V1 + wv * 0.5 * radius / lv;
            switch (Gap(g1, g2, uu, vv, wu * 0.5 * radius / lu, wv * 0.5 * radius / lv, ref u2, ref v2, radius, out double distance, out double side))
            {
                case Probe.Off:
                case Probe.Unsure:
                    return false;
            }
            if (!(distance > widest))
            {
                return false;
            }
            if (distance - gap0 > Parting * touching)
            {
                Crossing(g1, g2, c, wu, wv, lu, lv, reach, radius, side, touching, out crossing, out clearOf);
                return true;
            }
            (widest, fu, fv) = (distance, u2, v2);
        }
        return false;
    }

    // Where faces that part at the radius, the walk outward, cross on the way (round 4), and how far the section must be
    // clear of there: a clearance of 0 asks nothing more. The signed gap (along the second's normal) at the contact, at the
    // radius, and going the opposite way by doubling from the reach, each projection local:
    // - the contact on the crossing itself (its gap within 1e-2 of the touching distance: an odd-order tangency, as in
    //   y23_t2_ex1, whose gap grows as the cube, or a pierce point of a turned copy) has the reach already cleared;
    // - the same sign the opposite way out to the radius: no crossing, nothing more;
    // - a sign change the opposite way: the section must come within half the step it changed in, plus the reach, of the
    //   step's middle, where the faces cross (c7_angle_planes_1e-6: a line crossing 0.04 from the contact, in the section);
    // - anything else (a sign change on the parting side, a projection that doesn't settle, one off the ranges): the
    //   section must be clear of the contact by the radius
    private static void Crossing(Grid g1, Grid g2, Contact c, double su, double sv, double lu, double lv, double reach,
                                 double radius, double side, double touching, out Point3D crossing, out double clearOf)
    {
        crossing = c.Where;
        clearOf = radius;
        g1.Surface.D0(c.U1, c.V1, out Point3D q);
        double u0 = c.U2, v0 = c.V2;
        if (!g2.Project(q, ref u0, ref v0, out _, out double here))
        {
            return;
        }
        if (Math.Abs(here) <= 1e-2 * touching)
        {
            clearOf = 0;
            return;
        }
        if (here * side <= 0)
        {
            return;
        }
        double u2 = c.U2, v2 = c.V2, at = 0;
        for (double r = reach; ; r = Math.Min(2 * r, radius))
        {
            switch (Gap(g1, g2, c.U1 - su * at / lu, c.V1 - sv * at / lv, -su * (r - at) / lu, -sv * (r - at) / lv, ref u2,
                        ref v2, r, out _, out double opposite))
            {
                case Probe.Off:
                case Probe.Unsure:
                    return;
            }
            if (opposite * side <= 0)
            {
                double middle = 0.5 * (at + r);
                g1.Surface.D0(c.U1 - su * middle / lu, c.V1 - sv * middle / lv, out crossing);
                clearOf = 0.5 * (r - at) + reach;
                return;
            }
            if (r >= radius)
            {
                clearOf = 0;
                return;
            }
            at = r;
        }
    }

    private enum Probe { Settled, Off, Unsure }

    // The distance from the first surface at (u1 + du1, v1 + dv1) to the second, projected locally from (u2, v2), which on
    // a settled projection become its foot: Off where the point is off the first's ranges, Unsure where the projection
    // doesn't settle, or settles farther than within (where a surface tangent to the first can't be: some other part of it)
    private static Probe Gap(Grid g1, Grid g2, double u1, double v1, double du1, double dv1, ref double u2, ref double v2,
                             double within, out double distance, out double side)
    {
        distance = double.PositiveInfinity;
        side = 0;
        double uu = u1 + du1, vv = v1 + dv1;
        if (!g1.Within(uu, vv))
        {
            return Probe.Off;
        }
        g1.Surface.D1(u1, v1, out _, out Vector3D a, out Vector3D b);
        g1.Surface.D0(uu, vv, out Point3D q);
        // The second surface's parameters predicted from the first's step through its tangent plane
        g2.Surface.D1(u2, v2, out _, out Vector3D eu, out Vector3D ev);
        Vector3D move = a * du1 + b * dv1;
        double a11 = eu.Dot(eu), a12 = eu.Dot(ev), a22 = ev.Dot(ev), b1 = eu.Dot(move), b2 = ev.Dot(move);
        double det = a11 * a22 - a12 * a12;
        if (!(Math.Abs(det) > 1e-300))
        {
            return Probe.Unsure;
        }
        u2 += (a22 * b1 - a12 * b2) / det;
        v2 += (a11 * b2 - a12 * b1) / det;
        bool settled = g2.Project(q, ref u2, ref v2, out distance, out side);
        return settled && distance <= within ? Probe.Settled : Probe.Unsure;
    }

    private static List<Face> Faces(IReadOnlyList<Shape> shapes)
    {
        var faces = new List<Face>();
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Shape shape in shapes)
        {
            for (var each = new Explorer(shape, ShapeKind.Face); each.More(); each.Next())
            {
                if (seen.Add(each.Current()))
                {
                    faces.Add(ShapeCasts.Face(each.Current()));
                }
            }
        }
        return faces;
    }

    // A face whose intersections walk, not one of the elementary surfaces, whose pairs are solved in closed form
    private static bool Parametric(Face face) => new FaceSurfaceAdaptor(face, false).GetType() switch
    {
        SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus => false,
        _ => true,
    };

    private static string Kind(Face face) => new FaceSurfaceAdaptor(face, false).GetType() switch
    {
        SurfaceKind.Plane => "plane",
        SurfaceKind.Cylinder => "cylinder",
        SurfaceKind.Cone => "cone",
        SurfaceKind.Sphere => "sphere",
        SurfaceKind.Torus => "torus",
        SurfaceKind.BezierSurface => "Bezier surface",
        SurfaceKind.BSplineSurface => "B-spline surface",
        SurfaceKind.SurfaceOfRevolution => "surface of revolution",
        SurfaceKind.SurfaceOfExtrusion => "surface of extrusion",
        SurfaceKind.OffsetSurface => "offset surface",
        _ => "surface",
    };

    // The edges and vertices of a shape, boxed, for whether a point is clear of them by a reach
    private sealed class Near
    {
        private readonly List<(Edge Edge, Box Box, double Tolerance)> _edges = [];
        private readonly List<(Point3D Point, double Tolerance)> _vertices = [];

        internal Near(Shape shape)
        {
            if (shape.IsDefault)
            {
                return;
            }
            var seen = new HashSet<Shape>(ShapeHasher.Instance);
            for (var each = new Explorer(shape, ShapeKind.Vertex); each.More(); each.Next())
            {
                if (seen.Add(each.Current()))
                {
                    Vertex v = ShapeCasts.Vertex(each.Current());
                    _vertices.Add((Tool.Pnt(v), Tool.Tolerance(v)));
                }
            }
            for (var each = new Explorer(shape, ShapeKind.Edge); each.More(); each.Next())
            {
                Edge e = ShapeCasts.Edge(each.Current());
                if (!seen.Add(e) || Tool.Degenerated(e) || !Tool.IsGeometric(e))
                {
                    continue;
                }
                var box = new Box();
                Bounds.Add(e, ref box, false);
                _edges.Add((e, box, Tool.Tolerance(e)));
            }
        }

        // Whether p is farther than reach from every edge and vertex, by boxes: an edge whose box comes within reach is
        // halved, each half boxed again (a sampled box enlarged by its deflection), until every piece's box is beyond reach; a
        // piece still within reach after MostHalvings halvings, or an edge whose curve can't be had, is near. No projection
        // decides it: one that settles on a local minimum would make a near edge clear (review 1, B1)
        internal bool Clear(Point3D p, double reach)
        {
            foreach (var (point, tolerance) in _vertices)
            {
                if (point.DistanceTo(p) <= reach + tolerance)
                {
                    return false;
                }
            }
            foreach (var (edge, box, tolerance) in _edges)
            {
                double within = reach + tolerance;
                if (box.IsVoid || !Beyond(box, p, within))
                {
                    if (!EdgeClear(edge, p, within))
                    {
                        return false;
                    }
                }
            }
            return true;
        }

        // Whether p is farther than within from the box (as a Euclidean distance)
        private static bool Beyond(Box box, Point3D p, double within)
        {
            if (box.IsVoid)
            {
                return false;
            }
            box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
            double dx = Math.Max(0, Math.Max(x0 - p.X, p.X - x1)), dy = Math.Max(0, Math.Max(y0 - p.Y, p.Y - y1)), dz = Math.Max(0, Math.Max(z0 - p.Z, p.Z - z1));
            return dx * dx + dy * dy + dz * dz > within * within;
        }

        private static bool EdgeClear(Edge edge, Point3D p, double within)
        {
            var curve = new EdgeCurveAdaptor(edge);
            double t1 = curve.FirstParameter(), t2 = curve.LastParameter();
            if (!(double.IsFinite(t1) && double.IsFinite(t2)) || t2 < t1)
            {
                return false;
            }
            var pieces = new Stack<(double From, double To, int Depth)>();
            pieces.Push((t1, t2, 0));
            while (pieces.Count > 0)
            {
                var (from, to, depth) = pieces.Pop();
                var box = new Box();
                Add3dCurve.Add(curve, from, to, 0, ref box);
                if (box.IsVoid)
                {
                    return false;
                }
                // The distance from p to the box bounds the piece's: an enlarged box's IsOut would compare each axis
                // alone, and a point off the box's corner by less than within on every axis is still farther
                if (Beyond(box, p, within))
                {
                    continue;
                }
                curve.D0(0.5 * (from + to), out Point3D middle);
                if (depth >= MostHalvings || middle.DistanceTo(p) <= within)
                {
                    return false;
                }
                double half = 0.5 * (from + to);
                pieces.Push((from, half, depth + 1));
                pieces.Push((half, to, depth + 1));
            }
            return true;
        }
    }

    // The nearest of a set of points within a distance, by a uniform hash of them in cells of a given size
    private sealed class SampleHash
    {
        private readonly Point3D[] _points;
        private readonly double _cell;
        private readonly Dictionary<(long, long, long), List<int>> _cells = [];

        internal SampleHash(Point3D[] points, double cell)
        {
            _points = points;
            _cell = cell > 0 && double.IsFinite(cell) ? cell : 1;
            for (int i = 0; i < points.Length; i++)
            {
                var key = Key(points[i]);
                if (!_cells.TryGetValue(key, out List<int>? list))
                {
                    list = [];
                    _cells[key] = list;
                }
                list.Add(i);
            }
        }

        private (long, long, long) Key(Point3D p) =>
            ((long)Math.Floor(p.X / _cell), (long)Math.Floor(p.Y / _cell), (long)Math.Floor(p.Z / _cell));

        // The distance to and index of the nearest point within gate, or infinity and 0
        internal (double Distance, int Index) Nearest(Point3D p, double gate)
        {
            if (!double.IsFinite(p.X + p.Y + p.Z))
            {
                return (double.PositiveInfinity, 0);
            }
            long r = (long)Math.Ceiling(gate / _cell);
            var (kx, ky, kz) = Key(p);
            double best = gate * gate;
            int at = -1;
            for (long x = kx - r; x <= kx + r; x++)
            {
                for (long y = ky - r; y <= ky + r; y++)
                {
                    for (long z = kz - r; z <= kz + r; z++)
                    {
                        if (!_cells.TryGetValue((x, y, z), out List<int>? list))
                        {
                            continue;
                        }
                        foreach (int i in list)
                        {
                            double d = p.DistanceSquaredTo(_points[i]);
                            if (d <= best)
                            {
                                best = d;
                                at = i;
                            }
                        }
                    }
                }
            }
            return at < 0 ? (double.PositiveInfinity, 0) : (Math.Sqrt(best), at);
        }
    }

    // A face's surface sampled on a grid over its parameter ranges
    private sealed class Grid
    {
        internal FaceSurfaceAdaptor Surface { get; }
        internal Point3D[] Points { get; } = new Point3D[Samples * Samples];
        internal Box Box { get; }
        internal double Size { get; }
        internal double Step { get; }
        internal bool Empty { get; }
        private readonly Face _face;
        private readonly IntersectionContext _context;
        private readonly double _u0, _u1, _v0, _v1;
        private readonly double _scale;

        internal Grid(Face face, IntersectionContext context)
        {
            _face = face;
            _context = context;
            Surface = new FaceSurfaceAdaptor(face, false);
            context.UVBounds(face, out _u0, out _u1, out _v0, out _v1);
            var box = new Box();
            Box = box;
            if (!(double.IsFinite(_u0) && double.IsFinite(_u1) && double.IsFinite(_v0) && double.IsFinite(_v1)) || _u1 <= _u0 || _v1 <= _v0)
            {
                Empty = true;
                return;
            }
            int n = Samples;
            double step = 0;
            for (int a = 0; a < n; a++)
            {
                for (int b = 0; b < n; b++)
                {
                    var (u, v) = Uv(a * n + b);
                    Surface.D0(u, v, out Point3D p);
                    Points[a * n + b] = p;
                    box.Add(p);
                    if (a > 0)
                    {
                        step = Math.Max(step, p.DistanceTo(Points[(a - 1) * n + b]));
                    }
                    if (b > 0)
                    {
                        step = Math.Max(step, p.DistanceTo(Points[a * n + b - 1]));
                    }
                }
            }
            Box = box;
            Step = step;
            box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
            Size = Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
            Empty = !double.IsFinite(Size) || !double.IsFinite(step);
            _scale = Size;
        }

        // A step of the grid in each parameter
        internal double StepU => (_u1 - _u0) / (Samples - 1);
        internal double StepV => (_v1 - _v0) / (Samples - 1);

        internal (double U, double V) Uv(int index)
        {
            int a = index / Samples, b = index % Samples;
            return (_u0 + (_u1 - _u0) * a / (Samples - 1), _v0 + (_v1 - _v0) * b / (Samples - 1));
        }

        internal void Clamp(ref double u, ref double v)
        {
            u = Math.Clamp(u, _u0, _u1);
            v = Math.Clamp(v, _v0, _v1);
        }

        internal bool Within(double u, double v) => u >= _u0 && u <= _u1 && v >= _v0 && v <= _v1;

        // On an end of either range, to 1e-9 of it
        internal bool OnEnd(double u, double v)
        {
            double eu = 1e-9 * (_u1 - _u0), ev = 1e-9 * (_v1 - _v0);
            return u - _u0 <= eu || _u1 - u <= eu || v - _v0 <= ev || _v1 - v <= ev;
        }

        internal bool Inside(double u, double v) => _context.IsPointInFace(_face, new Point2D(u, v));

        // The local projection of q on the surface by Newton's method from (u, v): true, with the distance, where it settles
        // inside the ranges with the miss normal to the surface; false where it doesn't (no proof may rest on it)
        internal bool Project(Point3D q, ref double u, ref double v, out double distance, out double side)
        {
            distance = double.PositiveInfinity;
            side = 0;
            Span<double> m = stackalloc double[4];
            Span<double> rhs = stackalloc double[2];
            for (int k = 0; k < 30; k++)
            {
                if (!Within(u, v))
                {
                    return false;
                }
                Surface.D1(u, v, out Point3D s, out Vector3D su, out Vector3D sv);
                var r = new Vector3D(s.X - q.X, s.Y - q.Y, s.Z - q.Z);
                distance = r.Magnitude;
                double gu = su.Dot(r), gv = sv.Dot(r);
                double lu = su.Magnitude, lv = sv.Magnitude;
                if (lu < 1e-12 || lv < 1e-12)
                {
                    return false;
                }
                // Settled: the miss is normal to the surface to 1e-9 of its length, or is itself down to the rounding of
                // the points' coordinates, 8 ulps of the largest (a point on the surface, as along a tangential contact,
                // has a miss of rounding in every direction, and no step moves it). Review 2, B1: 1e-12 of them was
                // 4500 ulps, 1e-6 at 1e6
                double largest = Math.Max(Math.Max(Math.Abs(q.X), Math.Abs(q.Y)), Math.Max(Math.Abs(q.Z), _scale));
                double rounding = 8 * (Math.BitIncrement(largest) - largest);
                if (Math.Abs(gu) <= lu * (1e-9 * distance + rounding) && Math.Abs(gv) <= lv * (1e-9 * distance + rounding))
                {
                    // The distance along the normal only (review 2, B1): the miss the floor leaves along the surface, 1e-6
                    // at coordinates of 1e6, isn't a gap, and the surface's distance there is the normal part to second order
                    Vector3D normal = su.Cross(sv);
                    double ln = normal.Magnitude;
                    if (ln > 0)
                    {
                        side = r.Dot(normal) / ln;
                        distance = Math.Abs(side);
                    }
                    return !OnEnd(u, v) || distance == 0;
                }
                (m[0], m[1], m[2], m[3]) = (su.Dot(su), su.Dot(sv), su.Dot(sv), sv.Dot(sv));
                (rhs[0], rhs[1]) = (-gu, -gv);
                if (!Solve(m, rhs))
                {
                    return false;
                }
                double nu = Math.Clamp(u + rhs[0], _u0, _u1), nv = Math.Clamp(v + rhs[1], _v0, _v1);
                if (nu == u && nv == v)
                {
                    return false;
                }
                (u, v) = (nu, nv);
            }
            return false;
        }
    }
}
