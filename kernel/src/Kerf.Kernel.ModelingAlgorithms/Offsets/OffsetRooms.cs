// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Whether an offset lost a room with the faces the engine threw away (decision 89303). It keeps the shells of the moved faces that
/// close, and drops any other without a word, taking it for one the offset swallows. Where one face of a small room came out wrong,
/// the room's other faces go with it, and the solid comes out valid with the room filled in.
/// </summary>
/// <remarks>
/// <para>The faces dropped lie where the rooms' walls would, and so do the kept faces' own offsets. Points of both are looked at: of those no nearer
/// than the thickness to any kept face, one carried a little off, either way, that is past the wall of every kept face by the one
/// rule of where a wall can be (<see cref="OffsetWalls.Beyond"/>), on the side the offset is made on, must be empty in a wall and
/// kept in a solid moved inwards. Where the result has it the other way a room is lost: a proof. A pass isn't: a room narrower than the
/// points are apart can be missed.</para>
/// <para><b>What it doesn't see:</b> of a solid moved inwards and opened at a flat face with a round beside it, the space from that opening down to the
/// thickness, with either join: a room filled in there passes, with nothing said, but for some of those a wall much wider than the round has with round
/// joins. With mitred joins the space just beneath can be missed too. Beside sharp edges it is seen.</para>
/// <para><b>How far past the walls</b> a point must be is told from what is measured here, distances to the solid's own surfaces, and never from a
/// tolerance recorded on a face, an edge or a corner: that says how far off a thing may be, not that it is. A hundred-thousandth of
/// the thickness will do (<see cref="Sight"/>): on a wide plate a room that shallow still counts. Such a point is asked
/// besides whether a face of the result is near it (<see cref="Past"/>): a wall that is a little out has its face right beside the point, and a room
/// filled in, or a piece left out, has none. A point past the walls that proves nothing is said, with where it is and how deep
/// (<see cref="OffsetDiagnostics.Unverified"/>, a warning).</para>
/// <para>The work is counted, never timed, and most points are settled by a bound: where the count runs out, the result can't be vouched for,
/// and the same warning says that.</para>
/// </remarks>
internal static class OffsetRooms
{
    // In thicknesses: how far past the walls a point is that proves a room whatever is beside it, and how far a point less far past them must lie
    // from every face of the result to prove one
    private const double Past = 0.01;

    // How far past the walls a point must be at all, in thicknesses, and at least, in mm: well over what the distances are measured to (some 1e-9), and
    // over the 1e-7 within which the engine takes two points for one
    private const double Sight = 1e-5, Least = 1e-6;

    // The same, in thicknesses, where a freeform face is among the nearest: it may stand for a round it was fitted to, and the room be there only by
    // the fit. It rests on this: the fits this kernel makes are to 1e-4 mm or better, and those of most files to 1e-3, a thousandth of a wall of 1.
    // A looser fit isn't known by anything the face holds. So beside a freeform face a shallower room is said, and no proof
    private const double Fitted = 1e-3;

    // The most of a recorded tolerance that is taken for how near a point is to a face, in thicknesses; and how many of them are
    private const double Banded = 1e-3, Tolerant = 10;

    // How far off a face its points are carried, in those margins: a shallow room is found by the first, and a room behind a mitre,
    // whose faces lie further off than the thickness, by the others
    private static readonly double[] Steps = [1.25, 4, 16];

    // And in the least depth a room is told at, for a room shallower than the first of those
    private static readonly double[] Fine = [1.25 * Fitted / Sight, 1.25];

    // Points a side of a face, at least and at most, as far apart as half the thickness between; at most of a kept face's offset, where something was dropped
    private const int Fewest = 6, Most = 24, MostOwn = 12;

    // Of the points of a face, those at which its wall is asked after, those climbed from, and those they are chosen from; the most steps of a climb
    private const int Climbed = 2, Asked = 24, Tried = 12, Climb = 40;

    // The rounds the points are looked at in, those of each spread over every face
    private const int Rounds = 16;

    // The work of a step, in microseconds or so, and the most of it: so much, and more for each face kept
    private const int Bounded = 1, Grid = 12, Gridded = 900, Classed = 300, Measured = 300, Walled = 1200, PatchesInOne = 2, MadePerFace = 600, Halved = 20, Searched = 1500;
    private const long Budget = 1_500_000, BudgetPerFace = 40_000;

    /// <summary>The work this thread's last check counted, for the tests.</summary>
    [ThreadStatic]
    internal static long s_work;

    /// <summary>The most work allowed in place of the usual, where a test sets it.</summary>
    internal static readonly AsyncLocal<long?> Allowed = new();

    /// <summary>
    /// The error where <paramref name="result"/>, the right way out, is found to have lost a room; the warning <c>offset.unverified</c> where that couldn't be
    /// told, for the work it takes or for what lies beside a point past the walls; or null.
    /// </summary>
    internal static Diagnostic? Lost(Shape input, IReadOnlyCollection<Face> openings, double distance, JoinKind join, IReadOnlyList<Face> dropped, Shape result,
                                     bool isWall, string what, CancellationToken cancellationToken, bool remade = false)
    {
        s_work = 0;
        if (result.IsDefault || input.AllSolids().Length == 0 || result.AllSolids().Length == 0)
        {
            return null;
        }
        // A solid moved inwards keeps what is past every wall; a wall, and a solid moved outwards, is empty there
        Containment wrong = !isWall && distance < 0 ? Containment.Out : Containment.In, side = distance < 0 ? Containment.In : Containment.Out;
        double asked = Math.Abs(distance), tolerance = Math.Min(Banded * asked, Math.Max(FaceTolerance(input), FaceTolerance(result)));
        double margin = Past * asked, fine = Math.Max(Sight * asked, Least), fitted = Math.Max(Fitted * asked, fine);
        BoundingBox box = input.BoundsOrThrow(optimal: false);
        if (asked <= 4 * fine || box.IsEmpty)
        {
            return Untold(box.IsEmpty ? "the solid's size isn't known" : string.Create(CultureInfo.InvariantCulture, $"{asked:G6} is too small a distance for the check to measure"));
        }
        // The deepest of the points past the walls that proved nothing, with what is known of it
        (Point3D At, double Depth, string Why)? doubt = null;
        // Outwards the offset lies up to the distance outside the solid, and a mitre further
        BoundingBox within = distance > 0 ? box.Enlarged(3 * asked) : box;
        Face[] kept = [.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f)))];
        // Of such a result only the openings are asked about: one left shut is no matter of how near the walls are. Walls that only just come apart
        // leave a shallow room, so a little more than twice the thickness
        bool apart = !remade && dropped.Count == 0 && Apart(kept, 2.2 * asked, round: join == JoinKind.Arc, inwards: distance < 0);
        if (apart && (distance > 0 || openings.Count == 0))
        {
            return null;
        }
        // The walls that count at a point. Straight behind a flat opening those of the faces that meet it at a hollow edge don't: they end
        // at its plane (decision 89306)
        var all = new Walls([.. kept.Select(static f => new Bound(f))], input, openings, distance, join);
        Lid[] lids = distance < 0 && openings.Count > 0 ? Lid.Of(openings, all, new FaceTolerances(tolerance, margin)) : [];
        // Between two openings with a round between them the wall stays, however far from every face kept (decision 89314)
        OffsetCorners? corners = isWall && distance < 0 ? OffsetCorners.Of(openings, kept, asked) : null;
        long work = 0, budget = Allowed.Value ?? Budget + BudgetPerFace * kept.Length;
        Sides given = new(input, tolerance), got = new(result, tolerance);
        int touching = 0;
        double loosest = -1;
        FaceDistances? nearest = null;
        // The result's faces whose points can be told at once: a point on one has the room it is the wall of
        Bound[] made = [.. result.AllFaces().Select(static f => new Bound(f)).Where(static f => f.Elementary)];

        var seeds = new List<(Point3D On, Vector3D Normal)>[Rounds];
        for (int i = 0; i < Rounds; i++)
        {
            seeds[i] = [];
        }
        bool closely = remade || dropped.Count > 0;
        // The faces that run on smoothly from an opening have walls that go straight in from its edge (decision 75003), no measure of a thin one
        Face[] rounds = closely && openings.Count > 0 ? [.. OffsetWalls.Smooth(kept, openings)] : [];
        var held = new List<(Point3D From, Point3D At, Face Of)>();
        var climbs = new List<Point3D>();
        Bound[] shut = closely && distance < 0 ? [.. openings.Select(static o => new Bound(o))] : [];
        foreach (Face face in dropped)
        {
            Seed(face, 0, Most);
        }
        foreach (Face face in apart ? [] : kept)
        {
            Seed(face, distance, closely ? MostOwn : Fewest);
        }
        // An opening the wall was left standing across is found at the opening itself
        foreach (Face face in distance < 0 ? openings : [])
        {
            Seed(face, 0, MostOwn, isOpening: true);
        }
        // A mitre is as much of the wall as what is beside a face, and no measure to the faces misses it
        if (!apart && join != JoinKind.Arc && (distance < 0 || openings.Count == 0))
        {
            held.AddRange(all.Whole.Mitres(3 * margin).Where(m => Before(m.At) is null && Holds(within, m.At)));
        }
        // A passage may be bounded only by walls run on past their faces, as where a boss stands over the brim of a pocket, and then no face's offset lies in
        // it: it starts where two walls meet. In a result that has it two of its faces meet there
        if (!apart && join != JoinKind.Arc && (distance < 0 || openings.Count == 0))
        {
            int tip = 0;
            foreach ((Point3D at, Vector3D apartFrom) in all.Whole.Tips())
            {
                if (Holds(within, at) && !Met(at))
                {
                    seeds[tip++ % Rounds].Add((at, apartFrom));
                }
            }
        }
        foreach ((Point3D from, Point3D at, Face of) in held)
        {
            if (work > budget)
            {
                break;
            }
            if (Lacks(from, at, of))
            {
                s_work = work;
                return Thin(at, of);
            }
        }
        if (work > budget)
        {
            return Spent();
        }
        foreach (List<(Point3D On, Vector3D Normal)> round in seeds)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            foreach ((Point3D on, Vector3D normal) in round)
            {
                bool right = false;
                for (int k = 0; k < Steps.Length + Fine.Length && !right; k++)
                {
                    foreach (int way in (ReadOnlySpan<int>)[1, -1])
                    {
                        Point3D p = on + normal * (way * (k < Steps.Length ? Steps[k] * margin : Fine[k - Steps.Length] * fine));
                        if (work > budget)
                        {
                            return Spent();
                        }
                        if (Holds(within, p) && Lies(p, ref right))
                        {
                            s_work = work;
                            return Said(p);
                        }
                    }
                }
            }
        }
        // A room narrower than the points are apart may lie between them: from the best of each face's, to where the walls are furthest
        var seen = new List<Point3D>();
        foreach (Point3D start in climbs)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            if (work > budget)
            {
                return Spent();
            }
            if (Top(start) is { } top)
            {
                s_work = work;
                return Said(top);
            }
        }
        s_work = work;
        return doubt is { } unsure ? Doubted(unsure.At, unsure.Depth, unsure.Why) : null;

        // Up from a point, away from the nearest walls, to where they are furthest: the point there, where it proves a room lost
        Point3D? Top(Point3D p)
        {
            double step = asked / 4, clear = Clear(p, step, out Vector3D away);
            bool asking = true;
            for (int k = 0; k < Climb && step > fine / 4 && work <= budget; k++)
            {
                // The walls leave no room that a few such steps reach
                if (step < margin / 4 && clear + 8 * step < asked)
                {
                    return null;
                }
                if (asking && clear > asked + 3 * margin)
                {
                    asking = false;
                    if (Ask(p) is { } known)
                    {
                        return known ? p : null;
                    }
                }
                Point3D next = p + away * step;
                if (away.Magnitude > 0.5 && Holds(within, next) && Clear(next, step, out Vector3D on) is var further && further > clear)
                {
                    (p, clear, away) = (next, further, on);
                }
                else
                {
                    step /= 2;
                    clear = Clear(p, step, out away);
                }
            }
            return clear > asked + 1.25 * fine && Ask(p) is true ? p : null;
        }

        // Whether a room at the point is lost, or there; null where it isn't told
        bool? Ask(Point3D p)
        {
            if (seen.Exists(s => s.DistanceTo(p) < margin))
            {
                return false;
            }
            bool right = false;
            if (Lies(p, ref right))
            {
                return true;
            }
            if (!right)
            {
                return null;
            }
            seen.Add(p);
            return false;
        }

        // How far the nearest wall is from a point, and the way from those nearest. An opening counts as further by the thickness: the
        // room beneath it comes up to it, and no further
        double Clear(Point3D p, double band, out Vector3D away)
        {
            Bound[] walls = At(p).Bounds;
            double least = double.PositiveInfinity;
            Vector3D sum = default;
            for (int pass = 0; pass < 2; pass++)
            {
                for (int i = 0; i < walls.Length + shut.Length; i++)
                {
                    bool lid = i >= walls.Length;
                    Bound wall = lid ? shut[i - walls.Length] : walls[i];
                    double more = lid ? asked : 0, limit = pass == 0 ? least : least + band / 2;
                    double far = wall.To(p, limit - more, out Point3D foot, ref work) + more;
                    if (pass == 0)
                    {
                        least = Math.Min(least, far);
                    }
                    else if (far <= limit && far - more > 1e-9)
                    {
                        sum += new Vector3D(foot, p) / (far - more);
                    }
                }
            }
            away = sum.Magnitude > 1e-6 ? sum / sum.Magnitude : default;
            return least;
        }

        Diagnostic Spent()
        {
            s_work = work;
            return Untold("the check ran out of the work it is allowed");
        }

        Diagnostic Untold(string why) => Diagnostic.Warning(OffsetDiagnostics.Unverified,
            $"{what} couldn't be checked for {(wrong == Containment.Out ? "a small piece left out" : "a small gap filled in")}: {why}.");

        Diagnostic Doubted(Point3D at, double depth, string why) => Diagnostic.Warning(OffsetDiagnostics.Unverified, string.Create(CultureInfo.InvariantCulture,
            $"{what} couldn't be checked for {(wrong == Containment.Out ? "a small piece left out" : "a small gap filled in")} at {LocalFrame.Said(at, static c => c.ToString("G6", CultureInfo.InvariantCulture))}: that point lies {depth:G3} further than {asked:G6} from every face kept, {why}."))
            .WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z).WithValue("depth", depth);

        void Doubt(Point3D p, double depth, string but)
        {
            if (doubt is null || depth > doubt.Value.Depth)
            {
                doubt = (p, depth, but);
            }
        }

        // Whether a point proves a room lost, the cheapest of the questions first; and whether it is past the walls, by the bounds, and the
        // result has it right: then the room of the face it was carried off is there
        bool Lies(Point3D p, ref bool right)
        {
            Lid? lid = Before(p);
            Walls walls = lid?.Behind ?? all;
            if (walls.Nearer(p, asked + fine, ref work))
            {
                return false;
            }
            bool isTold = true;
            try
            {
                // The input first: many of the dropped faces' points are outside it, and the result has more faces to ask
                if (given.Side(p, Classed / 4, ref work) != side)
                {
                    return false;
                }
                if (got.Side(p, Classed, ref work) is var there && there != wrong)
                {
                    // On a face of the result it is neither: a point further off will tell
                    right = there != Containment.On;
                    return false;
                }
            }
            catch (UndecidedPointException)
            {
                // Neither a proof nor a pass: the next point
                isTold = false;
            }
            work += Measured;
            // Most points end at the first question, a dear one
            if (!walls.Exact.AllPast(p, asked + fine))
            {
                return false;
            }
            bool isFar = walls.Exact.AllPast(p, asked + margin) && IsPast(margin);
            if (!isFar && !IsPast(fine))
            {
                return false;
            }
            double depth = (walls.Exact.To(p) ?? asked) - asked;
            string holds = wrong == Containment.Out ? "and the result holds no material there, but" : "and the result holds material there, but";
            if (!isTold)
            {
                if (depth > fitted)
                {
                    Doubt(p, depth, "and whether the result holds material there couldn't be told");
                }
                return false;
            }
            if (!isFar)
            {
                // Beside a face of the result, that face is only a little out of its place, by its own fit or its corners' tolerance: said
                // from a thousandth of the thickness on
                work += Measured;
                if (!(nearest ??= new FaceDistances(result.AllFaces())).AllPast(p, margin))
                {
                    if (depth > fitted)
                    {
                        Doubt(p, depth, $"{holds} a face of the result lies right beside it, and may only be out of its place");
                    }
                    return false;
                }
                if (depth <= fitted && walls.Freeform(p, asked + fitted, ref work))
                {
                    Doubt(p, depth, $"{holds} a freeform face is nearest, and may be out by as much itself");
                    return false;
                }
            }
            if (Sure(p, wrong))
            {
                return true;
            }
            Doubt(p, depth, $"{holds} the nearest of its faces tells otherwise");
            return false;

            // Whether it is past what no distance to the faces tells: a wall that ends at an opening's plane, or a mitre
            bool IsPast(double by)
            {
                if (lid is not null)
                {
                    work += Measured;
                    if (lid.IsHeld(p, asked + by))
                    {
                        return false;
                    }
                }
                if (corners?.Holds(p, by) is true)
                {
                    return false;
                }
                work += Walled;
                return walls.Whole.Beyond(p, by, inFront: true) is not null;
            }
        }

        // Whether the result lacks a face's own wall at a point straight in from it, or out, through the solid's own side all the way
        bool Lacks(Point3D from, Point3D at, Face of)
        {
            if (Array.Exists(lids, l => l.Ends(of, at)))
            {
                return false;
            }
            try
            {
                if (got.Side(at, Classed, ref work) is var there && (there == wrong || there == Containment.On))
                {
                    return false;
                }
                foreach (double share in (ReadOnlySpan<double>)[1, 0.75, 0.5, 0.25, 0.05])
                {
                    if (given.Side(from + (at - from) * share, Classed, ref work) != side)
                    {
                        return false;
                    }
                }
            }
            catch (UndecidedPointException)
            {
                return false;
            }
            // A gap at a loose corner tells a line through it the wrong side
            return !Loose() && Sure(at, wrong == Containment.In ? Containment.Out : Containment.In);
        }

        Diagnostic Thin(Point3D at, Face of) => Diagnostic.Error(OffsetDiagnostics.FaceLeftOut, string.Create(CultureInfo.InvariantCulture,
            $"{what} is wrong: {(isWall ? "its wall lacks material" : distance < 0 ? "it keeps material" : "it lacks material")} at {LocalFrame.Said(at, static c => c.ToString("G6", CultureInfo.InvariantCulture))}, nearer to {OffsetReach.Describe(of)}, or to that face run on in a mitre, than {asked:G6}."))
            .WithShapes([of]).WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z);

        bool Loose() => (loosest = loosest >= 0 ? loosest : result.AllVertices().Select(static v => Tool.Tolerance(v)).Concat(result.AllEdges().Select(static e => Tool.Tolerance(e))).DefaultIfEmpty(0).Max()) > margin;

        // The classifier's word is no proof alone. A result whose corners the engine holds together by a tolerance has gaps there, and a line that goes
        // through one tells the side of a point wrongly, however far off (decision 75004); and beside a fitted face at a rounded corner it has been
        // seen to tell it wrongly with no such gap. So the nearest of the result's faces must tell the same: of those that are equally near, as at an
        // edge, the one that looks most straight at the point
        bool Sure(Point3D p, Containment there)
        {
            work += Measured;
            nearest ??= new FaceDistances(result.AllFaces());
            if (nearest.To(p, out _, out Point3D foot) is not { } away)
            {
                return false;
            }
            // Before or behind there, not of the face's surface run on: round a bore the surface's far side is nearer, and tells the other way
            double before = 0;
            foreach (Face at in nearest.Within(p, away + Math.Max(tolerance, Loose() ? Math.Min(loosest, away / 10) : 0)))
            {
                if (OffsetWalls.Before(at, foot, p) is { } far && Math.Abs(far) > Math.Abs(before))
                {
                    before = far;
                }
            }
            return there == Containment.In ? before < 0 : before > 0;
        }

        Walls At(Point3D p) => Before(p)?.Behind ?? all;

        // The opening a point is straight behind
        Lid? Before(Point3D p)
        {
            foreach (Lid lid in lids)
            {
                if (lid.IsBefore(p, ref work))
                {
                    return lid;
                }
            }
            return null;
        }

        // Whether a point is on a face of the result
        bool Found(Point3D p)
        {
            for (int k = 0; k < made.Length; k++)
            {
                int i = (touching + k) % made.Length;
                work += k % 16 == 0 ? Bounded : 0;
                if (made[i].Holds(p, margin / 10, ref work))
                {
                    touching = i;
                    return true;
                }
            }
            return false;
        }

        // Whether two of the result's elementary faces meet at a point, and not smoothly
        bool Met(Point3D p)
        {
            Vector3D? first = null;
            for (int k = 0; k < made.Length; k++)
            {
                work += k % 16 == 0 ? Bounded : 0;
                if (made[k].Holds(p, margin / 10, ref work) && OffsetWalls.Normal(made[k].Face, p) is { } normal)
                {
                    if (first is { } other && other.Cross(normal).Magnitude > 0.01)
                    {
                        return true;
                    }
                    first ??= normal;
                }
            }
            return false;
        }

        // The points of a face, or of its offset, no nearer than the thickness to any kept face, and on none of the result's
        void Seed(Face face, double off, int most, bool isOpening = false)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            if (work > budget)
            {
                return;
            }
            FaceSurfaceAdaptor surface = new(face, false);
            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            if (!(double.IsFinite(u0) && double.IsFinite(u1) && double.IsFinite(v0) && double.IsFinite(v1)))
            {
                return;
            }
            if (surface.GetType() == SurfaceKind.Plane && !Clipped(surface, within, ref u0, ref u1, ref v0, ref v1))
            {
                return;
            }
            surface.D1((u0 + u1) / 2, (v0 + v1) / 2, out _, out Vector3D alongU, out Vector3D alongV);
            int us = Count(alongU.Magnitude * (u1 - u0)), vs = Count(alongV.Magnitude * (v1 - v0));
            // A face the engine left untrimmed, or trimmed wrongly, may be wanted anywhere; the solid's own only where they are
            FClass2d? inside = off != 0 || isOpening ? new FClass2d(face, Tolerances.Linear) : null;
            // Where the result has a face over an opening it may be shut, and elsewhere it is open
            bool elementary = surface.GetType() is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus;
            double outward = face.Orientation == Orientation.Reversed ? -1 : 1;
            var some = new List<Point3D>();
            int walled = 0;
            for (int i = 0; i < us; i++)
            {
                for (int j = 0; j < vs; j++)
                {
                    double u = u0 + (u1 - u0) * (i + 0.5) / us, v = v0 + (v1 - v0) * (j + 0.5) / vs;
                    if (inside is not null && inside.Perform(new Point2D(u, v)) != Containment.In)
                    {
                        continue;
                    }
                    surface.D1(u, v, out Point3D on, out Vector3D du, out Vector3D dv);
                    Vector3D normal = du.Cross(dv);
                    if (!(normal.Magnitude > 1e-12))
                    {
                        continue;
                    }
                    normal *= outward / normal.Magnitude;
                    Point3D foot = on;
                    on += normal * off;
                    // On a face of the result first: that is most of them, and the cheapest told
                    if (!Holds(within, on) || !(isOpening && !elementary) && Found(on) != isOpening)
                    {
                        continue;
                    }
                    // In another's wall no face of the result need be there, but the face's own wall must be
                    if (closely && off != 0 && walled < Asked && (distance < 0 || openings.Count == 0) && !rounds.Any(r => r.IsSame(face)))
                    {
                        walled++;
                        held.Add((foot, foot + normal * (Math.Sign(off) * (asked - 3 * margin)), face));
                    }
                    if (closely && !isOpening)
                    {
                        some.Add(on);
                    }
                    if (!At(isOpening ? on - normal * margin : on).Nearer(on, asked - margin / 2, ref work))
                    {
                        seeds[(5 * i + 3 * j) % Rounds].Add((on, normal));
                    }
                }
            }
            if (some.Count > 0)
            {
                climbs.AddRange(Enumerable.Range(0, Math.Min(some.Count, Tried)).Select(i => some[(int)((i + 0.5) * some.Count / Math.Min(some.Count, Tried))])
                    .Select(p => (At: p, Clear: Clear(p, 0, out _))).OrderByDescending(static p => p.Clear).Take(Climbed).Select(static p => p.At));
            }

            int Count(double length) => (int)Math.Clamp(Math.Ceiling(length / (asked / 2)), Fewest, most);
        }

        Diagnostic Said(Point3D p)
        {
            string at = LocalFrame.Said(p, static c => c.ToString("G6", CultureInfo.InvariantCulture)), number = asked.ToString("G6", CultureInfo.CurrentCulture);
            string why = wrong == Containment.Out
                ? $"it lacks material at {at}, though that is further than the {number} it was moved inwards from every face of the input, so a piece of the offset there was left out"
                : isWall ? $"it has material at {at}, though that is further than its thickness of {number} from every face kept, so a room there is filled in"
                : $"it has material at {at}, though that is further than the {number} it was moved outwards from every face of the input, so a gap there is filled in";
            return Diagnostic.Error(OffsetDiagnostics.FaceLeftOut, $"{what} is wrong: {why}.").WithValue("x", p.X).WithValue("y", p.Y).WithValue("z", p.Z);
        }
    }

    /// <summary>
    /// The error where the wall of a face kept, nearer than the thickness across a flat opening, would or wouldn't come back behind the opening's plane
    /// with round joins, and the two give different solids (decision 89308); or null.
    /// </summary>
    internal static Diagnostic? Unsettled(Shape input, IReadOnlyCollection<Face> openings, double distance, string what, CancellationToken cancellationToken)
    {
        double asked = -distance, tolerance = Math.Min(Banded * asked, FaceTolerance(input)), fine = Tolerant * tolerance, margin = Past * asked;
        Walls? all = null;
        long work = 0;
        foreach (Face opening in openings)
        {
            if (new FaceSurfaceAdaptor(opening, false) is var plane && plane.GetType() != SurfaceKind.Plane)
            {
                continue;
            }
            Vector3D up = OffsetPlugs.Normal(opening);
            Point3D on = opening.AllVertices().First().Point;
            double Above(Point3D p) => new Vector3D(on, p).Dot(up);
            BoundingBox near = opening.BoundsOrThrow(optimal: false).Enlarged(asked);
            // All of those across the opening together: a lip of two strips, or a ring of many, is held by no one of them alone
            var beyond = new List<(Face Of, double Gap)>();
            foreach (Face face in input.AllFaces())
            {
                if (!openings.Any(o => o.IsSame(face)) && near.Intersects(face.BoundsOrThrow(optimal: false)) && Rim(face).Any(p => Above(p) > 10 * tolerance)
                    && !face.AllEdges().Any(e => opening.AllEdges().Any(o => o.IsSame(e))) && ((Shape)opening).Distance(face).TryGetValue(out DistanceResult? gap) && gap.Value < asked - fine)
                {
                    beyond.Add((face, gap.Value));
                }
            }
            foreach ((Face across, double gap) in beyond)
            {
                all ??= new Walls([.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f))).Select(static f => new Bound(f))], input, openings, distance, JoinKind.Arc);
                // Behind the opening's plane the faces that rise from its edge hold nothing (decision 89306)
                Walls others = all.But([.. beyond.Select(static b => b.Of), .. all.Whole.Ending.Where(e => e.Lid.IsSame(opening)).Select(static e => e.Side).Where(f => Rim(f).All(p => Above(p) > -10 * tolerance))]);
                var bound = new Bound(opening);
                // Whether a face nearer a point than the thickness is seen from it across the opening; null where it isn't so near
                bool? IsAcross(Face face, Point3D p, double depth)
                {
                    if (!face.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? found) || found.Solutions.IsDefaultOrEmpty)
                    {
                        return false;
                    }
                    Point3D from = found.Solutions[0].PointOnA;
                    double there = Above(from);
                    return found.Value >= asked ? null : there > tolerance && bound.Holds(p + (from - p) * (depth / (depth + there)), 10 * tolerance, ref work);
                }
                BrepTools.UVBounds(opening, out double u0, out double u1, out double v0, out double v1);
                if (!Clipped(plane, across.BoundsOrThrow(optimal: false).Enlarged(asked), ref u0, ref u1, ref v0, ref v1))
                {
                    continue;
                }
                plane.D1(u0, v0, out _, out Vector3D du, out Vector3D dv);
                int us = Count(du.Magnitude * (u1 - u0)), vs = Count(dv.Magnitude * (v1 - v0));
                for (int i = 0; i < us * vs; i++)
                {
                    Cancellation.ThrowIfRequested(cancellationToken);
                    Point3D at = plane.Value(u0 + (u1 - u0) * (i % us + 0.5) / us, v0 + (v1 - v0) * (i / us + 0.5) / vs);
                    if (!bound.Holds(at, 10 * tolerance, ref work))
                    {
                        continue;
                    }
                    foreach (double depth in (ReadOnlySpan<double>)[Math.Min(2 * margin, (asked - gap) / 2), asked / 4, asked / 2])
                    {
                        Point3D p = at - up * depth;
                        // Not across the opening, it is held by that face whichever way it is, and so it is by any other
                        if (!others.Nearer(p, asked + margin, ref work) && IsAcross(across, p, depth) == true && !beyond.Exists(b => IsAcross(b.Of, p, depth) == false)
                            && Decided(p) && others.Exact.AllPast(p, asked + margin))
                        {
                            string far = gap.ToString("G6", CultureInfo.InvariantCulture);
                            return Diagnostic.Error(OffsetDiagnostics.Unverified, string.Create(CultureInfo.InvariantCulture,
                                $"{what} isn't made with round joins: {OffsetReach.Describe(across)} is kept, and lies {far} across the opening, nearer than the wall's thickness of {asked:G6}. Whether its wall, rounded about its edge, comes back behind the opening isn't settled, and the two give different solids. Open that face too, or give a wall thinner than {far}."))
                                .WithShapes([across, opening]).WithValue("gap", gap).WithValue("thickness", asked).WithValue("x", p.X).WithValue("y", p.Y).WithValue("z", p.Z);
                        }
                    }
                }
            }
        }
        return null;

        int Count(double length) => (int)Math.Clamp(Math.Ceiling(length / (asked / 8)), Fewest, 2 * Most);

        bool Decided(Point3D p)
        {
            try
            {
                return KeptClassifiers.Decided(input, p, tolerance) == Containment.In;
            }
            catch (UndecidedPointException)
            {
                return false;
            }
        }
    }

    // Whether no two of the faces but neighbors come that near, nor one that curves about the solid to itself, by their boxes. No room can then
    // come between walls that aren't each other's neighbors, and the engine, which dropped nothing, made each (decision 89303). With mitred joins a
    // curved face's wall is carried on straight past its edge, or round, and the engine has filled the room between the two: only of flat faces, and
    // round holes inwards, is nothing asked there
    private static bool Apart(Face[] faces, double near, bool round, bool inwards)
    {
        BoundingBox[] boxes = [.. faces.Select(static f => f.BoundsOrThrow(optimal: false))];
        var corners = new HashSet<Shape>?[faces.Length];
        for (int i = 0; i < faces.Length; i++)
        {
            FaceSurfaceAdaptor surface = new(faces[i], false);
            if (boxes[i].IsEmpty || surface.GetType() != SurfaceKind.Plane && !(IsBore(surface, faces[i]) && (round || inwards)) && (!round || Smallest(boxes[i]) < near))
            {
                return false;
            }
        }
        for (int i = 0; i < faces.Length; i++)
        {
            BoundingBox wide = boxes[i].Enlarged(near);
            for (int j = i + 1; j < faces.Length; j++)
            {
                if (wide.Intersects(boxes[j]) && !Corners(i).Overlaps(Corners(j)))
                {
                    return false;
                }
            }
        }
        return true;

        HashSet<Shape> Corners(int i) => corners[i] ??= new HashSet<Shape>(faces[i].AllVertices().Select(static v => (Shape)v), ShapeComparer.Same);

        static double Smallest(BoundingBox box) => Math.Min(box.Maximum.X - box.Minimum.X, Math.Min(box.Maximum.Y - box.Minimum.Y, box.Maximum.Z - box.Minimum.Z));

        // The side of a round hole: the solid is all outside it
        static bool IsBore(FaceSurfaceAdaptor surface, Face face) =>
            surface.GetType() == SurfaceKind.Cylinder && face.Orientation == Orientation.Reversed == surface.Cylinder().CoordinateSystem.IsRightHanded;
    }

    private static double FaceTolerance(Shape shape) => shape.AllFaces().Select(static f => Tool.Tolerance(f)).Append(Tolerances.Linear).Max();

    private static bool Holds(in BoundingBox box, in Point3D p) =>
        p.X >= box.Minimum.X && p.X <= box.Maximum.X && p.Y >= box.Minimum.Y && p.Y <= box.Maximum.Y && p.Z >= box.Minimum.Z && p.Z <= box.Maximum.Z;

    // A plane's parameters are lengths, and those of a face the engine left untrimmed run far past the solid: no further than the box's
    // corners lie. False where nothing is left
    private static bool Clipped(FaceSurfaceAdaptor plane, BoundingBox box, ref double u0, ref double u1, ref double v0, ref double v1)
    {
        plane.D1(0, 0, out Point3D origin, out Vector3D du, out Vector3D dv);
        (double a0, double a1, double b0, double b1) = (double.PositiveInfinity, double.NegativeInfinity, double.PositiveInfinity, double.NegativeInfinity);
        for (int k = 0; k < 8; k++)
        {
            var corner = new Point3D((k & 1) == 0 ? box.Minimum.X : box.Maximum.X, (k & 2) == 0 ? box.Minimum.Y : box.Maximum.Y, (k & 4) == 0 ? box.Minimum.Z : box.Maximum.Z);
            Vector3D to = corner - origin;
            double a = to.Dot(du) / du.Dot(du), b = to.Dot(dv) / dv.Dot(dv);
            (a0, a1, b0, b1) = (Math.Min(a0, a), Math.Max(a1, a), Math.Min(b0, b), Math.Max(b1, b));
        }
        (u0, u1, v0, v1) = (Math.Max(u0, a0), Math.Min(u1, a1), Math.Max(v0, b0), Math.Min(v1, b1));
        return u1 > u0 && v1 > v0;
    }

    private readonly record struct FaceTolerances(double Tolerance, double Margin);

    // The side of a solid each point is on. A classifier isn't kept for a shape not frozen, nor where it kept a fit past its tolerance, and making
    // one for every point of a freeform result took minutes: after the second, one made here is asked, as one kept would be
    private sealed class Sides(Shape solid, double tolerance)
    {
        private readonly int _faces = solid.AllFaces().Length;
        private SolidClassifier? _own;
        private int _made;

        // A line across a freeform face is proved by its patches, many of them where it runs along the face, and one is aimed at a point of a face
        // clear of its edges, which a spline edge is asked by the parts of its spans and then by a search along it
        public Containment Side(Point3D p, int least, ref long work)
        {
            int patches = RayProof.s_patches, made = KeptClassifiers.s_made, halved = SplineHull.s_halvedAway, searched = SplineHull.s_extremaAsked;
            try
            {
                if (_own is null && _made < 2)
                {
                    return KeptClassifiers.Decided(solid, p, tolerance);
                }
                if (_own is null)
                {
                    work += MadePerFace * _faces;
                    _own = new SolidClassifier(solid) { KeptForLater = true };
                }
                _own.Perform(p, tolerance);
                return _own.State();
            }
            catch
            {
                // Part made
                _own = null;
                throw;
            }
            finally
            {
                bool isMade = KeptClassifiers.s_made != made;
                _made += isMade ? 1 : 0;
                work += least + unchecked(RayProof.s_patches - patches) / PatchesInOne + Halved * (long)unchecked(SplineHull.s_halvedAway - halved)
                    + Searched * (long)unchecked(SplineHull.s_extremaAsked - searched) + (isMade ? MadePerFace * _faces : 0);
            }
        }
    }

    // Some kept faces, with what tells whether a point is past their walls, the cheap and the dear
    private sealed class Walls(Bound[] bounds, Shape input, IReadOnlyCollection<Face> openings, double distance, JoinKind join)
    {
        private int _near;
        private FaceDistances? _exact;
        private OffsetWalls? _whole;

        public Bound[] Bounds => bounds;

        public FaceDistances Exact => _exact ??= new FaceDistances(bounds.Select(static b => b.Face));

        public OffsetWalls Whole => _whole ??= new OffsetWalls(input, [.. bounds.Select(static b => b.Face)], openings, distance, join);

        // Whether a face is known, by a bound, to be nearer than that, the one that last was asked first
        public bool Nearer(Point3D p, double than, ref long work)
        {
            for (int k = 0; k < bounds.Length; k++)
            {
                int i = (_near + k) % bounds.Length;
                work += k % 16 == 0 ? Bounded : 0;
                if (bounds[i].Within(p, than, ref work))
                {
                    _near = i;
                    return true;
                }
            }
            return false;
        }

        // Whether a freeform face is known to be that near
        public bool Freeform(Point3D p, double than, ref long work)
        {
            foreach (Bound bound in bounds)
            {
                if (!bound.Elementary && bound.Within(p, than, ref work))
                {
                    return true;
                }
            }
            return false;
        }

        public Walls But(IReadOnlyCollection<Face> faces) => new([.. bounds.Where(b => !faces.Any(f => f.IsSame(b.Face)))], input, openings, distance, join);
    }

    // A flat opening that faces kept meet at hollow edges, with the walls that count behind it
    private sealed class Lid(Face face, Vector3D up, Walls behind, Face[] ends, Face[] across, FaceTolerances tolerances)
    {
        private const int Looks = 6;

        private readonly Bound _bound = new(face);
        private readonly Point3D _on = face.AllVertices().First().Point;

        public Walls Behind => behind;

        // Whether a point is behind the opening's plane, where the face's wall has ended
        public bool Ends(Face of, Point3D p) => -new Vector3D(_on, p).Dot(up) > -tolerances.Margin && ends.Any(f => f.IsSame(of));

        // Whether a face on the near side of the plane holds a point straight behind the opening: not where it is seen from there only across the
        // opening, as the far wall of a slot is, whose wall goes the other way
        public bool IsHeld(Point3D p, double than)
        {
            foreach (Face face in across)
            {
                if (!face.Distance(ShapeFactory.VertexAt(p)).TryGetValue(out DistanceResult? found) || found.Solutions.IsDefaultOrEmpty)
                {
                    return true;
                }
                if (found.Value > than)
                {
                    continue;
                }
                Point3D from = found.Solutions[0].PointOnA;
                double here = -new Vector3D(_on, p).Dot(up), there = new Vector3D(_on, from).Dot(up);
                long none = 0;
                if (!(there > tolerances.Tolerance) || !_bound.Holds(p + (from - p) * (here / (here + there)), 10 * tolerances.Tolerance, ref none))
                {
                    return true;
                }
            }
            return false;
        }

        // Whether a point is straight behind the opening, on the solid's side of it
        public bool IsBefore(Point3D p, ref long work)
        {
            double depth = -new Vector3D(_on, p).Dot(up);
            return depth > tolerances.Margin / 2 && _bound.Holds(p + up * depth, 10 * tolerances.Tolerance, ref work);
        }

        public static Lid[] Of(IReadOnlyCollection<Face> openings, Walls all, FaceTolerances tolerances)
        {
            var lids = new List<Lid>();
            foreach (IGrouping<Face, Face> at in all.Whole.Ending.GroupBy(static e => e.Lid, static e => e.Side))
            {
                if (new FaceSurfaceAdaptor(at.Key, false).GetType() != SurfaceKind.Plane)
                {
                    continue;
                }
                Vector3D up = OffsetPlugs.Normal(at.Key);
                Point3D on = at.Key.AllVertices().First().Point;
                // Of these, those that nowhere come behind the opening's plane: another's wall may start there
                bool Before(Face f) => On(f).All(p => new Vector3D(on, p).Dot(up) > -10 * tolerances.Tolerance);
                Face[] ends = [.. at.Where(Before)];
                if (ends.Length > 0)
                {
                    Face[] across = [.. all.Bounds.Select(static b => b.Face).Where(f => !ends.Any(e => e.IsSame(f)) && Before(f))];
                    lids.Add(new Lid(at.Key, up, all.But([.. ends, .. across]), ends, across, tolerances));
                }
            }
            return [.. lids];
        }

        private static IEnumerable<Point3D> On(Face face)
        {
            foreach (Point3D p in Rim(face))
            {
                yield return p;
            }
            FaceSurfaceAdaptor surface = new(face, false);
            if (surface.GetType() == SurfaceKind.Plane)
            {
                yield break;
            }
            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            for (int k = 0; k < Looks * Looks; k++)
            {
                yield return surface.Value(u0 + (u1 - u0) * (k % Looks + 0.5) / Looks, v0 + (v1 - v0) * (k / Looks + 0.5) / Looks);
            }
        }
    }

    // Points along each edge of a face
    private const int Along = 24;

    private static IEnumerable<Point3D> Rim(Face face) => face.AllEdges().SelectMany(static e => Tool.Curve(e, out double first, out double last) is { } curve && double.IsFinite(first) && double.IsFinite(last)
        ? Enumerable.Range(0, Along + 1).Select(i => curve.Value(first + (last - first) * i / Along)) : []);

    /// <summary>
    /// Whether a face is known to be nearer a point than a distance, by a point of it that is: by its surface's nearest where that is known and in
    /// the face, or by the points of its edges or of a grid. No is no proof that it isn't.
    /// </summary>
    private sealed class Bound(Face face)
    {
        public Face Face => face;

        public bool Elementary => _elementary;

        private readonly bool _elementary = new FaceSurfaceAdaptor(face, false).GetType() is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere or SurfaceKind.Torus;
        private readonly Surface _surface = Tool.Surface(face)!;
        private readonly BoundingBox _box = face.BoundsOrThrow(optimal: false);
        private FClass2d? _within;
        private OffsetNearest? _nearest;
        private Point3D[]? _rim;

        /// <summary>Whether a point is on the face, of an elementary surface.</summary>
        public bool Holds(Point3D p, double by, ref long work)
        {
            if (_box.IsEmpty || p.X < _box.Minimum.X - by || p.X > _box.Maximum.X + by || p.Y < _box.Minimum.Y - by || p.Y > _box.Maximum.Y + by || p.Z < _box.Minimum.Z - by || p.Z > _box.Maximum.Z + by)
            {
                return false;
            }
            work += Bounded;
            return _surface.TryProjectNearest(p, out var foot) && foot.Point.DistanceTo(p) <= by
                && (_within ??= new FClass2d(face, Tolerances.Linear)).Perform(new Point2D(foot.U, foot.V)) != Containment.Out;
        }

        /// <summary>How far the face is from a point, with its nearest point; infinite where that is known to be over the limit. By its edges,
        /// where that is nearest, only as near as the straight lines between points of them.</summary>
        public double To(Point3D p, double limit, out Point3D foot, ref long work)
        {
            foot = p;
            if (!_box.IsEmpty)
            {
                double x = Math.Max(0, Math.Max(_box.Minimum.X - p.X, p.X - _box.Maximum.X)), y = Math.Max(0, Math.Max(_box.Minimum.Y - p.Y, p.Y - _box.Maximum.Y)),
                       z = Math.Max(0, Math.Max(_box.Minimum.Z - p.Z, p.Z - _box.Maximum.Z));
                if (!(limit > 0) || x * x + y * y + z * z > limit * limit)
                {
                    return double.PositiveInfinity;
                }
            }
            work += Bounded;
            if (!_elementary)
            {
                work += _nearest is null ? Gridded : Grid;
                return (_nearest ??= new OffsetNearest(face)).To(p, 0, out foot);
            }
            if (_surface.TryProjectNearest(p, out var at))
            {
                double away = at.Point.DistanceTo(p);
                if (away > limit)
                {
                    return double.PositiveInfinity;
                }
                if ((_within ??= new FClass2d(face, Tolerances.Linear)).Perform(new Point2D(at.U, at.V)) != Containment.Out)
                {
                    foot = at.Point;
                    return away;
                }
            }
            double least = double.PositiveInfinity;
            Point3D[] rim = _rim ??= [.. Rim(face)];
            // Each edge's points are together, and there is no line from one edge's last to the next's first
            for (int i = 0; i + 1 < rim.Length; i++)
            {
                if (i % (Along + 1) == Along)
                {
                    continue;
                }
                Vector3D line = new(rim[i], rim[i + 1]);
                double square = line.Dot(line);
                Point3D near = square > 0 ? rim[i] + line * Math.Clamp(new Vector3D(rim[i], p).Dot(line) / square, 0, 1) : rim[i];
                if (near.DistanceSquaredTo(p) is var d && d < least)
                {
                    (least, foot) = (d, near);
                }
            }
            return Math.Sqrt(least);
        }

        public bool Within(Point3D p, double than, ref long work)
        {
            if (!_box.IsEmpty)
            {
                double x = Math.Max(0, Math.Max(_box.Minimum.X - p.X, p.X - _box.Maximum.X)), y = Math.Max(0, Math.Max(_box.Minimum.Y - p.Y, p.Y - _box.Maximum.Y)),
                       z = Math.Max(0, Math.Max(_box.Minimum.Z - p.Z, p.Z - _box.Maximum.Z));
                if (x * x + y * y + z * z > than * than)
                {
                    return false;
                }
            }
            work += Bounded;
            if (!_elementary)
            {
                work += _nearest is null ? Gridded : Grid;
                return (_nearest ??= new OffsetNearest(face)).To(p, than) < than;
            }
            if (_surface.TryProjectNearest(p, out var foot))
            {
                if (foot.Point.DistanceTo(p) >= than)
                {
                    return false;
                }
                if ((_within ??= new FClass2d(face, Tolerances.Linear)).Perform(new Point2D(foot.U, foot.V)) != Containment.Out)
                {
                    return true;
                }
            }
            foreach (Point3D at in _rim ??= [.. Rim(face)])
            {
                if (at.DistanceSquaredTo(p) < than * than)
                {
                    return true;
                }
            }
            return false;
        }
    }
}
