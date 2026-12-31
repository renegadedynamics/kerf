// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Healing.Upgrade;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Faces moved onto other surfaces where the solid's faces, edges or corners change on the way: a wall past a notch or a hole beside it,
/// a face that touches another in its plane at a corner, one piece of a split face (decision 88301). What a face passes through on its
/// way is made as a solid, and fused to the solid or cut from it.
/// </summary>
/// <remarks>
/// <para>Where every face beside a flat moved one runs straight along its normal, that is the prism the face sweeps
/// (<c>ByPrism</c>). Otherwise (<c>ByCells</c>) the layer between the face's surface and the one it goes to is divided by
/// the surfaces of the faces beside it, carried on, and the pieces that stand on the face are taken.</para>
/// <para>The result is given only if each face it has that the solid hadn't lies on the moved face's new surface, or carries on a face
/// beside the moved one, its material on the same side. So a boss's top moved down past the plate it stands on, which would leave a
/// pit, isn't made, nor is a face moved out past the end of one beside it.</para>
/// </remarks>
internal static class MovedThrough
{
    private const double Near = 10 * Tolerances.Linear;

    private const string Undivided = "the layer a moved face goes through couldn't be divided by the faces beside it";

    private static readonly MassOptions Precise = new() { Tolerance = 1e-10 };

    private static readonly BooleanOptions Apart = new() { Simplify = false };

    // (for a division whose check is put off until its pieces are used)
    private static readonly BooleanOptions Unchecked = new() { Simplify = false, CheckResult = false };

    /// <summary>What was made, with its history, or why nothing was; and as it was before the faces carried on were made one.</summary>
    /// <param name="Solid">The solid made.</param>
    /// <param name="History">Its history.</param>
    /// <param name="Why">Why nothing was made.</param>
    /// <param name="Divided">The solid before its faces were merged.</param>
    /// <param name="Stopped">Whether it was given up for the work it took, and nothing is known of whether it could be made.</param>
    /// <param name="Opened">The picked faces that went right through the wall they stood on, and the faces not picked that were cut level, each with a place where (decision 88309).</param>
    /// <param name="Hung">The faces beside the picked ones in whose plane something was left hanging over a new underside, each with a place where (decision 88302).</param>
    /// <param name="Gone">The picked faces with no part left in the result, each with a place where it was.</param>
    /// <param name="Unruly">Whether a solid was made and isn't what the rule gives (decision 88309): the reason then says what the move would do.</param>
    /// <param name="Unread">The picked faces a narrow part of which lies beside a wall that couldn't be read, so whether a piece was cut off wasn't told, each with a place where.</param>
    internal readonly record struct Outcome(Solid? Solid, History? History, string? Why, Shape Divided = default, bool Stopped = false, bool Unruly = false, List<(Face Face, Point3D At)>? Opened = null,
                                            List<(Face Face, Point3D At)>? Hung = null, List<(Face Face, Point3D At)>? Gone = null, List<(Face Face, Point3D At)>? Unread = null)
    {
        public static implicit operator Outcome(string why) => new(null, null, why);
    }

    /// <summary>The steps these ways may take in one operation, all their tries together (<see cref="WorkBudget"/>).</summary>
    internal const long MostWork = 10000000;

    /// <summary>What <paramref name="make"/> gives, within a budget.</summary>
    internal static Outcome Within(WorkBudget budget, Func<Outcome> make) => budget.Within(() =>
    {
        try
        {
            return make();
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            return "something looked for in a surface, a curve or the solid isn't there";
        }
    }, static why => new Outcome(null, null, $"what the moved faces pass through couldn't be worked out: {why}", Stopped: true));

    // What some faces of one surface pass through: solids to add or to take away
    private sealed record Swept(Shape[] Solids, bool Adds);

    // A layer that was gone through: the surface left, and the pieces of it that were added or taken away
    private sealed record Passage(Surface From, List<Face> Faces, Solid[] Taken, bool Adds);

    // Whether a face the solid hadn't may be there: by a point of it and its normal out of the result there
    private delegate bool Expects(Point3D at, Vector3D outward);

    /// <summary>Flat faces, each with only faces beside it that run along its normal, or that lie in its plane, moved by the prisms they sweep.</summary>
    internal static Outcome ByPrism(Shape solid, IReadOnlyList<Face> moved, double distance)
    {
        var neighbours = new FilletLimits.Neighbours(solid);
        var swept = new List<Swept>();
        var flats = new List<(Face Face, Vector3D Normal, PlaneSurface Plane, List<(Edge Edge, Face Beside, bool Level)> Around)>();
        foreach (Face face in moved)
        {
            if (MovedFacesMeet.FlatNormal(face) is not { } normal || Basis(Tool.Surface(face)) is not PlaneSurface plane)
            {
                return "a moved face isn't flat";
            }
            var around = new List<(Edge, Face, bool)>();
            foreach (Edge edge in neighbours.Edges(face))
            {
                foreach (Face beside in neighbours.Faces(edge))
                {
                    if (beside.IsSame(face))
                    {
                        continue;
                    }
                    bool level = MovedFacesMeet.FlatNormal(beside) is { } other && normal.Dot(other) > 1 - 1e-12;
                    if (!level && !RunsAlong(edge, beside, normal))
                    {
                        return "a face beside a moved one doesn't run along its normal";
                    }
                    around.Add((edge, beside, level));
                }
            }
            flats.Add((face, normal, plane, around));
        }
        if (Together(moved) is { } share)
        {
            return share;
        }
        foreach ((Face face, Vector3D normal, _, _) in flats)
        {
            if (!face.Extrude(normal * distance).TryGetValue(out ShapeWithHistory<Shape>? prism))
            {
                return "the prism a moved face sweeps couldn't be made";
            }
            swept.Add(new Swept([prism.Shape], distance > 0));
        }
        return Made(solid, swept, [.. flats.Select(f => ((IReadOnlyList<Face>)[f.Face], (Surface)f.Plane, (Surface)f.Plane.Translated(f.Normal * distance)))], pull: null, (at, outward) =>
        {
            foreach ((_, Vector3D normal, PlaneSurface plane, var around) in flats)
            {
                double height = new Vector3D(plane.Origin, at).Dot(normal);
                if (height * Math.Sign(distance) < -Near || Math.Abs(height) > Math.Abs(distance) + Near)
                {
                    continue;
                }
                // Straight back along the normal is a place on the moved face's edge, and the face there is the one carried on
                Point3D foot = at - normal * height;
                Vertex place = new MakeVertex(foot).Vertex();
                foreach ((Edge edge, Face beside, bool level) in around)
                {
                    if (MeasureOperations.DistanceBetween(edge, place).TryGetValue(out DistanceResult? d) && d.Value <= Near + Tool.Tolerance(edge)
                        && (level || Outward(beside, foot) is { } there && there.Dot(outward) > 0.5))
                    {
                        return true;
                    }
                }
            }
            return false;
        });
    }

    /// <summary>
    /// Flat faces, cylinders and cones moved or turned onto other such surfaces, a cylinder or cone onto one about its own axis.
    /// </summary>
    /// <param name="solid">The solid.</param>
    /// <param name="moved">Its faces to move, and the surfaces they go to.</param>
    /// <param name="pull">For a draft, its pull: what stands on a flat face beside a moved one, and across the pull, is left hanging over, where the moved face goes in
    /// under it.</param>
    /// <remarks>Where a face beside a moved one ends on the way (a notch that closes), the moved one meets the next face along: the layer is
    /// then divided by those too, which may be carried on as they are but not begin again apart.</remarks>
    internal static Outcome ByCells(Shape solid, IReadOnlyList<(Face Face, Surface To)> moved, Vector3D? pull)
    {
        Outcome near = ByCells(solid, moved, pull, next: false, out bool final);
        return near.Solid is null && !final && ByCells(solid, moved, pull, next: true, out _) is { Solid: not null } far ? far : near;
    }

    private static Outcome ByCells(Shape solid, IReadOnlyList<(Face Face, Surface To)> moved, Vector3D? pull, bool next, out bool final)
    {
        // (whether the next faces along can make no difference)
        final = true;
        BoundingBox box = solid.BoundsOrThrow(optimal: false);
        Point3D middle = box.Center;
        double size = box.Size.Magnitude;
        var neighbours = new FilletLimits.Neighbours(solid);
        // Faces of one surface that go to one surface are moved as one (a cylinder in two halves)
        var groups = new List<(List<Face> Faces, Surface From, Surface To)>();
        foreach ((Face face, Surface to) in moved)
        {
            if (Basis(Tool.Surface(face)) is not { } from || Basis(to) is not { } onto)
            {
                return "a moved face has no surface";
            }
            if (groups.FindIndex(g => SameSurface(g.From, from) && SameSurface(g.To, onto)) is >= 0 and var at)
            {
                groups[at].Faces.Add(face);
            }
            else
            {
                groups.Add(([face], from, onto));
            }
        }
        for (int i = 0; i < groups.Count; i++)
        {
            if (Together([.. groups.Skip(i + 1).SelectMany(static g => g.Faces)], groups[i].Faces) is { } share)
            {
                return share;
            }
        }

        final = false;
        var swept = new List<Swept>();
        var beside = new List<(Face Face, Surface Surface)>();
        var stands = new List<(Face Face, Surface Surface)>();
        var passages = new List<Passage>();
        var standing = new Dictionary<Shape, bool>(ShapeHasher.Instance);
        // The divisions' checks, a tenth of the time, are for pieces that are used: most ways that fail do so before, whatever the check would say
        var divisions = new List<(Shape[] Of, Shape[] By, ShapeWithHistory<Shape> Split)>();
        foreach ((List<Face> faces, Surface from, Surface to) in groups)
        {
            Cancellation.ThrowIfRequested();
            if (Layers(faces[0], from, to, middle, size, next ? solid : null) is not { } layers)
            {
                return "the surfaces a moved face goes between have no plain layer between them";
            }
            var cutters = new List<(Shape Face, Surface Surface)>();
            foreach (Face other in faces.SelectMany(neighbours.Edges).SelectMany(neighbours.Faces))
            {
                if (faces.Any(f => f.IsSame(other)) || beside.Any(b => b.Face.IsSame(other)) && cutters.Any(c => SameSurface(c.Surface, Basis(Tool.Surface(other))!)))
                {
                    continue;
                }
                if (Basis(Tool.Surface(other)) is not { } surface || SameSurface(surface, from))
                {
                    return "a face beside a moved one lies on its surface and stays";
                }
                beside.Add((other, surface));
                // (a face along the pull is crossed by what goes in sideways, not under: a pocket's wall that reaches a slot's corner)
                if (pull is { } up && surface is PlaneSurface end && Math.Abs(up.Dot(new Vector3D(end.Axis.Direction))) > 0.5 * up.Magnitude)
                {
                    stands.Add((other, surface));
                }
                if (!cutters.Any(c => SameSurface(c.Surface, surface)))
                {
                    if (CarriedOn(other, surface, middle, 8 * size, next ? solid : null) is not { } wide)
                    {
                        return $"{OffsetReach.Describe(other)}, beside a moved one, can't be carried on";
                    }
                    cutters.Add((wide, surface));
                }
            }
            if (next)
            {
                foreach (Face other in faces.SelectMany(neighbours.Edges).SelectMany(neighbours.Faces).SelectMany(neighbours.Edges).SelectMany(neighbours.Faces).ToArray())
                {
                    if (!moved.Any(m => m.Face.IsSame(other)) && Basis(Tool.Surface(other)) is { } surface && !SameSurface(surface, from) && !SameSurface(surface, to)
                        && !cutters.Any(c => SameSurface(c.Surface, surface)) && CarriedOn(other, surface, middle, 8 * size, solid) is { } wide)
                    {
                        cutters.Add((wide, surface));
                    }
                }
            }
            standing.Clear();
            bool Stands(Solid cell) => cell.AllFaces().Any(f => standing.TryGetValue(f, out bool on) ? on : standing[f] = StandsOn(f, from, faces, solid));
            foreach ((Shape layer, bool adds) in layers)
            {
                // By one surface at a time, those that don't stand on the face dropped as they come: where two surfaces all but touch, a division
                // by both at once can come out undivided. With the next faces along, what is left counts too, and all divide at once
                Solid[] cells = [.. layer.AllSolids()];
                foreach (Shape[] by in next ? [[.. cutters.Select(static c => c.Face)]] : cutters.Select(static c => new[] { c.Face }))
                {
                    if (cells.Length == 0)
                    {
                        break;
                    }
                    // (a piece one passes clear of stays as it is)
                    Solid[] clear = by is [var only] && Basis(Tool.Surface(ShapeCasts.Face(only))) is { } sole ? [.. cells.Where(c => Clear(c, sole))] : [];
                    if (clear.Length == cells.Length)
                    {
                        continue;
                    }
                    Shape[] whole = [.. cells.Where(c => !clear.Any(k => k.IsSame(c))).Select(static c => (Shape)c)];
                    if (!BooleanOperations.Split(whole, by, Unchecked).TryGetValue(out ShapeWithHistory<Shape>? split))
                    {
                        return Undivided;
                    }
                    divisions.Add((whole, by, split));
                    cells = [.. clear, .. split.Shape.AllSolids().Where(c => next || Stands(c))];
                }
                List<Solid> taken = [.. cells.Where(Stands)];
                if (next && taken.Count > 0 && Spread(solid, cells, taken, from, faces, adds, neighbours, moved, stands) is { } ledge)
                {
                    return ledge;
                }
                foreach (Face wall in taken.SelectMany(static c => c.AllFaces()))
                {
                    if (PointOf(wall) is not { } p)
                    {
                        return "a piece of the layer a moved face goes through couldn't be read";
                    }
                    if (!(Distance(from, p) <= Near || Distance(to, p) <= Near || cutters.Any(c => Distance(c.Surface, p) <= Near)))
                    {
                        return $"the faces beside a moved one don't close round it where it goes, by {LocalFrame.Said(p, "G6")}";
                    }
                }
                if (taken.Count > 0)
                {
                    swept.Add(new Swept([.. taken.Select(static c => (Shape)c)], adds));
                    passages.Add(new Passage(from, faces, [.. taken], adds));
                }
            }
        }
        if (swept.Count == 0)
        {
            return "a moved face passes through nothing";
        }
        // The second try's result is given only if the judge passes it, and where all it does is add, one of the judge's refusals is certain before
        // the pieces are joined: a hollow that isn't in front of the faces, its skin inside a piece to be added. Asked first, the same places and
        // the same question: joining the pieces was half of what a refusal cost (a plate raised or tilted a little past a hole: 0.36 s at the
        // median, 16 s at the worst), and what this try says when it fails is never the answer given
        if (next && swept.TrueForAll(static s => s.Adds))
        {
            (Shape Piece, BoundingBox Box)[] added = [.. swept.SelectMany(static s => s.Solids).Select(static c => (c, c.BoundsOrThrow(optimal: false)))];
            string? sure;
            try
            {
                sure = Judged(solid, solid, moved, pull, filled: q => added.Any(a => a.Box.Contains(q) && KeptClassifiers.Decided(a.Piece, q, Tolerances.Linear) == Containment.In));
            }
            catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
            {
                sure = null;
            }
            if (sure is not null)
            {
                return new Outcome(null, null, sure, Unruly: true);
            }
        }
        if (Hopeless(solid, moved, passages, [.. groups.Select(static g => g.To)], stands, neighbours, out bool either) is { } hopeless)
        {
            // (told by points of pieces that may not be divided rightly)
            final = either && Divided();
            return hopeless;
        }
        if (!Divided())
        {
            return Undivided;
        }
        bool Divided() => divisions.TrueForAll(static d =>
        {
            Cancellation.ThrowIfRequested();
            return BooleanOperations.CheckSplit(d.Of, d.By, d.Split) is null;
        });
        Outcome made = Made(solid, swept, [.. groups.Select(static g => ((IReadOnlyList<Face>)g.Faces, g.From, g.To))], pull, (at, outward) =>
                beside.Any(b => Distance(b.Surface, at) <= Near && Outward(b.Face, at) is { } own && groups.Exists(g => Faces(g.From, b.Face, at))
                                && (own.Dot(outward) > 0.5 || stands.Any(t => t.Face.IsSame(b.Face)) && swept.TrueForAll(static s => !s.Adds))));
        // (with the picked faces that went right through the wall they stood on, for the caller to say)
        var opened = new List<(Face Face, Point3D At)>();
        var hung = new List<(Face Face, Point3D At)>();
        var unread = new List<(Face Face, Point3D At)>();
        return made.Solid is not null && Judged(solid, made.Divided, moved, pull, opened, hung: hung, unread: unread, strict: true, asksLeft: pull is not null) is { } wrong ? new Outcome(null, null, wrong, Unruly: true) : made with { Opened = opened, Hung = hung, Unread = unread };
    }

    private static Point3D[] Nine(Edge edge)
    {
        var curve = new EdgeCurveAdaptor(edge);
        double first = curve.FirstParameter(), last = curve.LastParameter();
        return [.. Enumerable.Range(0, 9).Select(k => curve.Value(first + (last - first) * (k + 0.5) / 9))];
    }

    // How far a face beside another turns out of it at their edge: more than nothing where it stands up from it, less where it falls away
    private static double? Leads(Face face, Face other, Edge edge)
    {
        var curve = new EdgeCurveAdaptor(edge);
        double middle = (curve.FirstParameter() + curve.LastParameter()) / 2;
        Point3D at = curve.Value(middle);
        return Outward(face, at) is { } normal && Tool.Surface(other) is { } its && Inside(other, its, curve, middle, at, 0.1) is { } on1 ? new Vector3D(at, on1).Dot(normal) / at.DistanceTo(on1) : null;
    }

    private static bool SameWall((Surface Surface, int Side) a, (Surface Surface, int Side) b) =>
        SameSurface(a.Surface, b.Surface) && (a.Surface is PlaneSurface && ((PlaneSurface)a.Surface).Axis.Direction.Dot(((PlaneSurface)b.Surface).Axis.Direction) < 0 ? a.Side == -b.Side : a.Side == b.Side);

    private static List<(Surface Surface, int Side)>? Walls(List<Face> faces)
    {
        var walls = new List<(Surface Surface, int Side)>();
        foreach (Face face in faces)
        {
            if (Basis(Tool.Surface(face)) is not ((PlaneSurface or CylindricalSurface or ConicalSurface) and { } basis) || PointOf(face) is not { } at || Outward(face, at) is not { } away)
            {
                return null;
            }
            Surface its = Facing(basis, face);
            (Surface, int) wall = (its, Math.Sign(Height(its, at + away * 1e-3) - Height(its, at - away * 1e-3)));
            if (!walls.Exists(w => SameWall(w, wall)))
            {
                walls.Add(wall);
            }
        }
        return walls;
    }

    // Whether a hollow lies in front of every one of its walls, so that it's just what lies between them
    private static bool Holds(List<(Surface Surface, int Side)> walls, List<Face> faces) =>
        faces.TrueForAll(f => f.AllEdges().Where(static e => !e.IsDegenerate).SelectMany(Nine).All(p => walls.TrueForAll(w => Height(w.Surface, p) * w.Side > -20 * Near)));

    // Whether the layer the faces add in is empty just where the hollows that open in them go on, each between all of its own walls. A hollow is the faces that join
    // each other round an inner corner, all of them, also those that don't reach the moved faces. Where one opens into another, its walls spread, in the layer, past the
    // other's far wall: the hollow was ended there and the part past it filled (a pocket at one side of a ring groove, 119 of 35905 too much), or, where the
    // pocket's mouth lies on both sides of the groove, a wedge past its own wall was cut out on the far side, each valid and with nothing said (review 8).
    // Asked along straight lines in some levels of the layer, between each two places where one passes a wall, once or a few times for each way of lying to the walls
    private static string? Across(Shape solid, Shape made, FilletLimits.Neighbours neighbours, HashSet<Shape> picked, List<Face> faces, Surface from, Surface to,
                                  Func<Point3D, double> above, Func<Point3D, double> below, Func<Point3D, bool> elsewhere)
    {
        const double off = 5 * Near, by = 40 * off;
        // (whether everything beside the faces is such a hollow, so that what lies in none of them is the faces' to fill)
        bool all = true;
        var hollows = new List<(List<Face> Faces, List<(Surface Surface, int Side)> Walls)>();
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        // (the faces beside the hollows' own: where another hollow opens in one of them, or goes on past it)
        var next = new List<Face>();
        var against = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Face own in faces)
        {
            foreach (Edge edge in neighbours.Edges(own).Where(static e => !e.IsDegenerate))
            {
                foreach (Face other in neighbours.Faces(edge).Where(f => !faces.Exists(o => o.IsSame(f))))
                {
                    against.Add(other);
                    if (picked.Contains(other) || !(Leads(own, other, edge) < -1e-4) || seen.Add(other) && !Gathered(other, next))
                    {
                        all = false;
                    }
                }
            }
        }
        foreach (Face other in next)
        {
            if (seen.Add(other))
            {
                Gathered(other, null);
            }
        }
        // Adds the hollow a face is of, where it's one that lies between its walls
        bool Gathered(Face first, List<Face>? past)
        {
            var its = new List<Face> { first };
            var beyond = new List<Face>();
            bool known = true;
            for (int i = 0; i < its.Count; i++)
            {
                foreach (Edge side in neighbours.Edges(its[i]).Where(static e => !e.IsDegenerate))
                {
                    foreach (Face joined in neighbours.Faces(side).Where(f => !f.IsSame(its[i])))
                    {
                        if (Leads(its[i], joined, side) is < -1e-4)
                        {
                            if (!picked.Contains(joined))
                            {
                                beyond.Add(joined);
                            }
                        }
                        else if (picked.Contains(joined))
                        {
                            known = false;
                        }
                        else if (seen.Add(joined))
                        {
                            its.Add(joined);
                        }
                    }
                }
            }
            List<(Surface Surface, int Side)>? walls = known ? Walls(its) : null;
            // (not those beside a floor that a moved face stands on, nor beside one flat face alone, the end of what moves: the hollow has to open in another)
            if (known && walls is not [{ Surface: PlaneSurface }])
            {
                past?.AddRange(beyond);
            }
            if (walls is null || !Holds(walls, its))
            {
                return false;
            }
            hollows.Add((its, walls));
            return true;
        }
        // (one hollow in two pieces, across another it passes through)
        for (int i = 0; i < hollows.Count; i++)
        {
            for (int j = hollows.Count - 1; j > i; j--)
            {
                if (hollows[i].Walls.Exists(w => hollows[j].Walls.Exists(v => SameWall(v, w)))
                    && (List<Face>)[.. hollows[i].Faces, .. hollows[j].Faces] is var both && Walls(both) is { } walls && Holds(walls, both))
                {
                    hollows[i] = (both, walls);
                    hollows.RemoveAt(j);
                }
            }
        }
        // (none of them holds a place of the picked faces: where one does, a wall that ends it there isn't on the part any more)
        Point3D[] places = [.. faces.SelectMany(static f => PointsOf(f)).Concat(faces.SelectMany(neighbours.Edges).Where(static e => !e.IsDegenerate).SelectMany(Nine))];
        double near = 2 * places.Max(p => Math.Abs(below(p)));
        var mouths = new Dictionary<List<Face>, Point3D[]>(ReferenceEqualityComparer.Instance);
        if (hollows.RemoveAll(h => Array.Exists(places, p => h.Walls.TrueForAll(w => Height(w.Surface, p) * w.Side > 4 * off) && Reached(h.Faces, h.Walls, p))) > 0)
        {
            all = false;
        }
        // Only the hollows that could come out past another in the layer: not a flat face or the outside of a round part, nor one with no other near
        (List<(Surface Surface, int Side)> Walls, BoundingBox Box)[] deep = [.. hollows.Where(static h => h.Walls.Count > 1 || h.Walls[0] is { Surface: not PlaneSurface, Side: < 0 })
            .Select(h => (h.Walls, h.Faces.Select(static f => f.BoundsOrThrow(optimal: false)).Aggregate(static (a, b) => a.Union(b)).Enlarged(near)))];
        (Surface Surface, int Side)[] bounds = [.. deep.Where(h => Array.Exists(deep, o => !ReferenceEquals(o.Walls, h.Walls) && o.Box.Intersects(h.Box))).SelectMany(static h => h.Walls)];
        if (bounds.Length == 0)
        {
            return null;
        }
        // (the hollows that open in the faces, with those of their walls that come to the faces, or to such a wall or the floor of another hollow, not a flat end, that cuts them off)
        var first = hollows.Where(h => h.Faces.Exists(f => against.Contains(f))).ToList();
        (List<Face> Faces, List<(Surface Surface, int Side)> Walls, List<(Surface Surface, int Side)> Open)[] open = [.. first.Select(h => (h.Faces, h.Walls,
            Walls([.. h.Faces.Where(f => against.Contains(f) || first.Exists(o => !ReferenceEquals(o.Faces, h.Faces) && o.Walls is not [{ Surface: PlaneSurface }] && Beside(f, [.. o.Faces.Where(c => against.Contains(c) || Towards(c))])))]) ?? []))];
        var found = new Dictionary<string, List<(double Wide, Point3D At, bool Empty)>>();
        foreach ((Point3D start, Point3D end) in Lines())
        {
            var way = new Vector3D(start, end);
            double[] marks = [0, .. bounds.SelectMany(b => Passes(b.Surface, start, way)).Where(static t => t is > 0 and < 1).Order(), 1];
            for (int k = 1; k < marks.Length; k++)
            {
                double wide = (marks[k] - marks[k - 1]) * way.Magnitude;
                Point3D p = start + way * ((marks[k] + marks[k - 1]) / 2);
                if (wide < 4 * by || above(p) <= 2 * off || below(p) <= 2 * off)
                {
                    continue;
                }
                double[] sides = [.. bounds.Select(b => Height(b.Surface, p) * b.Side)];
                if (Array.Exists(sides, static d => Math.Abs(d) < 4 * off))
                {
                    continue;
                }
                string key = string.Concat(sides.Select(static d => d > 0 ? '1' : '0'));
                // (of what lies in no hollow, what stands over the mouth of one apart from the rest: a wedge past a leaning wall is small beside all that lies past it)
                if (all && !hollows.Exists(h => Between(h.Walls, p)) && Foot(from, p) is { } foot)
                {
                    // (but not what only a wall that stands off the faces keeps out of a hollow, over a lower bar beside the one whose top moves: it isn't the faces' to fill)
                    if (Array.Exists(open, h => Between(h.Open, p) && !Between(h.Walls, p)))
                    {
                        continue;
                    }
                    key += string.Concat(bounds.Select(b => Height(b.Surface, foot) * b.Side > 0 ? '1' : '0'));
                }
                if (!found.TryGetValue(key, out List<(double Wide, Point3D At, bool Empty)>? best))
                {
                    found.Add(key, best = []);
                }
                if (best.Count < 3 || best[^1].Wide < wide)
                {
                    bool between = hollows.Exists(h => Between(h.Walls, p));
                    if (between && !hollows.Exists(h => Between(h.Walls, p) && Opens(h.Faces, h.Walls, p) && Reached(h.Faces, h.Walls, p)))
                    {
                        continue;
                    }
                    best.Add((wide, p, between));
                    best.Sort(static (a, b) => b.Wide.CompareTo(a.Wide));
                    if (best.Count > 3)
                    {
                        best.RemoveAt(3);
                    }
                }
            }
        }
        foreach ((double _, Point3D p, bool empty) in found.Values.SelectMany(static b => b).Where(b => b.Empty || all))
        {
            Cancellation.ThrowIfRequested();
            if (KeptClassifiers.State(made, p, Tolerances.Linear) != (empty ? Containment.In : Containment.Out) || KeptClassifiers.State(solid, p, Tolerances.Linear) != Containment.Out || elsewhere(p))
            {
                continue;
            }
            return empty ? $"the moved faces would fill part of a hollow where it comes out past another it opens into, by {LocalFrame.Said(p, "G6")}"
                : $"the moved faces would leave out part of what they add past the wall of a hollow that opens into another, by {LocalFrame.Said(p, "G6")}";
        }
        return null;

        bool Beside(Face face, List<Face> others) => neighbours.Edges(face).Any(e => neighbours.Faces(e).Any(f => others.Exists(o => o.IsSame(f))));

        // Whether a hollow comes out where a place is. One that opens in the faces does, and one that opens in a wall of such a hollow that comes to the faces, or in its
        // floor, which faces the way the faces go: a hole that comes up in the floor of a groove goes on past the groove's side. One that opens elsewhere in it comes out
        // past that wall only, not past another across from it: a hole in a step under a boss isn't in the boss over it. (One flat face there, a peg's top, isn't a hollow)
        bool Opens(List<Face> own, List<(Surface Surface, int Side)> walls, Point3D p) => Array.Exists(open, h => ReferenceEquals(h.Faces, own))
            || walls is not [{ Surface: PlaneSurface }] && Array.Exists(open, h => h.Walls is not [{ Surface: PlaneSurface }] && h.Faces.Where(f => Beside(f, own)).ToList() is { Count: > 0 } at && (at.Exists(f => against.Contains(f) || Towards(f)) || Walls(at) is { } its && h.Walls.TrueForAll(w => Height(w.Surface, p) * w.Side > 0 || its.Exists(v => SameWall(v, w)))));

        bool Towards(Face face) => PointOf(face) is { } at && Outward(face, at) is { } way && above(at + way * 1e-3) - above(at) > 1e-4;

        static bool Between(List<(Surface Surface, int Side)> walls, Point3D p) => walls.TrueForAll(w => Height(w.Surface, p) * w.Side > 0);

        // Whether a hollow comes to a place between its walls from where it opens, straight or round the layer's axis, through nothing but the layer and what is empty: an
        // oil hole into a tube's bore lies between its wall on the bore's far side too, and isn't there
        bool Reached(List<Face> own, List<(Surface Surface, int Side)> walls, Point3D p)
        {
            if (!mouths.TryGetValue(own, out Point3D[]? starts))
            {
                mouths.Add(own, starts = [.. own.SelectMany(neighbours.Edges).Where(e => !e.IsDegenerate && neighbours.Faces(e).Any(f => !own.Exists(o => o.IsSame(f)))).DistinctBy(static e => (Shape)e, ShapeHasher.Instance).SelectMany(Nine)]);
            }
            // (those that keep to the layer first, which cost nothing to tell, then the few shortest of the others: what a draft's check may do is counted)
            var others = new List<(double Far, Point3D[] On)>();
            foreach (Point3D q in starts)
            {
                // (nor out in front of the new faces, across a bore from a hole in one side of it to the other side, but for the little that a line between two places
                // near each other in a bore's skin does)
                double dip = from is not PlaneSurface && Out(q).Dot(Out(p)) > 0.7 * Out(q).Magnitude * Out(p).Magnitude ? near / 4 : 4 * off;
                foreach (Func<double, Point3D> path in from is PlaneSurface ? (Func<double, Point3D>[])[k => q + new Vector3D(q, p) * k] : [k => q + new Vector3D(q, p) * k, Round(q)])
                {
                    const int steps = 24;
                    Point3D[] on = [.. Enumerable.Range(1, steps - 1).Select(k => path((double)k / steps))];
                    if (!Array.TrueForAll(on, a => below(a) > -dip && walls.TrueForAll(w => Height(w.Surface, a) * w.Side > -4 * off)))
                    {
                        continue;
                    }
                    on = [.. on.Where(a => above(a) <= -4 * off)];
                    if (on.Length == 0)
                    {
                        return true;
                    }
                    others.Add((q.DistanceTo(p), on));
                }
            }
            return others.OrderBy(static o => o.Far).Take(4).Any(o => Array.TrueForAll(o.On, a => KeptClassifiers.State(solid, a, Tolerances.Linear) != Containment.In));

            Vector3D Out(Point3D a) => new Vector3D(((ElementarySurface)from).Origin, a) is var way ? way - Along(from) * way.Dot(Along(from)) : default;

            Func<double, Point3D> Round(Point3D q)
            {
                Vector3D axis = Along(from);
                Point3D origin = ((ElementarySurface)from).Origin;
                (Vector3D a, Vector3D b) = (new(origin, q), new(origin, p));
                (double za, double zb) = (a.Dot(axis), b.Dot(axis));
                (Vector3D x, Vector3D other) = (a - axis * za, b - axis * zb);
                (double ra, double rb) = (x.Magnitude, other.Magnitude);
                if (ra < by || rb < by)
                {
                    return k => q + new Vector3D(q, p) * k;
                }
                x /= ra;
                Vector3D y = axis.Cross(x);
                double turn = Math.Atan2(other.Dot(y), other.Dot(x));
                return k =>
                {
                    (double sin, double cos) = Math.SinCos(turn * k);
                    return origin + axis * (za + (zb - za) * k) + (x * cos + y * sin) * (ra + (rb - ra) * k);
                };
            }
        }

        // Where a straight line passes a plane, a cylinder or a cone
        static double[] Passes(Surface surface, Point3D start, Vector3D way)
        {
            Vector3D axis = Along(surface), at = new(((ElementarySurface)surface).Origin, start);
            (double z, double dz) = (at.Dot(axis), way.Dot(axis));
            if (surface is PlaneSurface)
            {
                return dz == 0 ? [] : [-z / dz];
            }
            (Vector3D p, Vector3D d) = (at - axis * z, way - axis * dz);
            double tan = surface is ConicalSurface cone ? Math.Tan(cone.SemiAngle.Radians) : 0, r = (surface is ConicalSurface wide ? wide.ReferenceRadius : ((CylindricalSurface)surface).Radius) + tan * z, dr = tan * dz;
            double a = d.Dot(d) - dr * dr, b = p.Dot(d) - r * dr, c = p.Dot(p) - r * r;
            if (Math.Abs(a) < 1e-12 * way.Dot(way))
            {
                return b == 0 ? [] : [-c / (2 * b)];
            }
            double under = b * b - a * c;
            return under <= 0 ? [] : [(-b - Math.Sqrt(under)) / a, (-b + Math.Sqrt(under)) / a];
        }

        static Vector3D Along(Surface surface) => new(((ElementarySurface)surface).Axis.Direction);

        // The lines: in a flat layer both ways across it, in a round one along it
        IEnumerable<(Point3D Start, Point3D End)> Lines()
        {
            const int count = 360;
            Point3D[] of = [.. solid.AllEdges().Where(static e => !e.IsDegenerate).SelectMany(Nine), .. solid.AllVertices().Select(static v => v.Point)];
            Vector3D axis = Along(from);
            Point3D origin = ((ElementarySurface)from).Origin;
            if (from is PlaneSurface plane && to is PlaneSurface)
            {
                Vector3D x = new(plane.CoordinateSystem.XDirection), y = new(plane.CoordinateSystem.YDirection), normal = Along(to);
                double steep = axis.Dot(normal);
                if (Math.Abs(steep) < 0.05)
                {
                    yield break;
                }
                (double Low, double High) Range(Vector3D along) => (of.Min(p => new Vector3D(origin, p).Dot(along)), of.Max(p => new Vector3D(origin, p).Dot(along)));
                ((double x0, double x1), (double y0, double y1)) = (Range(x), Range(y));
                // (just under the new surface at the last level, which a tilted one's lines do all along)
                Point3D At(double u, double v, double part)
                {
                    Point3D foot = origin + x * u + y * v;
                    double rise = -new Vector3D(((ElementarySurface)to).Origin, foot).Dot(normal) / steep;
                    return foot + axis * (part == 1 ? rise - by * (above(origin + axis) > 0 ? 1 : -1) : rise * part);
                }
                foreach (double part in new[] { 1, 0.7, 0.4 })
                {
                    for (int k = 0; k < count; k++)
                    {
                        double u = x0 + (x1 - x0) * (k + 0.5) / count, v = y0 + (y1 - y0) * (k + 0.5) / count;
                        yield return (At(u, y0, part), At(u, y1, part));
                        yield return (At(x0, v, part), At(x1, v, part));
                    }
                }
            }
            else if (from is not PlaneSurface && to is not PlaneSurface && axis.Cross(Along(to)).Magnitude < 1e-9 && new Vector3D(origin, ((ElementarySurface)to).Origin).Cross(axis).Magnitude < off)
            {
                Vector3D x = axis.Cross(Math.Abs(axis.X) < 0.7 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Normalized(), y = axis.Cross(x);
                (double z0, double z1) = (of.Min(p => new Vector3D(origin, p).Dot(axis)), of.Max(p => new Vector3D(origin, p).Dot(axis)));
                // (a face's height is out from its axis: the layer lies outside the old surface where a place far out is above it)
                double inside = above(origin + axis * z0 + x * (10 * (z1 - z0) + 1e3)) > 0 ? -by : by;
                double Radius(double z, double part) => (-Height(from, origin + axis * z), -Height(to, origin + axis * z)) is var (was, now) ? part == 1 ? now + inside : was + (now - was) * part : 0;
                foreach (double part in new[] { 1, 0.7, 0.4 })
                {
                    if (Radius(z0, part) <= by || Radius(z1, part) <= by)
                    {
                        continue;
                    }
                    for (int k = 0; k < 2 * count; k++)
                    {
                        (double sin, double cos) = Math.SinCos(2 * Math.PI * (k + 0.37) / (2 * count));
                        Vector3D away = x * cos + y * sin;
                        yield return (origin + axis * z0 + away * Radius(z0, part), origin + axis * z1 + away * Radius(z1, part));
                    }
                }
            }
        }
    }

    // Takes what else goes with the pieces taken, or says why none of them can be. "Open" is solid where the layer is taken away and empty where
    // it is added. A piece the moved faces don't stand on, with nothing between it and one taken: where it is open out past the old surface, it is
    // of something that stands beside the faces, and stays. Where it isn't, a face closes it off, and it goes if what bounds that face goes. If
    // not, that face is a ledge that would be left standing, and the move has no one answer; but for what stands on a flat neighbour a draft goes
    // in under (<c>stands</c>), which stays, hanging over
    private static string? Spread(Shape solid, Solid[] cells, List<Solid> taken, Surface from, List<Face> faces, bool adds, FilletLimits.Neighbours neighbours,
                                  IReadOnlyList<(Face Face, Surface To)> moved, List<(Face Face, Surface Surface)> stands)
    {
        Containment through = adds ? Containment.Out : Containment.In;
        var walls = cells.Select(static c => c.AllFaces()).ToArray();
        var read = new Dictionary<Shape, (Point3D At, bool Open)>(ShapeHasher.Instance);
        foreach (Face wall in walls.SelectMany(static w => w))
        {
            if (read.ContainsKey(wall))
            {
                continue;
            }
            if (PointOf(wall) is not { } p)
            {
                return "a piece of the layer a moved face goes through couldn't be read";
            }
            read.Add(wall, (p, KeptClassifiers.Decided(solid, p, Tolerances.Linear) == through));
        }
        var rule = new Rule(solid, moved, neighbours, from, faces, through);
        Face[] own = [.. solid.AllFaces()];
        bool[] settled = [.. cells.Select(c => taken.Any(t => t.IsSame(c)))];
        var reached = new Queue<int>(Enumerable.Range(0, cells.Length).Where(i => settled[i]));
        while (reached.TryDequeue(out int at))
        {
            foreach (Face wall in walls[at].Where(w => read[w].Open))
            {
                int i = Array.FindIndex(walls, w => w != walls[at] && w.Any(o => o.IsSame(wall)));
                if (i < 0 || settled[i])
                {
                    continue;
                }
                if (walls[i].Any(f => read[f] is { Open: true } r && Distance(from, r.At) <= Near))
                {
                    settled[i] = true;
                    continue;
                }
                switch (Closed(i))
                {
                    case true when Kept(i) is not false and var kept:
                        if (kept is null)
                        {
                            return $"what lies by {LocalFrame.Said(read[wall].At, "G6")} could go with the moved faces as well as stay";
                        }
                        settled[i] = true;
                        break;
                    case true:
                        settled[i] = true;
                        taken.Add(cells[i]);
                        reached.Enqueue(i);
                        break;
                    case null:
                        settled[i] = true;
                        break;
                    case false when !stands.Any(b => b.Surface is PlaneSurface && Distance(b.Surface, read[wall].At) <= Near):
                        return $"the moved faces would leave a face beside them standing on its own, by {LocalFrame.Said(read[wall].At, "G6")}";
                }
            }
        }
        // What no piece taken touches: the top of a floor that bulges out past the new surface between its edges
        for (int i = 0; i < cells.Length; i++)
        {
            if (!settled[i] && Kept(i) == false && Closed(i) == true)
            {
                taken.Add(cells[i]);
            }
        }
        return null;

        // Whether a piece between one that goes and one that stays has its place with the one that stays: the wall is then one of the solid's
        // carried on, its material on the side it had, and would not be if the piece went (a sliver inside two cylinders that all but agree). Null where
        // it would be either way: over a pin's end in the mouth of a notch, the notch's wall carried on or the pin's side
        bool? Kept(int cell)
        {
            bool stays = false, apart = false, met = false, beside = true, against = true;
            foreach (Face wall in walls[cell].Where(w => read[w].Open))
            {
                int next = Array.FindIndex(walls, w => w != walls[cell] && w.Any(o => o.IsSame(wall)));
                if (next < 0 || Outward(wall, read[wall].At) is not { } side)
                {
                    continue;
                }
                bool goes = taken.Any(t => t.IsSame(cells[next]));
                // (one not yet reached stays if it is open out past the old surface)
                if (!goes && !settled[next] && !walls[next].Any(f => read[f] is { Open: true } r && Distance(from, r.At) <= Near) && Closed(next) is not null)
                {
                    continue;
                }
                // (out of the result: into what goes where that is taken away, and into what isn't filled where it is added)
                bool carries = Carries(own, from, read[wall].At, goes ^ adds ? side : -side);
                beside &= carries == goes;
                // (not by a rib's top or a floor carried on over the wall beside it, which doesn't come up from the old surface)
                against &= carries && (!goes || Foot(from, read[wall].At) is { } foot && Math.Abs(side.Dot(new Vector3D(read[wall].At, foot).Normalized())) < 0.85);
                stays |= !goes;
                apart |= !goes && !Ends(cell, wall);
                met |= goes;
            }
            return !stays ? false : beside ? true : apart && met && against ? null : false;
        }

        // Whether what goes beside a piece ends at the same surface as it does by one of its walls (the part's own end)
        bool Ends(int cell, Face wall) =>
            Basis(Tool.Surface(wall)) is { } end && Enumerable.Range(0, cells.Length).Any(i => i != cell && taken.Any(t => t.IsSame(cells[i])) && walls[i].Any(w => walls[cell].Any(o => o.IsSame(w)))
                && walls[i].Any(w => read[w].Open && Basis(Tool.Surface(w)) is { } its && SameSurface(its, end) && !taken.Any(t => !t.IsSame(cells[i]) && t.AllFaces().Any(o => o.IsSame(w)))));

        // Whether a piece goes, closed off by faces that go; null where it is open out past the old surface. Straight out from points in it
        bool? Closed(int cell)
        {
            Point3D[] at = [.. walls[cell].Select(w => read[w].At)];
            int past = 0, goes = 0;
            // (between points of its walls, or just inside each where none of those is in it: a ring thinner than the hole through it)
            IEnumerable<Point3D> between = Enumerable.Range(0, at.Length).SelectMany(i => at.Skip(i + 1).Select(o => at[i] + new Vector3D(at[i], o) / 2));
            foreach (IEnumerable<Point3D> places in new[] { between, walls[cell].Select(w => Outward(w, read[w].At) is { } side ? read[w].At - side * (5 * Near) : read[w].At) })
            {
                foreach (Point3D p in places.Where(p => KeptClassifiers.Decided(cells[cell], p, Tolerances.Linear) == Containment.In && KeptClassifiers.Decided(solid, p, Tolerances.Linear) == through))
                {
                    switch (rule.Of(p))
                    {
                        case Fate.Goes:
                            goes++;
                            break;
                        case Fate.Stays:
                            past++;
                            break;
                        case Fate.Ledge:
                            return false;
                    }
                    if (past + goes == 8)
                    {
                        break;
                    }
                }
                if (past + goes > 0)
                {
                    break;
                }
            }
            return past == 0 ? goes > 0 : goes > 0 ? false : null;
        }
    }

    // What becomes of a point of a layer: gone with the moved faces; left, as of something that goes on past the old surface; or under a face that
    // isn't bounded by what goes, so left or taken with as much reason: beside the moved faces (a ledge), or straight behind them and standing clear
    // of the faces beside them (an island)
    // (Through: goes, and the stuff under it runs straight to a picked face. Passed: goes, as a step of the floor of a hollow that the faces beside
    // the picked ones close in, the floor more than one face: a rib from wall to wall, the rim lowered past its top)
    private enum Fate { Unknown, Goes, Through, Passed, Stays, Ledge, Island }

    // The rule for a point that is open in the layer (decision 88304), by what is met straight out from it towards the old surface
    private sealed class Rule(Shape solid, IReadOnlyList<(Face Face, Surface To)> moved, FilletLimits.Neighbours neighbours, Surface from, List<Face> faces, Containment through)
    {
        private readonly Rays _rays = new(solid, through);
        private readonly HashSet<Shape> _edging = new(moved.SelectMany(m => neighbours.Edges(m.Face)).SelectMany(neighbours.Faces).Select(static f => (Shape)f), ShapeHasher.Instance);
        private List<(double U0, double V0, double U1, double V1)>? _outline;

        public Fate Of(Point3D p)
        {
            if (Foot(from, p) is not { } foot)
            {
                return Fate.Unknown;
            }
            if (_rays.Leaves(p, foot, 10 * Near) is not { } ending)
            {
                return Fate.Stays;
            }
            return faces.Any(f => LooseFaces.IsOn(f, foot, Near) == true) || Goes(ending, foot) ? Fate.Goes : Fate.Ledge;
        }

        /// <summary>
        /// What skin the result has lost was the skin of, by the stuff just under it: something that stands out past the old surface or that the picked faces don't
        /// reach (stays, so the loss is wrong); the picked faces' own, or a hollow closed in by the faces beside them (goes); or either: what stands beside them and
        /// would hang over, or stands clear in a hollow that goes and could as well stand on the new face (a post on a tray's floor, the rim moved down past the floor).
        /// </summary>
        public Fate Lost(Point3D under, HashSet<Shape> reached, bool kept) =>
            Foot(from, under) is not { } foot ? Fate.Unknown
            : _rays.Leaves(under, foot, 10 * Near) is not { } ending ? Fate.Stays
            // (skin across the axis from a round face of less than half a turn, a pocket's rounded corner, is in the round surface's layer and not behind the face)
            : kept && Across(foot) ? Fate.Stays
            : moved.FirstOrDefault(m => m.Face.IsSame(ending)).Face is { IsDefault: false } picked ? Reached(picked)
            // (under a face left in the old surface, as the other piece of a split face: it stays with that face)
            : Basis(Tool.Surface(ending)) is { } its && its.GetType() == from.GetType() && SameSurface(its, from) ? Fate.Stays
            : _edging.Contains(ending) ? Fate.Goes
            : !reached.Contains(ending) ? Fate.Stays
            // (straight behind the picked faces, and not of something that stands clear: what a pin has below a boss's top, the boss grown over it)
            // (skin that is still there is part of what went only where the whole of its floor lies between the picked faces: a log's end on the
            // top, short of a leaning wall, is behind the wall and stays with the log)
            : kept ? Goes(ending, foot) && AlsoBehind(under) && !Clear(ending) ? Fate.Goes : Fate.Ledge
            // (skin that is gone went rightly where the picked faces lie round the place, or its floor is closed in by the faces beside them: a pocket
            // across the rim of a top whose wall leans in, where the floor's edge lies out past the top's own)
            : !Between(foot) && !Goes(ending, foot, round: false) ? Fate.Ledge : Clear(ending) ? Fate.Island : Alone(ending) ? Fate.Goes : Fate.Passed;

        /// <summary>The face at which the line from a place in the stuff to another first comes out of it; null where it doesn't.</summary>
        public Face? Comes(Point3D from, Point3D to) => _rays.Leaves(from, to, 10 * Near);

        /// <summary>Whether the line from a place in the stuff to another comes out of it on the way.</summary>
        public bool Shut(Point3D from, Point3D to) => _rays.Leaves(from, to, 10 * Near) is not null;

        /// <summary>The picked face that skin last asked of had the stuff under it run straight to.</summary>
        public Face Behind { get; private set; }

        // Whether a face has only the faces beside the picked ones round it
        private bool Alone(Face face) => BrepTools.OuterWire(face).AllEdges().SelectMany(neighbours.Faces).All(f => f.IsSame(face) || _edging.Contains(f));

        /// <summary>The way a draft pulls, where the caller gives it.</summary>
        public Vector3D? Pull { get; init; }

        // Whether a place is behind the picked faces at its own height along a draft's pull as well: a drafted face's places keep their height,
        // so what it passes lies level with it across the pull. Straight out to a leaning face from a place far off lands lower or higher on it
        // than the place is, and what stands clear above the face's end was taken for something behind the face (the end of a log that
        // stands out of a wall above the top, the wall drafted outwards: the right draft, which the base makes, was refused, review 5)
        private bool AlsoBehind(Point3D under)
        {
            if (from is not PlaneSurface old || Pull is not { } pull || !(pull.Magnitude > 0))
            {
                return true;
            }
            Vector3D normal = new(old.Axis.Direction), up = pull / pull.Magnitude, level = normal - up * normal.Dot(up);
            double lean = level.Dot(normal);
            return lean < 1e-9 || Between(under + level * (new Vector3D(under, old.Origin).Dot(normal) / lean));
        }

        private Fate Reached(Face picked)
        {
            Behind = picked;
            return Fate.Through;
        }

        /// <summary>Whether the moved faces lie round the place on the old surface straight out from a point.</summary>
        public bool Round(Point3D p) => Foot(from, p) is { } foot && Between(foot, inside: true);

        // Whether a face is of something that stands clear of the faces beside the moved ones: it and the faces it runs on into over its corners (edges where
        // the stuff is on the inside) touch none of them
        private bool Clear(Face face)
        {
            const int most = 8;
            var skin = new List<Face> { face };
            for (int i = 0; i < skin.Count && skin.Count <= most; i++)
            {
                foreach (Edge edge in neighbours.Edges(skin[i]).Where(static e => !e.IsDegenerate))
                {
                    var curve = new EdgeCurveAdaptor(edge);
                    double middle = (curve.FirstParameter() + curve.LastParameter()) / 2;
                    Point3D at = curve.Value(middle);
                    foreach (Face next in neighbours.Faces(edge))
                    {
                        if (next.IsSame(skin[i]))
                        {
                            continue;
                        }
                        if (_edging.Contains(next) || moved.Any(m => m.Face.IsSame(next)))
                        {
                            return false;
                        }
                        // (a corner as the stuff has it: solid's where solid is taken, the hollow's where it is filled)
                        if (!skin.Any(f => f.IsSame(next)) && Tool.Surface(next) is { } its && Outward(skin[i], at) is { } normal && Inside(next, its, curve, middle, at, 0.1) is { } beyond
                            && new Vector3D(at, beyond).Dot(normal) * (through == Containment.In ? 1 : -1) < -1e-4 * at.DistanceTo(beyond))
                        {
                            skin.Add(next);
                        }
                    }
                }
            }
            return skin.Count <= most;
        }

        // A moved face or one beside it; or one with only such faces round its outside, and the moved faces both sides of it (a notch's back in a
        // wall, but not the lower half of a round step); or one of a few that have only such faces round them all (a floor in steps)
        private bool Goes(Face face, Point3D foot, bool round = true)
        {
            if (_edging.Contains(face))
            {
                return true;
            }
            if (round && !Between(foot))
            {
                return false;
            }
            const int most = 8;
            var floor = new List<Face> { face };
            for (int i = 0; i < floor.Count; i++)
            {
                foreach (Face next in BrepTools.OuterWire(floor[i]).AllEdges().SelectMany(neighbours.Faces))
                {
                    if (!_edging.Contains(next) && !floor.Any(f => f.IsSame(next)))
                    {
                        floor.Add(next);
                    }
                }
                if (floor.Count > most)
                {
                    return false;
                }
            }
            return floor.Count == 1 || floor.SelectMany(static f => f.AllEdges()).Where(static e => !e.IsDegenerate).All(e => Middle(e) is { } middle && Foot(from, middle) is { } under && Between(under));
        }

        // Whether the moved faces lie round a place on the old surface: the headings they are seen in from there leave no gap of half a turn, so no
        // line through it has them all on one side (three feet round a bump, with none straight across from another). On a round surface as if it were
        // unrolled, and no more than half a turn away. Not by lines tried one after another, which step over a narrow land: a line that meets a face
        // crosses its edges, so all the headings that meet one are those its edges are seen across from there
        private bool Between(Point3D foot, bool inside = false)
        {
            if (Place(from, foot) is not { } at)
            {
                return false;
            }
            // (a place on the line of the moved faces' ends counts, but where it must be inside: what stands past the wall's end is beside it, not in it)
            double least = inside ? 1e-6 : -1e-6;
            double turn = from is PlaneSurface ? 1 : new Vector3D(((ElementarySurface)from).Origin, foot).Cross(new Vector3D(((ElementarySurface)from).Axis.Direction)).Magnitude;
            _outline ??= Outline();
            // (round the axis a place more than half a turn's gap from the faces' ends isn't between them, though they are to both sides of it, the long way round:
            // a pocket's rounded corner, a quarter turn, had what lies across the pocket from it taken for its own, and a right draft was refused, review 7)
            if (Across(foot))
            {
                return false;
            }
            var seen = new List<(double From, double To)>();
            foreach ((double u0, double v0, double u1, double v1) in _outline)
            {
                double x0 = u0 - at.U, x1 = u1 - at.U;
                if (from is not PlaneSurface)
                {
                    double back = 2 * Math.PI * Math.Round((x0 + x1) / 2 / (2 * Math.PI));
                    (x0, x1) = (x0 - back, x1 - back);
                }
                // (a piece that runs through the place itself is seen in no heading, or in any: the place is on the line of the moved faces' ends)
                (double a0, double b0, double a1, double b1) = (x0 * turn, v0 - at.V, x1 * turn, v1 - at.V);
                double along = (a1 - a0) * (a1 - a0) + (b1 - b0) * (b1 - b0), part = along > 0 ? Math.Clamp(-(a0 * (a1 - a0) + b0 * (b1 - b0)) / along, 0, 1) : 0;
                if (Math.Sqrt(Math.Pow(a0 + (a1 - a0) * part, 2) + Math.Pow(b0 + (b1 - b0) * part, 2)) <= Tolerances.Linear)
                {
                    return !inside;
                }
                double start = Math.Atan2(v0 - at.V, x0 * turn), sweep = Math.IEEERemainder(Math.Atan2(v1 - at.V, x1 * turn) - start, 2 * Math.PI);
                start = sweep < 0 ? start + sweep : start;
                start -= 2 * Math.PI * Math.Floor(start / (2 * Math.PI));
                double end = start + Math.Abs(sweep);
                seen.Add((start, Math.Min(end, 2 * Math.PI)));
                if (end > 2 * Math.PI)
                {
                    seen.Add((0, end - 2 * Math.PI));
                }
            }
            var all = new List<(double From, double To)>();
            foreach ((double start, double end) in seen.OrderBy(static s => s.From))
            {
                if (all.Count > 0 && start <= all[^1].To + 1e-12)
                {
                    all[^1] = (all[^1].From, Math.Max(all[^1].To, end));
                }
                else
                {
                    all.Add((start, end));
                }
            }
            double gap = all.Count == 0 ? 2 * Math.PI : all[0].From + 2 * Math.PI - all[^1].To;
            for (int i = 1; i < all.Count; i++)
            {
                gap = Math.Max(gap, all[i].From - all[i - 1].To);
            }
            return gap < Math.PI - least;
        }

        // Whether a place on a round surface is more than half a turn's gap from the faces' ends
        private bool Across(Point3D foot) => from is not PlaneSurface && Place(from, foot) is { } at && (_outline ??= Outline()).Count > 0 && Bare(at.U) >= Math.PI;

        // How much of the turn round a heading has none of the moved faces' edges; zero where it has some
        private double Bare(double u)
        {
            double Turned(double v) => v - 2 * Math.PI * Math.Floor(v / (2 * Math.PI));
            double after = 2 * Math.PI, before = 2 * Math.PI;
            foreach ((double u0, _, double u1, _) in _outline!)
            {
                double low = Turned(Math.Min(u0, u1) - u), wide = Math.Abs(u1 - u0);
                if (low == 0 || low + wide >= 2 * Math.PI)
                {
                    return 0;
                }
                (after, before) = (Math.Min(after, low), Math.Min(before, 2 * Math.PI - low - wide));
            }
            return after + before;
        }

        // The moved faces' edges on the old surface, in short pieces
        private List<(double U0, double V0, double U1, double V1)> Outline()
        {
            const int parts = 48;
            var pieces = new List<(double, double, double, double)>();
            foreach (Edge edge in faces.SelectMany(static f => f.AllEdges()).Where(static e => !e.IsDegenerate).DistinctBy(static e => (Shape)e, ShapeHasher.Instance))
            {
                var curve = new EdgeCurveAdaptor(edge);
                double first = curve.FirstParameter(), last = curve.LastParameter();
                int count = curve.GetType() == CurveKind.Line && from is PlaneSurface ? 1 : parts;
                (double U, double V)? before = null;
                for (int i = 0; i <= count; i++)
                {
                    (double U, double V)? now = Place(from, curve.Value(first + (last - first) * i / count));
                    if (now is { } to && before is { } was)
                    {
                        // (across where the surface closes, the short way)
                        double u = from is PlaneSurface ? to.U : was.U + Math.IEEERemainder(to.U - was.U, 2 * Math.PI);
                        pieces.Add((was.U, was.V, u, to.V));
                    }
                    before = now;
                }
            }
            return pieces;
        }
    }

    // Where on a surface the place nearest a point is
    private static (double U, double V)? Place(Surface surface, Point3D p)
    {
        var project = new ProjectPointOnSurface(p, surface);
        if (!project.IsDone || project.NbPoints() == 0)
        {
            return null;
        }
        project.LowerDistanceParameters(out double u, out double v);
        return (u, v);
    }

    // Where straight lines through a solid stop being inside it, or outside it
    private sealed class Rays
    {
        private readonly ShapeIntersector _crossings = new();
        private readonly Shape _solid;
        private readonly Containment _through;

        public Rays(Shape solid, Containment through)
        {
            (_solid, _through) = (solid, through);
            _crossings.Load(solid, Tolerances.Linear);
        }

        /// <summary>The face at which the line from a point to another, and a little past it, first comes out; null where it doesn't.</summary>
        public Face? Leaves(Point3D from, Point3D to, double past)
        {
            var along = new Vector3D(from, to);
            double length = along.Magnitude;
            if (!(length > Tolerances.Linear))
            {
                return null;
            }
            _crossings.Perform(new Line3D(from, new Direction3D(along)), 0, length + past);
            along /= length;
            int count = _crossings.IsDone ? _crossings.PntCount : 0;
            for (int i = 1; i <= count; i++)
            {
                // (a line may touch a face and go on: told halfway to the next)
                double t = _crossings.WParameter(i), next = i < count ? _crossings.WParameter(i + 1) : length + past;
                if (next - t > Tolerances.Linear && KeptClassifiers.Decided(_solid, from + along * ((t + next) / 2), Tolerances.Linear) != _through)
                {
                    return _crossings.Face(i);
                }
            }
            return null;
        }
    }

    // Whether a wall at a place would carry on one of the solid's faces, its material on the same side
    private static bool Carries(Face[] own, Surface from, Point3D at, Vector3D outward) =>
        own.Any(f => Basis(Tool.Surface(f)) is { } surface && Distance(surface, at) <= Near && Outward(f, at) is { } its && its.Dot(outward) > 0.5 && Faces(from, f, at));

    // Whether a face is on the same side of a round surface as a place its own surface is carried on to: a pin's side goes on right through the
    // solid, and comes out of the far side as nothing of the pin's
    private static bool Faces(Surface from, Face face, Point3D at)
    {
        if (from is PlaneSurface || from is not ElementarySurface round)
        {
            return true;
        }
        Vector3D axis = new(round.Axis.Direction), there = Away(at);
        // (its edges round the moved face are what comes nearest)
        return face.AllEdges().Where(static e => !e.IsDegenerate).SelectMany(Along).Concat(PointsOf(face)).Any(p => Away(p).Dot(there) > 0);

        static IEnumerable<Point3D> Along(Edge edge)
        {
            const int parts = 12;
            var curve = new EdgeCurveAdaptor(edge);
            return Enumerable.Range(0, parts + 1).Select(i => curve.Value(curve.FirstParameter() + (curve.LastParameter() - curve.FirstParameter()) * i / parts));
        }

        Vector3D Away(Point3D p)
        {
            var d = new Vector3D(round.Origin, p);
            return d - axis * d.Dot(axis);
        }
    }

    // Whether a solid's box lies to one side of a plane, a cylinder or a cone: false where that isn't sure
    private static bool Clear(Solid piece, Surface surface)
    {
        BoundingBox box = piece.BoundsOrThrow(optimal: false);
        Vector3D half = box.Size / 2;
        if (surface is CylindricalSurface or ConicalSurface)
        {
            // (by the ball round the box, whose distance from the axis and along it bounds the box's)
            var round = (ElementarySurface)surface;
            Vector3D axis = new(round.Axis.Direction), to = new(round.Origin, box.Center);
            double along = to.Dot(axis), off = (to - axis * along).Magnitude, ball = half.Magnitude + Near;
            (double at, double grow) = surface is ConicalSurface cone ? (cone.ReferenceRadius, Math.Tan(cone.SemiAngle.Radians)) : (((CylindricalSurface)surface).Radius, 0);
            double one = at + grow * (along - ball), other = at + grow * (along + ball);
            double most = Math.Max(Math.Abs(one), Math.Abs(other)), least = one * other > 0 ? Math.Min(Math.Abs(one), Math.Abs(other)) : 0;
            return off - ball > most || off + ball < least;
        }
        if (surface is not PlaneSurface plane)
        {
            return false;
        }
        Vector3D normal = new(plane.Axis.Direction);
        return Math.Abs(new Vector3D(plane.Origin, box.Center).Dot(normal))
               > Math.Abs(half.X * normal.X) + Math.Abs(half.Y * normal.Y) + Math.Abs(half.Z * normal.Z) + Near;
    }

    // Why the pieces taken can't make what is asked, told by points of them before they are added or taken away, which takes the time: each shows
    // that one of the checks after would fail
    private static string? Hopeless(Shape solid, IReadOnlyList<(Face Face, Surface To)> moved, List<Passage> passages, Surface[] to, List<(Face Face, Surface Surface)> stands,
                                    FilletLimits.Neighbours neighbours, out bool either)
    {
        // (whether dividing the layer by the next faces along too makes no difference)
        either = false;
        const double off = 5 * Near;
        Face[] own = [.. solid.AllFaces()];
        foreach ((Face face, Surface _) in moved)
        {
            foreach (Point3D p in PointsOf(face))
            {
                if (to.All(t => Distance(t, p) > 2 * off) && LooseFaces.IsOn(face, p, Tolerances.Linear) == true && KeptClassifiers.Decided(solid, p, Tolerances.Linear) == Containment.On
                    && !passages.Any(w => w.Taken.Any(c => KeptClassifiers.Decided(c, p, 2 * Near) == Containment.On)))
                {
                    return "part of a moved face stays where it was";
                }
            }
        }
        foreach ((Surface from, List<Face> faces, Solid[] taken, bool adds) in passages)
        {
            Containment through = adds ? Containment.Out : Containment.In;
            Rule? rule = null;
            foreach (Face wall in taken.SelectMany(static c => c.AllFaces()))
            {
                foreach (Point3D p in PointsOf(wall).Take(4))
                {
                    if (Distance(from, p) <= 2 * off || to.Any(t => Distance(t, p) <= 2 * off) || Outward(wall, p) is not { } side)
                    {
                        continue;
                    }
                    Containment within = KeptClassifiers.Decided(solid, p - side * off, Tolerances.Linear);
                    if (adds && within == Containment.In)
                    {
                        return "a moved face runs into another part of the solid";
                    }
                    if (within != through || KeptClassifiers.Decided(solid, p + side * off, Tolerances.Linear) != through
                        || taken.Any(c => KeptClassifiers.Decided(c, p + side * off, Tolerances.Linear) != Containment.Out))
                    {
                        continue;
                    }
                    // A wall will be there, which must carry on a face the solid has
                    Vector3D outward = adds ? side : -side;
                    if (!Carries(own, from, p, outward))
                    {
                        rule ??= new Rule(solid, moved, neighbours, from, faces, through);
                        // (or what a draft goes in under is left hanging over, unless it goes too: what lies behind a slot's floor, right along a wall)
                        if (!adds && stands.Any(b => b.Surface is PlaneSurface && Distance(b.Surface, p) <= Near))
                        {
                            if (rule.Of(p + side * off) != Fate.Goes)
                            {
                                continue;
                            }
                            return $"the moved faces would leave a face beside them standing on its own, by {LocalFrame.Said(p, "G6")}";
                        }
                        either = rule.Of(p - side * off) == Fate.Goes && rule.Of(p + side * off) is Fate.Stays or Fate.Ledge;
                        return $"a moved face goes past the end of one beside it, by {LocalFrame.Said(p, "G6")}";
                    }
                }
            }
        }
        return null;
    }

    // The judge of decision 88309: whether what was made is what the rule gives, told from the solid before, the faces picked and where they go, whatever
    // way made it. "Stuff" is solid where a face moves in and what is empty where it moves out. (Left) every face the result has in a layer that the
    // solid hadn't must be a face of the solid made longer, stuff on the same side and not past a corner that face has; or, for a draft that takes
    // solid away, the bare underside of what stands on a flat face beside the picked ones and across the pull. (Taken) skin of the solid in a layer that
    // the result has lost must have been the picked faces' own: beside them, a hollow closed in by such faces, or the skin of what lay inside what went;
    // and skin of that kind which the result still has there is part of what they pass, left standing.
    // A face whose box is clear of the layer costs a look at its box
    // With <paramref name="strict"/>, what was made is this class's own: refused too where what a wall does there can't be told. With <paramref name="asksLeft"/>, whether
    // a hollow is left filled is asked: of every move, and of a draft made here, as OCCT's way of drafting gives what it gave in 0.13.1
    internal static string? Judged(Shape solid, Shape made, IReadOnlyList<(Face Face, Surface To)> moved, Vector3D? pull, List<(Face Face, Point3D At)>? opened = null,
                                   Func<Point3D, bool>? filled = null, List<(Face Face, Point3D At)>? hung = null, List<(Face Face, Point3D At)>? unread = null, bool strict = false, bool asksLeft = false)
    {
        // (the result's new faces aren't frozen yet, and each question of one read the face again: half the judge's time on a plain move. Nothing
        // here changes a face, so what each needs is kept while the judge runs; the answers are the same)
        using IDisposable? holding = LooseFaces.Holding();
        const double off = 5 * Near, on = 10 * Near;
        var groups = new List<(Surface From, Surface To, List<Face> Faces)>();
        foreach ((Face face, Surface onto) in moved)
        {
            // (what a face on any other surface goes through isn't judged)
            if (Basis(Tool.Surface(face)) is not { } was || Basis(onto) is not { } now || !(was is PlaneSurface && now is PlaneSurface || IsRound(was) && IsRound(now)))
            {
                continue;
            }
            (was, now) = (Facing(was, face), Facing(now, face));
            if (groups.FindIndex(g => SameSurface(g.From, was) && SameSurface(g.To, now)) is >= 0 and var at)
            {
                groups[at].Faces.Add(face);
            }
            else
            {
                groups.Add((was, now, [face]));
            }
        }
        var neighbours = new FilletLimits.Neighbours(solid);
        if (Overhung() is { } hanging)
        {
            return hanging;
        }
        if (groups.Count == 0)
        {
            return null;
        }
        // One thing that holds whatever the faces' surfaces: where all of the solid lies behind a flat face beside them, that stays, so does all of the
        // result. A ball on a flat foot, a slot in it running down to the foot, grown past where the slot's wall comes to the foot's plane, hung 2.7 below
        // its foot (52 of 3130), and a block's side with a bent slot came out 0.65 below the block's bottom, valid and with nothing said (review 7)
        string? Overhung()
        {
            Point3D[]? now = null, then = null;
            static Point3D[] Places(Shape shape) => [.. shape.AllEdges().Where(static e => !e.IsDegenerate).SelectMany(Spaced), .. shape.AllFaces().Select(PointOf).OfType<Point3D>()];
            HashSet<Shape> gone = new(moved.Select(static m => (Shape)m.Face), ShapeHasher.Instance);
            Face[] sides = [.. moved.SelectMany(m => neighbours.Edges(m.Face)).Where(static e => !e.IsDegenerate).SelectMany(neighbours.Faces).Where(f => !gone.Contains(f)).DistinctBy(static f => (Shape)f, ShapeHasher.Instance)];
            // (and beside a round wall beside them, where it lies along the way: a bent slot's, that comes out of the block's bottom; a side goes on out past the end of a
            // round post that stands on it. Not the rest of a flat side, one piece of which moves)
            foreach (Face flat in sides.Concat(sides.Where(static f => Basis(Tool.Surface(f)) is CylindricalSurface).SelectMany(neighbours.Edges).Where(static e => !e.IsDegenerate).SelectMany(neighbours.Faces).Where(f => !gone.Contains(f) && Aside(f)))
                                       .DistinctBy(static f => (Shape)f, ShapeHasher.Instance))
            {
                if (Basis(Tool.Surface(flat)) is not PlaneSurface plane || moved.Any(m => Basis(Tool.Surface(m.Face)) is PlaneSurface old && Level(old, plane)) || PointOf(flat) is not { } at || Outward(flat, at) is not { } away)
                {
                    continue;
                }
                double Past(Point3D p) => new Vector3D(plane.Origin, p).Dot(away);
                if (Array.TrueForAll(now ??= Places(solid), p => Past(p) < 2 * off) && Array.Exists(then ??= Places(made), p => Past(p) > 40 * off))
                {
                    return $"the moved faces would hang out past a flat face beside them that the solid ends at, by {LocalFrame.Said(Array.Find(then, p => Past(p) > 40 * off), "G6")}";
                }
            }
            return null;

            bool Aside(Face face) => Basis(Tool.Surface(face)) is PlaneSurface its && moved.All(m => Basis(Tool.Surface(m.Face)) is PlaneSurface was && Math.Abs(Along(was).Dot(Along(its))) < 0.7);
            // (as near as makes no difference here: the bottom of a hole a hair deep in the moved face is no bound to it)
            static bool Level(PlaneSurface a, PlaneSurface b) => Along(a).Cross(Along(b)).Magnitude < 1e-9 && Math.Abs(Height(a, b.Origin)) < 40 * off;
        }
        Surface[] goals = [.. moved.Select(static m => Basis(m.To)).OfType<Surface>()];
        HashSet<Shape> picked = new(moved.Select(static m => (Shape)m.Face), ShapeHasher.Instance);
        (Face Face, BoundingBox Box)[] before = [.. solid.AllFaces().Select(static f => (f, f.BoundsOrThrow(optimal: false)))];
        // (with <paramref name="filled"/>, before there is a result: only whether the faces, where they add, would fill a hollow that isn't in front
        // of them, at the places the judge asks, a place's skin being gone where what is to be added holds the place just off it)
        (Face Face, BoundingBox Box)[] after = filled is not null ? [] : [.. made.AllFaces().Select(static f => (f, f.BoundsOrThrow(optimal: false).Enlarged(on)))];
        var bounds = new Dictionary<Shape, (Surface? Surface, bool Flat, List<Bound> Edges)>(ShapeHasher.Instance);
        var ends = new Dictionary<Bound, List<(Bound Of, (double U, double V)[] Line)>>(ReferenceEqualityComparer.Instance);
        var plugged = new Dictionary<Shape, (List<(Face Wall, Surface Its, Surface Hollow, double Own)> Mouths, List<Surface> Ends)>(ShapeHasher.Instance);
        var spots = new Spots();
        // (whether the faces now asked about add: what bounds a face made longer differs, so the bounds are worked out for each)
        bool filling = false;
        // (further than anything of the solid is from anything else of it)
        double reach = solid.BoundsOrThrow(optimal: false) is var all ? all.Minimum.DistanceTo(all.Maximum) : 0;
        // (a face the result has as the solid had it has lost nothing and has nothing new)
        HashSet<Shape> had = new(before.Select(static b => (Shape)b.Face), ShapeHasher.Instance), still = new(after.Select(static a => (Shape)a.Face), ShapeHasher.Instance);
        // Outside the layers nothing changes: what a face beside the picked ones has past the old surface or behind the new one, of every picked face,
        // is still there (a boss that stands out of a wall isn't cut off flush with the wall where it is moved to)
        if (filled is null && groups.Sum(static g => g.Faces.Count) == moved.Count)
        {
            bool Apart(Point3D p) => groups.TrueForAll(g => Height(g.From, p) is var a && Height(g.To, p) * (g.From is PlaneSurface && Along(g.From).Dot(Along(g.To)) < 0 ? 1 : -1) is var b
                                                            && (a < -2 * off || b < -2 * off) && (a > 2 * off || b > 2 * off));
            foreach (Face face in picked.SelectMany(f => neighbours.Edges(ShapeCasts.Face(f))).SelectMany(neighbours.Faces).Where(f => !picked.Contains(f) && !still.Contains(f))
                                        .DistinctBy(static f => (Shape)f, ShapeHasher.Instance))
            {
                // (at five places of the face; the result's faces on its own surface are asked first, as it is most often one of them)
                Surface? own = Basis(Tool.Surface(face));
                (Face Face, BoundingBox Box)[] first = [.. after.OrderBy(a => own is not null && Basis(Tool.Surface(a.Face)) is { } its && its.GetType() == own.GetType() && SameSurface(its, own) ? 0 : 1)];
                foreach (Point3D lost in spots.PointsOf(face, Apart).Take(5).Where(p => !first.Any(a => a.Box.Contains(p) && LooseFaces.IsOn(a.Face, p, on) == true)))
                {
                    return $"the moved faces would change what lies outside what they pass through, by {LocalFrame.Said(lost, "G6")}";
                }
            }
        }
        // Whether a place is in the layer between two surfaces, to either side
        static bool Layered(Surface old, Surface next, Point3D p)
        {
            double a = Height(old, p), b = Height(next, p) * (old is PlaneSurface && Along(old).Dot(Along(next)) < 0 ? 1 : -1);
            return a > 2 * off && b > 2 * off || a < -2 * off && b < -2 * off;
        }
        foreach ((Surface from, Surface to, List<Face> faces) in groups)
        {
            if (PointOf(faces[0]) is not { } start || Outward(faces[0], start) is not { } facing)
            {
                return "a moved face couldn't be read";
            }
            bool turned = from is PlaneSurface && Along(from).Dot(Along(to)) < 0, outward = Height(from, start + facing * off) > Height(from, start - facing * off);
            List<(Surface Surface, int Side)>? rounds = null;
            HashSet<Shape> beside = new(faces.SelectMany(neighbours.Edges).SelectMany(neighbours.Faces).Select(static f => (Shape)f).Where(f => !picked.Contains(f)), ShapeHasher.Instance);
            List<Edge>? level = null;
            // (where the new surface is the old one moved level, all of it to one side, the layer is to that side only)
            double? aside = from is PlaneSurface && Along(from).Cross(Along(to)).Magnitude < 1e-12 ? Height(from, ((ElementarySurface)to).Origin)
                : from is CylindricalSurface old && to is CylindricalSurface next && Along(from).Cross(Along(to)).Magnitude < 1e-12 && Math.Abs(Height(from, next.Origin) + old.Radius) < 1e-9
                    ? next.Radius - old.Radius
                : null;
            // No part of a picked face is left where it was: a place of the result's skin on the old surface, inside a picked face and clear of every
            // surface the picked faces go to, is a strip of the face left at its old height, whatever closes it in (the fin in front of a post that
            // stands on the face's edge, reviews 4 and 5: what bounds it are faces of the solid carried on, each of which may be one that goes on)
            foreach ((Face face, BoundingBox _) in after)
            {
                if (Basis(Tool.Surface(face)) is not { } its || its.GetType() != from.GetType() || !SameSurface(its, from))
                {
                    continue;
                }
                foreach (Point3D p in spots.PointsOf(face))
                {
                    if (goals.All(g => Distance(g, p) > 2 * off) && faces.Any(f => LooseFaces.IsOn(f, p, Tolerances.Linear) == true))
                    {
                        return $"the moved faces would leave a strip of themselves where it was, by {LocalFrame.Said(p, "G6")}";
                    }
                }
            }
            // A round side in pieces that all stand on one level, a flat face square to the axis beside one of them, goes no lower: a piece that ended higher, on a
            // flat cut into the boss, ran on down that flat through the disc the boss stands on, 0.52 of 801, with a warning of something else (review 7)
            if (faces.Count > 1 && from is CylindricalSurface or ConicalSurface)
            {
                Point3D[] skin = [.. after.Where(a => Basis(Tool.Surface(a.Face)) is { } its && its.GetType() == to.GetType() && SameSurface(its, to)).SelectMany(a => a.Face.AllEdges().Where(static e => !e.IsDegenerate).SelectMany(Spaced))];
                foreach (Face stand in beside.Select(static s => ShapeCasts.Face(s)))
                {
                    if (Basis(Tool.Surface(stand)) is PlaneSurface level1 && PointOf(stand) is { } at && Outward(stand, at) is { } up && Math.Abs(up.Dot(Along(from))) > 1 - 1e-9
                        && faces.TrueForAll(f => f.AllEdges().Where(static e => !e.IsDegenerate).SelectMany(Spaced).All(p => new Vector3D(level1.Origin, p).Dot(up) > -2 * off))
                        && skin.Where(p => new Vector3D(level1.Origin, p).Dot(up) < -40 * off && KeptClassifiers.Decided(solid, p, Tolerances.Linear) != Containment.Out).Select(static p => (Point3D?)p).FirstOrDefault() is { } low)
                    {
                        return $"the moved faces would cut below the level they stand on, by {LocalFrame.Said(low, "G6")}";
                    }
                }
            }
            foreach (bool adds in filled is not null ? [true] : new[] { false, true })
            {
                Cancellation.ThrowIfRequested();
                Containment through = adds ? Containment.Out : Containment.In;
                filling = adds;
                bounds.Clear();
                ends.Clear();
                // How far a place is off the old surface to the new one's side, and past the new one: both more than nothing in the layer
                double sign = outward == adds ? 1 : -1;
                if (aside * sign < 4 * off)
                {
                    continue;
                }
                double Off(Point3D p) => Height(from, p) * sign;
                double Past(Point3D p) => Height(to, p) * (turned ? sign : -sign);
                bool Within(Point3D p) => Past(p) > 2 * off && Off(p) > 2 * off;
                bool Clear(BoundingBox box) => Most(from, box, sign) < off || Most(to, box, turned ? sign : -sign) < off;
                if (!adds && Widened(beside, Off, Within) is { } widened)
                {
                    return widened;
                }
                if (asksLeft && !adds && Stuffed(from, to, faces, beside, Within) is { } stuffed)
                {
                    return stuffed;
                }
                Rule? rule = null;
                HashSet<Shape>? reached = null;

                // Taken: skin the solid had in the layer and the result hasn't
                foreach ((Face face, BoundingBox box) in before)
                {
                    if (picked.Contains(face) || beside.Contains(face) || Clear(box))
                    {
                        continue;
                    }
                    // (a face the result has whole, which the picked faces don't reach, has nothing to be asked)
                    bool whole = still.Contains(face);
                    if (whole && !(reached ??= Reach(beside, picked, neighbours, Within)).Contains(face))
                    {
                        continue;
                    }
                    bool? stands = null;
                    // (and the place of the face that is deepest in the layer: of a face that only just comes into it, a hole a plate rises 0.2
                    // past the lowest point of, none of the places spread over it is in the layer, and the hole was filled that deep with
                    // nothing said, review 5)
                    // (asked there only whether a hollow would be filled, and only where the faces add: what is taken away has its own questions,
                    // made for the places spread over a face, and at a pad's far corner above a drafted side they refused a draft that is right)
                    // (and places round it, out to where the face leaves the layer: a thin bit may be open to the sky at its deepest and lie
                    // under the solid further along, a groove round a ball that a leaning plate rises past)
                    HashSet<Point3D> thin = adds ? [.. spots.Deepest(face, q => Math.Min(Off(q), Past(q)), Within)] : [];
                    foreach (Point3D p in thin.Count > 0 ? spots.Places(face, Within).Concat(thin) : spots.Places(face, Within))
                    {
                        reached ??= Reach(beside, picked, neighbours, Within);
                        if (Outward(face, p) is not { } side)
                        {
                            continue;
                        }
                        // (still there: what the solid had just under its skin, the result has too. Not asked of the result's faces, whose edges may
                        // be loose where the new face meets one nearly level with it)
                        // (of the deepest places, which come right to the face's own edges, a place just off the skin may lie on a face of the result and is no less
                        // empty for that: the side of a rib that hangs over a notch in its plate, moved out, comes level with the notch's edge,
                        // and right moves, 164 of 321, were refused as filling the notch, review 7)
                        bool kept = whole || (filled is not null ? !filled(p + side * off) : KeptClassifiers.Decided(made, p + side * (adds ? off : -off), Tolerances.Linear) is var state && (state == through || state == Containment.On && thin.Contains(p)));
                        if (filled is not null && kept)
                        {
                            continue;
                        }
                        // (skin that is still there is asked only where it could be the top of what was left standing: of a face the picked ones reach,
                        // that looks towards the old surface, and doesn't itself go on out past it as the side of a boss does)
                        if (kept && (!reached.Contains(face) || Foot(from, p) is not { } over || new Vector3D(p, over) is var toward && toward.Dot(side) * (adds ? -1 : 1) <= 0.5 * toward.Magnitude
                                     || (stands ??= face.AllEdges().Where(static e => !e.IsDegenerate).SelectMany(Spaced).Concat(spots.PointsOf(face)).Any(q => Off(q) < -2 * off))))
                        {
                            continue;
                        }
                        // Faces that move out add where they sweep, and bury what lies wholly in their way; they don't fill a hollow of something
                        // that goes on past them. Skin that is gone was either straight in front of a picked face (the place taken straight to the
                        // old surface comes to one, of these or of those on another surface, with nothing of the solid in the way), or has nothing of the solid beyond it, straight on
                        // from the old surface through the place: the top of a boss lower than the faces go. Where the solid comes again beyond
                        // it, the hollow is in something that stays, whatever carries it and whatever lies round it: a pin hole through a
                        // clevis's lugs or across a round post, the base raised past its lowest point, was filled inside the lug or post, where no
                        // part of the base is under it, with nothing said (review 5). Not proved, so refused: the faces had come to a face they
                        // didn't meet before
                        // (and where such a hollow is still there, that is right: a bore along a rib that stands on a plate, the plate raised or
                        // drafted past the bore's lowest point, was refused as a hollow of the faces' own left unfilled)
                        if (adds && Foot(from, p) is { } below && below.DistanceTo(p) is > 0 and var height
                            && (rule ??= new Rule(solid, moved, neighbours, from, faces, through) { Pull = pull }) is var asked
                            // (in front of a picked face: straight to the old surface from the place nothing of the solid is in the way, and a picked
                            // face is what the line comes to. A round hollow in the underside of a ball that hangs over the plate has the plate
                            // straight under it, and the ball's own skin between: it was filled 0.49 deep, with nothing said)
                            // (and a little further off its skin too: a pocket's side runs right along the wall beside it to the picked wall's own edge)
                            && !new[] { off, 40 * off }.Any(by => groups.Exists(g => Foot(g.From, p + side * (by - off)) is { } swept && asked.Comes(p + side * by, swept) is { } first && picked.Contains(first)))
                            && asked.Shut(p + side * off, p + new Vector3D(below, p) * ((height + reach) / height)))
                        {
                            // (nor where it wasn't empty before: in a sharp corner of the hollow a place just off the one side is behind the other)
                            if (kept || KeptClassifiers.Decided(solid, p + side * off, Tolerances.Linear) != Containment.Out)
                            {
                                continue;
                            }
                            return $"the moved faces would fill part of a hollow that isn't in front of them, by {LocalFrame.Said(p, "G6")}";
                        }
                        if (filled is not null)
                        {
                            continue;
                        }
                        if (thin.Contains(p))
                        {
                            continue;
                        }
                        rule ??= new Rule(solid, moved, neighbours, from, faces, through) { Pull = pull };
                        switch (rule.Lost(p + side * (adds ? off : -off), reached, kept))
                        {
                            // (unless the place is in the layer of picked faces on another surface, whose own reach then answers for it: three
                            // sides of a boss drafted outwards, one of them over a pin beside it whose top the side next to it doesn't reach)
                            case Fate.Stays when !kept && !groups.Exists(g => !ReferenceEquals(g.Faces, faces) && Layered(g.From, g.To, p)):
                                return $"the moved faces would {(adds ? "fill" : "cut off")} what they don't reach, by {LocalFrame.Said(p, "G6")}";
                            case Fate.Goes or Fate.Through when kept:
                                return adds ? $"the moved faces would leave part of a hollow they pass, by {LocalFrame.Said(p, "G6")}"
                                    : $"the moved faces would leave part of what they pass standing out of them, by {LocalFrame.Said(p, "G6")}";
                            // (what is still there and could as well go is left to the faces it leaves, below)
                            // (the far side of a wall the picked face stood on, gone where the face went right through it: given, and said, once a face)
                            // (a step of a hollow's floor, or what stands in it joined to its walls, that the picked faces went past the top of: cut
                            // level with them; given, and said, as it could as well have been left: once a face. Not of what a face moved
                            // outwards takes in, a pin a boss grows over, which can't be left)
                            case Fate.Passed when !adds && opened is not null && !opened.Exists(o => o.Face.IsSame(face))
                                                 && Foot(from, p) is { } above && new Vector3D(p, above) is var up && up.Dot(side) > 0.5 * up.Magnitude:
                                opened.Add((face, p));
                                break;
                            case Fate.Through when !adds && opened is not null && !opened.Exists(o => o.Face.IsSame(rule.Behind))
                                                  && Foot(from, p) is { } front && new Vector3D(p, front) is var back && back.Dot(side) < -0.1 * back.Magnitude:
                                opened.Add((rule.Behind, p));
                                break;
                            case Fate.Island or Fate.Ledge when !kept:
                                return adds ? $"what lies by {LocalFrame.Said(p, "G6")} could be filled with the moved faces as well as kept"
                                    : $"what stands by {LocalFrame.Said(p, "G6")} could go with the moved faces as well as stay";
                        }
                    }
                }

                // Left: faces the result has in the layer that the solid hadn't
                foreach ((Face face, BoundingBox box) in after)
                {
                    if (Clear(box) || had.Contains(face) || Basis(Tool.Surface(face)) is not ElementarySurface own || goals.Any(g => SameSurface(own, g)))
                    {
                        continue;
                    }
                    Face[]? same = null, longer = null;
                    var torn = new Dictionary<Shape, bool>(ShapeHasher.Instance);
                    foreach (Point3D p in spots.Places(face, Within))
                    {
                        Containment was = KeptClassifiers.Decided(solid, p, Tolerances.Linear);
                        if (Outward(face, p) is not { } side)
                        {
                            continue;
                        }
                        // (and what is left behind a round bar along the wall, where another face cuts the bar's side off before it comes round to the wall: the
                        // bar's side carried on would leave it out. A foot 0.22 wide under such a bar stayed, valid and with nothing said, review 7)
                        if (strict && was == Containment.On && !adds && Foot(from, p - side * (2 * off)) is { } foremost && Shelters(p, foremost) && KeptClassifiers.Decided(solid, foremost, Tolerances.Linear) == Containment.In)
                        {
                            return $"what stands by {LocalFrame.Said(p, "G6")} behind a round face could go with the moved faces as well as stay";
                        }
                        // (skin of a face beside the picked ones that is still there in the layer, seen from the result's own face, whose places
                        // find a small piece that the solid's face's places miss: if what is under it is the picked faces' own, part of what they
                        // pass was left. A sliver of a cone's side in front of a post across its rim, the top lowered: 0.047 of volume, valid and
                        // unsaid, on the base too, review 5)
                        if (was == Containment.On && !adds && Foot(from, p) is { } foot && new Vector3D(p, foot) is var towards && towards.Dot(side) > 0.05 * towards.Magnitude
                            && before.FirstOrDefault(b => beside.Contains(b.Face) && b.Box.Contains(p) && LooseFaces.IsOn(b.Face, p, on) == true).Face is { IsDefault: false } its
                            && !its.AllEdges().Where(static e => !e.IsDegenerate).SelectMany(Spaced).Any(q => Off(q) < -2 * off)
                            && (rule ??= new Rule(solid, moved, neighbours, from, faces, through) { Pull = pull }).Lost(p - side * off, reached ??= Reach(beside, picked, neighbours, Within), kept: true) is Fate.Goes or Fate.Through)
                        {
                            return $"the moved faces would leave part of what they pass standing out of them, by {LocalFrame.Said(p, "G6")}";
                        }
                        if (was != through)
                        {
                            continue;
                        }
                        same ??= [.. before.Where(b => !picked.Contains(b.Face) && Basis(Tool.Surface(b.Face)) is { } its && its.GetType() == own.GetType() && SameSurface(own, its)).Select(static b => b.Face)];
                        // (only a face that goes on out past the old surface is the side of something that stays)
                        longer ??= [.. same.Where(n => n.AllEdges().Where(static e => !e.IsDegenerate).SelectMany(Spaced).Concat(spots.PointsOf(n)).Concat(Beside(n, faces)).Any(q => Off(q) < -2 * Tolerances.Linear))];
                        // (of the pieces apart from the solid's own face, whether they are come to: what costs most last)
                        List<Face> apart = [];
                        if (longer.Any(n =>
                            {
                                if (!(Outward(n, p) is { } its && its.Dot(side) > 0.5 && Longer(n, p)))
                                {
                                    return false;
                                }
                                if (Torn(n))
                                {
                                    apart.Add(n);
                                    return false;
                                }
                                return true;
                            }) || Straight(p) || apart.Exists(n => Open(n, p, side)))
                        {
                            if (!adds && own is PlaneSurface or CylindricalSurface or ConicalSurface && Plugged(same, Facing(own, face), p, beside))
                            {
                                return $"the moved faces would leave what fills a hollow of a face beside them, closed by a wall the solid hasn't, by {LocalFrame.Said(p, "G6")}";
                            }
                            continue;
                        }
                        bool hangs = !adds && own is PlaneSurface && same.Any(n => beside.Contains(n)) && !(rule ??= new Rule(solid, moved, neighbours, from, faces, through) { Pull = pull }).Round(p) && Hangs(p - side * off, -side, from, faces);
                        if (hangs && pull is { } up && Math.Abs(up.Dot(side)) > 0.5 * up.Magnitude)
                        {
                            // (given, and said: it could as well have been cut along the drafted face, or the face beside it carried on down)
                            if (hung is not null && same.First(n => beside.Contains(n)) is var over && !hung.Exists(h => h.Face.IsSame(over)))
                            {
                                hung.Add((over, p));
                            }
                            continue;
                        }
                        // (a piece of the result's face with none of the solid's own in it)
                        bool Torn(Face n)
                        {
                            if (!torn.TryGetValue(n, out bool loose))
                            {
                                torn.Add(n, loose = own is PlaneSurface && !spots.PointsOf(n).Any(q => LooseFaces.IsOn(face, q, on) == true));
                            }
                            return loose;
                        }
                        return hangs ? $"what stands beside the moved faces by {LocalFrame.Said(p, "G6")} could be cut off with them as well as left hanging over them"
                            : $"the moved faces would leave {(adds ? "a hollow" : "something standing")} by {LocalFrame.Said(p, "G6")} whose side carries on no face of the solid";
                    }
                }
            }

            if (filled is null && (outward ? 1 : -1) is var way && !(aside * way < 4 * off)
                && Filled(from, to, faces, aside is not null, way, p => Height(from, p) * way, p => Height(to, p) * (turned ? way : -way)) is { } unlike)
            {
                return unlike;
            }
            if (filled is null && (outward ? 1 : -1) is var onward && !(aside * onward < 4 * off)
                && Behind(beside, p => Height(from, p) * onward, p => Height(to, p) * (turned ? onward : -onward)) is { } behind)
            {
                return behind;
            }
            if (filled is null && (outward ? 1 : -1) is var past && !(aside * past < 4 * off)
                && Across(solid, made, neighbours, picked, faces, from, to, p => Height(from, p) * past, p => Height(to, p) * (turned ? past : -past),
                          p => groups.Exists(g => !ReferenceEquals(g.Faces, faces) && Layered(g.From, g.To, p))) is { } across)
            {
                return across;
            }

            // Whether a round face beside the moved ones has the one place on its material's side and the other not
            bool Shelters(Point3D past, Point3D front)
            {
                rounds ??= [.. beside.Select(static b => ShapeCasts.Face(b)).Select(static b => (Surface: Basis(Tool.Surface(b)), Face: b)).Where(static b => b.Surface is CylindricalSurface)
                                     .Select(static b => (Surface: b.Surface!, Side: PointOf(b.Face) is { } at && Outward(b.Face, at) is { } away ? Math.Sign(Height(b.Surface!, at + away * 1e-3)) : 0))];
                return rounds.Exists(r => Height(r.Surface, past) * r.Side > 2 * off && Height(r.Surface, front) * r.Side < -2 * off);
            }

            // A wall straight along the move from an edge a picked face shares with one left in its surface (decision 88301)
            bool Straight(Point3D p)
            {
                level ??= [.. faces.SelectMany(neighbours.Edges).Where(e => !e.IsDegenerate && neighbours.Faces(e).Any(f => !picked.Contains(f) && Basis(Tool.Surface(f)) is { } its && SameSurface(its, from)))];
                return level.Count > 0 && Foot(from, p) is { } foot && level.Exists(e => new EdgeCurveAdaptor(e) is var curve && curve.Value(Nearest(curve, foot)).DistanceTo(foot) <= on + Tool.Tolerance(e));
            }
        }
        return null;

        // Whether a place on a face's surface is that face made longer (the rule's 4b). On a flat face: past an edge it has with a picked face and seen
        // from there, the straight line between them crossing no corner the face has with a face that isn't picked, nor the edge after the corner that
        // edge ends at carried on back past it, where the face turns in there (a wall's new part lies between its neighbours carried on). On a round
        // face: straight out
        // over such an edge; or on the face's own side of the edge of it that is nearest, where the face beside it turns away behind it
        bool Longer(Face face, Point3D p)
        {
            if (!bounds.TryGetValue(face, out (Surface? Surface, bool Flat, List<Bound> Edges) known))
            {
                Surface? surface = Tool.Surface(face);
                bool flat = Basis(surface) is PlaneSurface;
                bounds.Add(face, known = (surface, flat, []));
                foreach (Edge edge in neighbours.Edges(face).Where(static e => !e.IsDegenerate))
                {
                    var curve = new EdgeCurveAdaptor(edge);
                    double first = curve.FirstParameter(), last = curve.LastParameter(), middle = (first + last) / 2;
                    Point3D at = curve.Value(middle);
                    Func<Point3D, double, double>? side = null;
                    Func<Point3D, double>? across = null;
                    bool moves = neighbours.Faces(edge).Any(f => picked.Contains(f));
                    bool apart = false, falls = false, rises = false;
                    foreach (Face other in neighbours.Faces(edge))
                    {
                        if (other.IsSame(face) || surface is null || Tool.Surface(other) is not { } its || Outward(face, at) is not { } normal || Outward(other, at) is not { } facing)
                        {
                            continue;
                        }
                        // (how far a place is on the face's own side of the edge's line, where it is flat)
                        if (flat && Inside(face, surface, curve, middle, at, 0.1) is { } inner)
                        {
                            double way = Math.Sign(new Vector3D(at, inner).Dot(normal.Cross(Tangent(curve, middle))));
                            side = (q, t) => new Vector3D(curve.Value(t), q).Dot(normal.Cross(Tangent(curve, t))) * way;
                            // (and of a round face beside it, by that face's surface: the edge's line is no guide past the edge's ends)
                            if (Basis(its) is CylindricalSurface or ConicalSurface && Facing(Basis(its)!, other) is var round && Math.Abs(Height(round, inner)) > Tolerances.Linear)
                            {
                                double own = Math.Sign(Height(round, inner));
                                across = q => Height(round, q) * own;
                            }
                        }
                        if (moves)
                        {
                            break;
                        }
                        double leads = Inside(other, its, curve, middle, at, 0.1) is { } on1 ? new Vector3D(at, on1).Dot(normal) / at.DistanceTo(on1) : 0;
                        (falls, rises) = (leads < -1e-4, leads > 1e-4);
                        apart = !other.AllEdges().SelectMany(neighbours.Faces).Any(f => picked.Contains(f));
                        // (a flat face ends at any corner it has with a face that isn't picked: past one where the solid turns in, it would be a wall
                        // through what the solid has under the face beside it. Where that face runs on level with it, nothing ends)
                        // (nor where the face beside it is gone from the result there: the new part lies between the neighbours that are left. The
                        // side of a rib that runs down into a blind hole it crosses, the top lowered past the hole's floor: the floor's edge
                        // carried on shut off all of the side's new part below it, and the move, which the base makes, was refused)
                        // (only where the faces take away: where they add, a hollow's side gone from the result is the hollow filled, and its edge is
                        // just what ends the face. A clevis's base raised past the lowest point of the pin hole through its lugs: the lug's outer
                        // side was carried on over the hole's mouth and the hole filled level inside the lugs, with nothing said, review 5)
                        if (Inside(other, its, curve, middle, at, 0.1) is not { } beyond || new Vector3D(at, beyond).Dot(normal) is var turn && (flat ? Math.Abs(turn) : -turn) <= 1e-4 * at.DistanceTo(beyond)
                            || flat && !filling && !after.Any(a => a.Box.Contains(beyond) && LooseFaces.IsOn(a.Face, beyond, on) == true))
                        {
                            side = null;
                        }
                        // (a flat face that ends at a round hollow, the solid turning away, goes on where that hollow's side is passed again: a floor
                        // across a bore that breaks it. Under a round boss that stands on it, it doesn't)
                        else if (flat && turn > 0)
                        {
                            across = null;
                        }
                        else if (!flat && Basis(its) is PlaneSurface)
                        {
                            side = (q, _) => -new Vector3D(at, q).Dot(facing);
                        }
                        else if (!flat && Basis(its) is CylindricalSurface or ConicalSurface)
                        {
                            Surface round = Facing(Basis(its)!, other);
                            double way = Math.Sign(Height(round, at + facing * 1e-3) - Height(round, at - facing * 1e-3));
                            side = (q, _) => -Height(round, q) * way;
                        }
                    }
                    int pieces = curve.GetType() == CurveKind.Line ? 1 : 16;
                    (double U, double V)?[] line = flat && surface is not null && side is not null ? [.. Enumerable.Range(0, pieces + 1).Select(k => Place(surface, curve.Value(first + (last - first) * k / pieces)))] : [];
                    known.Edges.Add(new Bound(curve, moves, side, line.Length > 0 && line.All(static l => l is not null) ? [.. line.Select(static l => l!.Value)] : null, side is null ? null : across)
                    {
                        // (the face beside it there has no edge with a picked face: it isn't itself carried on with them)
                        Apart = apart,
                        Falls = falls,
                        Rises = rises,
                    });
                }
            }
            if (known.Flat)
            {
                if (known.Surface is null || Place(known.Surface, p) is not { } here)
                {
                    return false;
                }
                foreach (Bound edge in known.Edges.Where(static e => e.Moves && e.Side is not null))
                {
                    double first = edge.Curve.FirstParameter(), last = edge.Curve.LastParameter();
                    List<(Bound Of, (double U, double V)[] Line)> ends = Ends(edge);
                    // (from places along the edge, none of them its very end: from there every line is along the next edge)
                    foreach (double t in new[] { 0.5, 0.25, 0.75, 0.03, 0.97 }.Select(part => first + (last - first) * part).Prepend(Math.Clamp(Nearest(edge.Curve, p), first + (last - first) * 0.03, last - (last - first) * 0.03)))
                    {
                        if ((edge.Across?.Invoke(p) ?? edge.Side!(p, t)) < 0 && Place(known.Surface, edge.Curve.Value(t)) is { } there
                            && known.Edges.All(o => ReferenceEquals(o, edge) || o.Moves || o.Side is null || o.Line is null || o.Across?.Invoke(p) > on || !Crosses(here, there, o.Line))
                            && ends.TrueForAll(e => e.Of.Across?.Invoke(p) > on || !Crosses(here, there, e.Line)))
                        {
                            return true;
                        }
                    }
                }
                return false;
            }
            (double T, double Far)[] nearest = [.. known.Edges.Select(k => Nearest(k.Curve, p) is var t ? (t, k.Curve.Value(t).DistanceTo(p)) : default)];
            double least = nearest.Length == 0 ? 0 : nearest.Min(static n => n.Far);
            // (and straight out over an edge with a picked face only on the face's own side of the nearest edge that ends it: a log on the top
            // whose end stands out of the wall isn't made longer past its own end, above the top, where the wall drafted outwards would pass
            // it if the wall went on up; that was given, 1.13 too much, valid and unsaid, review 5)
            // (the nearest of all its edges: past the plane of an edge further off the face may well go on, as a boss's side does below the
            // underside of the part of it that hangs over)
            // (and only an edge with a face that has no edge with a picked face: one that has is carried on with them, and the round face with
            // it, as a bore's side is beside a pocket's wall where both break the moved face; three right moves and drafts were refused)
            for (int i = 0; i < known.Edges.Count; i++)
            {
                if (known.Edges[i].Apart && known.Edges[i].Side is { } own && nearest[i].Far <= least + on && own(p, nearest[i].T) < -on
                    && !(AtEnd(known.Edges[i].Curve, nearest[i].T) && Clear()))
                {
                    return false;
                }
            }
            bool within = true;
            for (int i = 0; i < known.Edges.Count; i++)
            {
                (EdgeCurveAdaptor curve, bool moves, Func<Point3D, double, double>? side, _, _) = known.Edges[i];
                double first = curve.FirstParameter(), last = curve.LastParameter(), t = nearest[i].T;
                if (moves && (t > first + 1e-6 * (last - first) && t < last - 1e-6 * (last - first) || curve.Value(first).DistanceTo(curve.Value(last)) <= on))
                {
                    return true;
                }
                within &= moves || nearest[i].Far > least + on || side is null || side(p, t) >= -on;
            }
            return within;

            static bool AtEnd(EdgeCurveAdaptor curve, double t) =>
                curve.FirstParameter() is var first && curve.LastParameter() is var last && (t <= first + 1e-6 * (last - first) || t >= last - 1e-6 * (last - first));

            // Whether the place is come to along the round face, straight out from an edge with a picked face, over none of the face's other edges. The nearest edge may be
            // the corner of a piece the face has further on, which bounds nothing here: a hole down through a wall and a post on it, the wall
            // drafted outwards below the post, was refused for the post's corner, and is right in 0.13.1 (review 7)
            bool Clear()
            {
                if (known.Surface is null || Place(known.Surface, p) is not { } to)
                {
                    return false;
                }
                (double U, double V) Near((double U, double V) at) => (at.U - 2 * Math.PI * Math.Round((at.U - to.U) / (2 * Math.PI)), at.V);
                for (int i = 0; i < known.Edges.Count; i++)
                {
                    if (known.Edges[i].Moves && !AtEnd(known.Edges[i].Curve, nearest[i].T) && Place(known.Surface, known.Edges[i].Curve.Value(nearest[i].T)) is { } start
                        && known.Edges.TrueForAll(o => o.Moves || !Over(Near(start), o.Curve)))
                    {
                        return true;
                    }
                }
                return false;

                bool Over((double U, double V) from, EdgeCurveAdaptor curve)
                {
                    (double first, double last) = (curve.FirstParameter(), curve.LastParameter());
                    (double U, double V)?[] line = [.. Enumerable.Range(0, 33).Select(k => Place(known.Surface!, curve.Value(first + (last - first) * k / 32)))];
                    for (int k = 1; k < line.Length; k++)
                    {
                        // (an edge that can't be placed is taken as crossed)
                        if (line[k - 1] is not { } a || line[k] is not { } b || Near(a) is var c && Near(b) is var d && Math.Abs(c.U - d.U) < Math.PI && Crosses(from, to, [c, d]))
                        {
                            return true;
                        }
                    }
                    return false;
                }
            }

            // Where the face's new part ends beside an edge with a picked face (a wall's new part lies between its neighbours carried on: not out in
            // front of a post's side, past the post's own corner). Followed from each end of that edge round the face, over the corners at which
            // it turns out, to the first at which it turns in: the edge after that corner, carried on straight back past it. Only
            // from the corner on, not its whole line: across the face that line bounds nothing (a slot in a shaft's end doesn't cut the far rim)
            List<(Bound Of, (double U, double V)[] Line)> Ends(Bound edge)
            {
                if (ends.TryGetValue(edge, out List<(Bound Of, (double U, double V)[] Line)>? lines))
                {
                    return lines;
                }
                ends.Add(edge, lines = []);
                double far = 4 * made.BoundsOrThrow(optimal: false).Size.Magnitude + 4 * solid.BoundsOrThrow(optimal: false).Size.Magnitude;
                foreach (bool first in new[] { true, false })
                {
                    Bound now = edge;
                    bool start = first, over = false;
                    for (int step = 0; step < 4; step++)
                    {
                        double low = now.Curve.FirstParameter(), high = now.Curve.LastParameter();
                        Point3D corner = now.Curve.Value(start ? low : high), inner = now.Curve.Value(start ? low + (high - low) * 0.05 : high - (high - low) * 0.05);
                        if (corner.DistanceTo(now.Curve.Value(start ? high : low)) <= 10 * on)
                        {
                            break;
                        }
                        (Bound Edge, bool First)? next = null;
                        foreach (Bound other in known.Edges.Where(o => !ReferenceEquals(o, now)))
                        {
                            bool atFirst = other.Curve.Value(other.Curve.FirstParameter()).DistanceTo(corner) <= 10 * on;
                            if (atFirst || other.Curve.Value(other.Curve.LastParameter()).DistanceTo(corner) <= 10 * on)
                            {
                                next = (other, atFirst);
                                break;
                            }
                        }
                        if (next is not { } to || to.Edge.Moves)
                        {
                            break;
                        }
                        // (an edge that bounds nothing, its neighbour level with the face or gone from the result, is walked over: a post across
                        // the rim of a cone, the top lowered: the post's side ends at the post's own corner carried on down, though the cone's
                        // edge that led to that corner is gone; a fin was left in front of the post, on the base too, review 5)
                        if (to.Edge.Side is null)
                        {
                            (now, start) = (to.Edge, !to.First);
                            continue;
                        }
                        double from = to.Edge.Curve.FirstParameter(), until = to.Edge.Curve.LastParameter(), t = to.First ? from : until, turn = to.Edge.Side(inner, t);
                        if (turn > 10 * on)
                        {
                            // (a face moved outwards goes out over the top of what stands beside it, and past the far edge of that top: the end of a rib on
                            // a block no longer than it, its sides drafted out past the block's own, was refused, and is right in 0.13.1. Not past an edge
                            // it comes to without going over a corner first, a chamfer beside the face, nor past a wall that stands up out of
                            // the face, a pocket's: both were given, 36 and 4.5 of volume wrong, with nothing said, review 6)
                            // (nor, where the faces take away, past the far wall of a wider part of the hollow whose step it went out over: the same turned
                            // inside out. A stepped slot's upper side drafted steeply into the block, the slot's end carried on with it: the lower part's
                            // side carried on up shut off all beyond it, and the draft was refused, 20 of the reader's 753 that 0.13.1 makes right)
                            if (over && (filling ? to.Edge.Falls : to.Edge.Rises))
                            {
                                break;
                            }
                            // (a straight edge only: where a round boss or bore meets the face, its edge carried on straight bounds nothing, and
                            // the edge itself already stops a line across it. A cone that bulges out of a boss's side at its foot shut off the
                            // whole of the side's new part, and the move, which the base makes, was refused)
                            if (to.Edge.Curve.GetType() != CurveKind.Line)
                            {
                                break;
                            }
                            // (from a little way along the edge, so that nothing passes between the two at the corner)
                            Point3D along = to.Edge.Curve.Value(to.First ? from + (until - from) * 0.05 : until - (until - from) * 0.05);
                            Vector3D back = Tangent(to.Edge.Curve, t) * (to.First ? -1 : 1);
                            if (Place(known.Surface!, along) is { } a && Place(known.Surface!, corner + back * far) is { } b)
                            {
                                lines.Add((to.Edge, [a, b]));
                            }
                            break;
                        }
                        (now, start, over) = (to.Edge, !to.First, true);
                    }
                }
                return lines;
            }
        }

        // Whether what the picked faces are of filled part of a round hollow (a hole, a countersink, a ball's or a ring's) that should be open again, and that is still solid.
        // Asked of the hollow itself and not of the faces the result shows there: the filling may show as a sliver, only past the far side of a rib, or not at all but
        // inside the hollow (review 8: a rib's side moved in over a ball's hollow, 31928.490 for 31890.637 and six more, valid and with nothing said). A place in the layer
        // within the hollow's walls, solid before and after, is such a filling unless it is of something else that stands in the hollow, a post or a rib that crosses this one
        // in a round tray: that goes on past the old surface, or has a side of its own, which one comes to along the layer before leaving the hollow
        // (a place that can't be decided counts as neither: one of thousands isn't to lose a move that is right)
        string? Stuffed(Surface from, Surface to, List<Face> faces, HashSet<Shape> beside, Func<Point3D, bool> within)
        {
            // (a bound for a part with very many holes, told by a warning where it's come to)
            const int most = 20_000;
            HashSet<Shape>? ends = null;
            int looked = 0;
            foreach ((Face face, BoundingBox _) in before)
            {
                if (looked > most)
                {
                    return null;
                }
                if (picked.Contains(face) || Basis(Tool.Surface(face)) is not ((CylindricalSurface or ConicalSurface or SphericalSurface or ToroidalSurface) and ElementarySurface basis)
                    || PointOf(face) is not { } skin || Outward(face, skin) is not { } open)
                {
                    continue;
                }
                Surface its = Facing(basis, face);
                if (Height(its, skin + open * 1e-3) > Height(its, skin - open * 1e-3))
                {
                    continue;
                }
                // (a hole goes as far along its axis as its side does)
                Vector3D axis = Along(its);
                double[] along = its is CylindricalSurface or ConicalSurface ? [.. face.AllEdges().Where(static e => !e.IsDegenerate).SelectMany(Spaced).Select(p => new Vector3D(basis.Origin, p).Dot(axis))] : [];
                (double low, double high) = along.Length > 0 ? (along.Min(), along.Max()) : (0, 0);
                double wide = its switch
                {
                    SphericalSurface ball => ball.Radius,
                    ToroidalSurface ring => ring.MajorRadius + ring.MinorRadius,
                    CylindricalSurface hole => hole.Radius,
                    ConicalSurface cone => Math.Max(Math.Abs(cone.ReferenceRadius + low * Math.Tan(cone.SemiAngle.Radians)), Math.Abs(cone.ReferenceRadius + high * Math.Tan(cone.SemiAngle.Radians))),
                    _ => 0,
                };
                Point3D middle = basis.Origin + axis * ((low + high) / 2);
                double size = Math.Sqrt(wide * wide + (high - low) * (high - low) / 4);
                bool In(Point3D p) => Height(its, p) < -4 * off && (along.Length == 0 || new Vector3D(basis.Origin, p).Dot(axis) is var z && z > low + 4 * off && z < high - 4 * off);
                if (((its is CylindricalSurface tube ? Sliver(tube, low, high, In) : null) ?? Filling(face, [its], middle, size, In)) is { } still)
                {
                    return $"the moved faces would leave what fills a hollow, by {LocalFrame.Said(still, "G6")}";
                }
            }
            if (looked > most)
            {
                return null;
            }
            // (a pocket with flat sides, by those of its walls that have all of it before them)
            foreach ((List<Face> its, List<(Surface Surface, int Side)> walls) in Pockets())
            {
                BoundingBox box = its.Select(static f => f.BoundsOrThrow(optimal: false)).Aggregate(static (a, b) => a.Union(b));
                if (Filling(its[0], [.. walls.Select(static w => w.Surface)], box.Center, box.Size.Magnitude / 2, p => box.Contains(p) && walls.TrueForAll(w => Height(w.Surface, p) * w.Side > 4 * off)) is { } still)
                {
                    return $"the moved faces would leave what fills a hollow, by {LocalFrame.Said(still, "G6")}";
                }
            }
            return null;

            // The hollows with flat walls, three or more: faces that join each other round an inner corner
            IEnumerable<(List<Face> Faces, List<(Surface Surface, int Side)> Walls)> Pockets()
            {
                // (not the faces of what the picked ones are of, a rib's top, foot, ends and other side: those meet the pocket's walls in inner corners too)
                var seen = new HashSet<Shape>(picked, ShapeHasher.Instance);
                for (int k = 0; k < 2; k++)
                {
                    seen.UnionWith([.. seen.Select(static f => ShapeCasts.Face(f)).SelectMany(f => neighbours.Edges(f).Where(static e => !e.IsDegenerate)
                        .SelectMany(e => neighbours.Faces(e).Where(o => !seen.Contains(o) && Leads(f, o, e) is < -1e-4))).Select(static f => (Shape)f)]);
                }
                foreach ((Face first, BoundingBox _) in before)
                {
                    if (Basis(Tool.Surface(first)) is not PlaneSurface || !seen.Add(first))
                    {
                        continue;
                    }
                    var its = new List<Face> { first };
                    for (int i = 0; i < its.Count; i++)
                    {
                        foreach (Edge side in neighbours.Edges(its[i]).Where(static e => !e.IsDegenerate))
                        {
                            foreach (Face joined in neighbours.Faces(side).Where(f => !f.IsSame(its[i]) && !picked.Contains(f) && !seen.Contains(f)))
                            {
                                if (Leads(its[i], joined, side) is > 1e-4)
                                {
                                    seen.Add(joined);
                                    its.Add(joined);
                                }
                            }
                        }
                    }
                    if (its.Count > 2 && Walls(its) is { } all && all.Where(w => Holds([w], its)).ToList() is { Count: > 2 } walls && walls.Exists(static w => w.Surface is PlaneSurface))
                    {
                        yield return (its, walls);
                    }
                }
            }

            // Where the layer is still solid within a hollow, and not of something else that stands in it
            Point3D? Filling(Face face, List<Surface> walls, Point3D middle, double size, Func<Point3D, bool> between)
            {
                if (!Bare(walls, Places(middle, size, q => within(q) && between(q))))
                {
                    return null;
                }
                // (solid places, and with them those from which one leaves the hollow before the old surface)
                var inside = new List<Point3D>();
                var near = new List<Point3D>();
                foreach (Point3D p in Places(middle, size, q => within(q) && between(q)))
                {
                    Cancellation.ThrowIfRequested();
                    if (++looked > most)
                    {
                        unread?.Add((face, p));
                        return null;
                    }
                    if (KeptClassifiers.State(made, p, Tolerances.Linear) != Containment.In || KeptClassifiers.State(solid, p, Tolerances.Linear) != Containment.In || Foot(from, p) is not { } foot)
                    {
                        continue;
                    }
                    Point3D past = foot + new Vector3D(p, foot).Normalized() * (40 * off);
                    if (!between(past))
                    {
                        near.Add(p);
                    }
                    else if (KeptClassifiers.State(solid, past, Tolerances.Linear) != Containment.Out)
                    {
                        // (what stands in the hollow goes on past the old surface: which of the rest is of it can't be told)
                        return null;
                    }
                    else
                    {
                        inside.Add(p);
                    }
                }
                return Some(inside).Where(p => !Else(p, size, between)).Concat(inside.Count == 0 ? Some(near).Where(Joined) : []).Select(static p => (Point3D?)p).FirstOrDefault();
            }

            // The same of the thin strip of a hole that shows past the flat side of something else standing in it, a second rib across the hole: the places spread over the
            // hole miss it, and that rib goes on past the old surface. A strip 0.042 wide was left filled, 0.104 of 31600.7, with nothing said
            Point3D? Sliver(CylindricalSurface tube, double low, double high, Func<Point3D, bool> between)
            {
                Vector3D axis = Along(tube);
                foreach (Face wall in beside.Select(static f => ShapeCasts.Face(f)))
                {
                    if (Basis(Tool.Surface(wall)) is not PlaneSurface || Walls([wall]) is not [var (plane, side)] || Math.Abs(Along(plane).Dot(axis)) > 1e-9
                        || tube.Radius + Height(plane, tube.Origin) * side is var wide && (wide < 16 * off || wide > tube.Radius / 8))
                    {
                        continue;
                    }
                    Vector3D open = Along(plane) * (Math.Sign(Height(plane, tube.Origin + Along(plane)) - Height(plane, tube.Origin)) * side);
                    for (int k = 0; k < 16; k++)
                    {
                        Point3D p = tube.Origin + open * (tube.Radius - wide / 2) + axis * (low + (high - low) * (k + 0.5) / 16);
                        if (within(p) && between(p) && Foot(from, p) is { } foot && !between(foot + new Vector3D(p, foot).Normalized() * (40 * off))
                            && KeptClassifiers.State(made, p, Tolerances.Linear) == Containment.In && Joined(p))
                        {
                            return p;
                        }
                    }
                }
                return null;
            }

            // Whether a wall of a hollow isn't to be seen somewhere in the layer, as it is where something fills the hollow there. Most moves end here: to ask
            // a face for a place costs a hundredth of asking the solid, and a shaft with a hole across it took 6.4 s for 0.8 s
            bool Bare(List<Surface> walls, IEnumerable<Point3D> places)
            {
                List<(Face Face, BoundingBox Box)>[] shown = [.. walls.Select(w => before.Where(b => Basis(Tool.Surface(b.Face)) is { } its && Alike(its, w)).Select(b => (b.Face, b.Box.Enlarged(on))).ToList())];
                foreach (Point3D p in places)
                {
                    Cancellation.ThrowIfRequested();
                    int k = 0;
                    for (int i = 1; i < walls.Count; i++)
                    {
                        k = Math.Abs(Height(walls[i], p)) < Math.Abs(Height(walls[k], p)) ? i : k;
                    }
                    if (Skin(walls[k], p) is { } skin && within(skin) && !shown[k].Exists(b => b.Box.Contains(skin) && LooseFaces.IsOn(b.Face, skin, on) != false))
                    {
                        return true;
                    }
                }
                return false;
            }

            // The nearest place of a wall
            static Point3D? Skin(Surface wall, Point3D p)
            {
                if (wall is not (SphericalSurface or ToroidalSurface))
                {
                    return Foot(wall, p);
                }
                var round = (ElementarySurface)wall;
                Point3D of = round.Origin;
                if (wall is ToroidalSurface ring)
                {
                    Vector3D out1 = new(of, p);
                    out1 -= Along(wall) * out1.Dot(Along(wall));
                    if (out1.Magnitude < Near)
                    {
                        return null;
                    }
                    of += out1.Normalized() * ring.MajorRadius;
                }
                Vector3D way = new(of, p);
                return way.Magnitude < Near ? null : of + way.Normalized() * (wall is ToroidalSurface thick ? thick.MinorRadius : ((SphericalSurface)wall).Radius);
            }

            // Places just in the layer over the new surface, and at three levels from there to the old one: at each, spread over the part of it that is wanted
            IEnumerable<Point3D> Places(Point3D middle, double size, Func<Point3D, bool> wanted)
            {
                const int coarse = 48, fine = 24;
                Vector3D axis = Along(from), x = axis.Cross(Math.Abs(axis.X) < 0.7 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Normalized(), y = axis.Cross(x);
                Point3D origin = ((ElementarySurface)from).Origin;
                double height = new Vector3D(origin, middle).Dot(axis), steep = from is PlaneSurface && to is PlaneSurface ? axis.Dot(Along(to)) : 1, across = from is PlaneSurface ? size : Math.PI;
                if (Math.Abs(steep) < 0.05)
                {
                    yield break;
                }
                foreach (double part in new[] { 1, 0.75, 0.5, 0.25 })
                {
                    double u0 = double.MaxValue, u1 = double.MinValue, v0 = u0, v1 = u1;
                    for (int i = 0; i < coarse * coarse; i++)
                    {
                        double u = across * (2 * (i % coarse + 0.5) / coarse - 1), v = size * (2 * (i / coarse + 0.5) / coarse - 1);
                        if (wanted(At(u, v, part)))
                        {
                            (u0, u1, v0, v1) = (Math.Min(u0, u), Math.Max(u1, u), Math.Min(v0, v), Math.Max(v1, v));
                        }
                    }
                    if (u0 > u1)
                    {
                        continue;
                    }
                    (u0, u1, v0, v1) = (u0 - across / coarse, u1 + across / coarse, v0 - size / coarse, v1 + size / coarse);
                    for (int i = 0; i < fine * fine; i++)
                    {
                        if (At(u0 + (u1 - u0) * (i % fine + 0.5) / fine, v0 + (v1 - v0) * (i / fine + 0.5) / fine, part) is var p && wanted(p))
                        {
                            yield return p;
                        }
                    }
                }

                Point3D At(double u, double v, double part)
                {
                    Point3D at;
                    double rise;
                    Vector3D way;
                    if (from is PlaneSurface)
                    {
                        (at, way) = (middle - axis * height + x * u + y * v, axis);
                        rise = -new Vector3D(((ElementarySurface)to).Origin, at).Dot(Along(to)) / steep;
                    }
                    else
                    {
                        (double sin, double cos) = Math.SinCos(u);
                        (at, way) = (origin + axis * (height + v), x * cos + y * sin);
                        double was = -Height(from, at);
                        at += way * was;
                        rise = -Height(to, at);
                    }
                    return at + way * (part == 1 ? rise - Math.Sign(rise) * 40 * off : rise * part);
                }
            }

            static IEnumerable<Point3D> Some(List<Point3D> all) => all.Where((_, k) => k % (all.Count / 8 + 1) == 0);

            // Whether it's solid all the way from a place to the old surface: the hollow ends before that, under what the picked faces are of. A post in a pit with a lid
            // over it isn't joined to the lid's side so
            bool Joined(Point3D p) => Foot(from, p) is { } foot && Enumerable.Range(1, 15).All(k => KeptClassifiers.State(solid, p + new Vector3D(p, foot) * (k / 16.0), Tolerances.Linear) == Containment.In);

            // Whether something else stands there, with a side of its own: neither a picked face nor an end of what they are of, which falls away from them
            bool Else(Point3D p, double size, Func<Point3D, bool> inside)
            {
                ends ??= new(faces.SelectMany(f => neighbours.Edges(f).Where(static e => !e.IsDegenerate).Select(e => (Of: f, Edge: e)))
                    .SelectMany(o => neighbours.Faces(o.Edge).Where(f => !picked.Contains(f) && Falls(o.Of, f, o.Edge))).Select(static f => (Shape)f), ShapeHasher.Instance);
                if (Foot(from, p) is not { } foot || Away(from, foot) is not { } up)
                {
                    return true;
                }
                Vector3D x = up.Cross(Math.Abs(up.X) < 0.7 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Normalized(), y = up.Cross(x);
                const int ways = 12, steps = 32;
                for (int k = 0; k < ways; k++)
                {
                    (double sin, double cos) = Math.SinCos(2 * Math.PI * k / ways);
                    Vector3D way = x * cos + y * sin;
                    Point3D last = p;
                    for (int i = 1; i <= steps; i++)
                    {
                        Point3D q = p + way * (2 * size * i / steps);
                        if (!within(q) || !inside(q))
                        {
                            break;
                        }
                        if (KeptClassifiers.State(solid, q, Tolerances.Linear) == Containment.In)
                        {
                            last = q;
                            continue;
                        }
                        for (int j = 0; j < 40 && last.DistanceTo(q) > Tolerances.Linear; j++)
                        {
                            Point3D between = last + new Vector3D(last, q) * 0.5;
                            (last, q) = KeptClassifiers.State(solid, between, Tolerances.Linear) == Containment.In ? (between, q) : (last, between);
                        }
                        // (the same end may show again inside the hollow, as a face of its own)
                        if (before.Any(b => b.Box.Enlarged(on).Contains(q) && !picked.Contains(b.Face) && !ends.Contains(b.Face) && LooseFaces.IsOn(b.Face, q, on) == true
                                            && !(Basis(Tool.Surface(b.Face)) is { } its && (Alike(its, from) || ends.Any(e => Basis(Tool.Surface(ShapeCasts.Face(e))) is { } end && Alike(its, end))))))
                        {
                            return true;
                        }
                        break;
                    }
                }
                return false;
            }

            static bool Alike(Surface a, Surface b) => a.GetType() == b.GetType() && SameSurface(a, b);

            static Vector3D? Away(Surface surface, Point3D at) => surface is PlaneSurface ? Along(surface)
                : new Vector3D(((ElementarySurface)surface).Origin, at) is var out1 && out1 - Along(surface) * out1.Dot(Along(surface)) is { Magnitude: > Near } away ? away.Normalized() : null;

            static bool Falls(Face face, Face other, Edge edge)
            {
                var curve = new EdgeCurveAdaptor(edge);
                double middle = (curve.FirstParameter() + curve.LastParameter()) / 2;
                Point3D at = curve.Value(middle);
                return Outward(face, at) is { } normal && Inside(other, Tool.Surface(other)!, curve, middle, at, 0.1) is { } on1 && new Vector3D(at, on1).Dot(normal) < -1e-4 * at.DistanceTo(on1);
            }
        }

        // Whether a place where a face is made longer lies over a hollow that opens in that face and is filled there by what the picked faces are of: a hole
        // that breaks out through a drum's side, with a rib across it. The rib's side moved in half-way across the hole, what filled the hole stayed, and the
        // drum's side was carried on across it, 52.9 of 7528.1 too much, valid and with nothing said (review 7). The hollow comes to a wall of the rib that
        // stays: from the place straight along the face to just past that wall there is nothing, on the hollow's side of an edge the face has there
        bool Plugged(Face[] faces, Surface its, Point3D p, HashSet<Shape> beside)
        {
            var known = faces.Select(f => plugged.TryGetValue(f, out (List<(Face Wall, Surface Its, Surface Hollow, double Own)> Mouths, List<Surface> Ends) read) ? read : plugged[f] = Read(f)).ToArray();
            foreach ((Face wall, Surface flat, Surface hollow, double own) in known.SelectMany(static k => k.Mouths))
            {
                if (Height(hollow, p) * own > -2 * off)
                {
                    continue;
                }
                // (to where the two surfaces cross, a few steps where they aren't square to each other)
                Point3D? at = p;
                for (int k = 0; k < 20 && at is { } q; k++)
                {
                    at = Foot(flat, q) is { } on1 ? Foot(its, on1) : null;
                }
                if (at is { } cross && Outward(wall, cross) is { } away && Foot(its, cross + away * (40 * off)) is { } past && Height(hollow, past) * own < -2 * off
                    && KeptClassifiers.Decided(solid, past, Tolerances.Linear) == Containment.Out
                    // (and with no wall of it, or of another hollow, carried on between the two)
                    && known.SelectMany(static k => k.Ends).All(e => Height(e, p) is var a && Height(e, past) is var b && (Math.Abs(a) < 2 * off || Math.Abs(b) < 2 * off || a * b > 0)))
                {
                    return true;
                }
            }
            return false;

            // The walls that stand up out of the face where a hollow in it comes to them, and all the surfaces the face falls away at
            (List<(Face Wall, Surface Its, Surface Hollow, double Own)> Mouths, List<Surface> Ends) Read(Face face)
            {
                List<(Face Wall, Surface Its, Surface Hollow, double Own)> mouths = [];
                List<Surface> ends = [];
                Edge[] all = [.. neighbours.Edges(face).Where(static e => !e.IsDegenerate)];
                foreach (Edge edge in all)
                {
                    if (neighbours.Faces(edge).FirstOrDefault(f => !f.IsSame(face)) is not { IsDefault: false } hollow || picked.Contains(hollow) || Basis(Tool.Surface(hollow)) is not ((PlaneSurface or CylindricalSurface or ConicalSurface or SphericalSurface or ToroidalSurface) and { } its) || !Leads(hollow, edge, -1))
                    {
                        continue;
                    }
                    Surface round = Facing(its, hollow);
                    ends.Add(round);
                    if (beside.Contains(hollow))
                    {
                        continue;
                    }
                    var curve = new EdgeCurveAdaptor(edge);
                    double middle = (curve.FirstParameter() + curve.LastParameter()) / 2;
                    if (Inside(face, Tool.Surface(face)!, curve, middle, curve.Value(middle), 0.1) is not { } inner)
                    {
                        continue;
                    }
                    foreach (Edge end in all.Where(e => !e.IsSame(edge) && e.AllVertices().Any(v => edge.AllVertices().Any(w => w.IsSame(v)))))
                    {
                        if (neighbours.Faces(end).FirstOrDefault(f => !f.IsSame(face)) is { IsDefault: false } wall && beside.Contains(wall) && Basis(Tool.Surface(wall)) is (PlaneSurface or CylindricalSurface or ConicalSurface) and { } flat && Leads(wall, end, 1))
                        {
                            mouths.Add((wall, Facing(flat, wall), round, Math.Sign(Height(round, inner))));
                        }
                    }
                }
                return (mouths, ends);

                // (a wall that stands up out of the face, as past one that is level with the part's end there is nothing anyway, or one that falls away from it)
                bool Leads(Face wall, Edge edge, int way)
                {
                    var curve = new EdgeCurveAdaptor(edge);
                    double middle = (curve.FirstParameter() + curve.LastParameter()) / 2;
                    Point3D at = curve.Value(middle);
                    return Outward(face, at) is { } normal && Inside(wall, Tool.Surface(wall)!, curve, middle, at, 0.1) is { } on1 && new Vector3D(at, on1).Dot(normal) * way > 1e-4 * at.DistanceTo(on1);
                }
            }
        }

        // Whether a place on a flat face made longer, in a piece of it apart from the face the solid had, is come to from an edge the face has with
        // a picked face with nothing of the result in the way, just off the face. A pocket's ceiling that comes to a round side short of the
        // pocket's own wall has no corner with that wall, so nothing told that it ends there: carried on past it, it cut the top of a hole
        // beside the pocket off flat, 0.042 of 12734, valid and with nothing said (review 6). Where all that's in the way stood there before (a post
        // in a slot whose wall is made longer past it, `near nb` 403.1 and `near` 91.8) the face does go on behind it; what the move added tells
        // that the face ends there
        bool Open(Face face, Point3D p, Vector3D side)
        {
            // (nothing is added where the faces take away)
            if (!filling)
            {
                return true;
            }
            const int parts = 24;
            bool added = false;
            foreach (Edge edge in neighbours.Edges(face).Where(e => !e.IsDegenerate && neighbours.Faces(e).Any(f => picked.Contains(f))))
            {
                var curve = new EdgeCurveAdaptor(edge);
                double first = curve.FirstParameter(), last = curve.LastParameter();
                foreach (double t in new[] { 0.5, 0.25, 0.75, 0.03, 0.97 }.Select(part => first + (last - first) * part).Prepend(Math.Clamp(Nearest(curve, p), first + (last - first) * 0.03, last - (last - first) * 0.03)))
                {
                    Vector3D way = new(p, curve.Value(t));
                    bool clear = true;
                    // (no further along a line than it takes to tell: a draft's check has little work to spend)
                    for (int k = 1; k < parts && (clear || !added); k++)
                    {
                        Point3D q = p + way * ((double)k / parts) + side * (2 * off);
                        if (KeptClassifiers.Decided(made, q, Tolerances.Linear) == Containment.In)
                        {
                            clear = false;
                            added = added || KeptClassifiers.Decided(solid, q, Tolerances.Linear) == Containment.Out;
                        }
                    }
                    if (clear)
                    {
                        return true;
                    }
                }
            }
            return !added;
        }

        // Where a bar runs right through what is taken away, and before the moved faces only its top shows, all of it between the bar's sides, that show on the far side:
        // past those sides nothing of it is left. Two ribs across a round bowl, the higher one's side moved in: a lump of 3.39 of 30455.9 was left on the bowl's floor
        // beside the lower one, level with its top, with nothing said
        string? Widened(HashSet<Shape> beside, Func<Point3D, double> behind, Func<Point3D, bool> within)
        {
            foreach (Face top in beside.Select(static f => ShapeCasts.Face(f)))
            {
                if (Basis(Tool.Surface(top)) is not PlaneSurface || Walls([top]) is not [var level])
                {
                    continue;
                }
                // (where the bar is level with what the moved faces are of, the two tops are one face)
                Point3D[] skin = [.. neighbours.Edges(top).Where(static e => !e.IsDegenerate).SelectMany(Spaced).Where(p => behind(p) < 2 * off)];
                // (only in a round hollow that the top ends at: elsewhere what is past the bar's side, under the moved faces' foot, is the block's own)
                List<Surface> bowls = [.. neighbours.Edges(top).Where(static e => !e.IsDegenerate).SelectMany(neighbours.Faces).Where(f => beside.Contains(f)).DistinctBy(static f => (Shape)f, ShapeHasher.Instance).Select(Hollow).OfType<Surface>()];
                if (bowls.Count == 0 || !Array.Exists(skin, p => behind(p) < -2 * off))
                {
                    continue;
                }
                foreach (Face far in before.Select(static b => b.Face).Where(f => f.IsSame(top) || !picked.Contains(f) && !beside.Contains(f) && Basis(Tool.Surface(f)) is PlaneSurface its && SameSurface(its, level.Surface)))
                {
                    if (Walls([far]) is not [var same] || !SameWall(same, level))
                    {
                        continue;
                    }
                    foreach (Edge edge in neighbours.Edges(far).Where(static e => !e.IsDegenerate && new EdgeCurveAdaptor(e).GetType() == CurveKind.Line))
                    {
                        if (neighbours.Faces(edge).FirstOrDefault(f => !f.IsSame(far)) is not { IsDefault: false } wall || picked.Contains(wall) || Basis(Tool.Surface(wall)) is not PlaneSurface
                            || !(Leads(far, wall, edge) < -1e-4) || Walls([wall]) is not [var (plane, side)] || !Array.TrueForAll(skin, p => Height(plane, p) * side < 2 * off))
                        {
                            continue;
                        }
                        // (along the bar's edge, just past its side and under its top, as far as the top goes on the moved faces' side)
                        var curve = new EdgeCurveAdaptor(edge);
                        Point3D start = curve.Value(curve.FirstParameter());
                        Vector3D way = new Vector3D(start, curve.Value(curve.LastParameter())).Normalized();
                        double[] along = [.. skin.Select(p => new Vector3D(start, p).Dot(way))];
                        (double low, double high) = (Math.Min(0, along.Min()), Math.Max(0, along.Max()));
                        for (int k = 0; k < 64; k++)
                        {
                            Point3D q = start + way * (low + (high - low) * (k + 0.5) / 64) + Along(plane) * (side * 40 * off) - Along(level.Surface) * (level.Side * 40 * off);
                            if (within(q) && bowls.Exists(b => Height(b, q) < -4 * off) && KeptClassifiers.State(made, q, Tolerances.Linear) == Containment.In && KeptClassifiers.State(solid, q, Tolerances.Linear) == Containment.In
                                && KeptClassifiers.State(made, q + Along(level.Surface) * (level.Side * 80 * off), Tolerances.Linear) == Containment.Out)
                            {
                                return $"the moved faces would leave more of what runs through them than there is of it, by {LocalFrame.Said(q, "G6")}";
                            }
                        }
                    }
                }
            }
            return null;

            static Surface? Hollow(Face face) => Basis(Tool.Surface(face)) is (CylindricalSurface or ConicalSurface or SphericalSurface or ToroidalSurface) and { } basis && PointOf(face) is { } at && Outward(face, at) is { } open
                && Facing(basis, face) is var its && Height(its, at + open * 1e-3) < Height(its, at - open * 1e-3) ? its : null;
        }

        // Where the edge between two flat walls of a pocket ends in another hollow, a ring groove along a bore, and what the faces add comes to it again on that hollow's
        // far side: only one of the two walls has an edge with the faces there, and the other wasn't carried on. A bore made narrower past such a corner left out
        // 0.217 of 83555.7, valid and with nothing said
        string? Behind(HashSet<Shape> beside, Func<Point3D, double> above, Func<Point3D, double> below)
        {
            (Surface Surface, int Side)? Its(Face face) => Walls([face]) is [var wall] ? wall : null;
            foreach (Face wall in beside.Select(static f => ShapeCasts.Face(f)).Where(static f => Basis(Tool.Surface(f)) is PlaneSurface))
            {
                foreach (Edge edge in neighbours.Edges(wall).Where(static e => !e.IsDegenerate && new EdgeCurveAdaptor(e).GetType() == CurveKind.Line))
                {
                    if (neighbours.Faces(edge).FirstOrDefault(f => !f.IsSame(wall)) is not { IsDefault: false } other || !beside.Contains(other) || Basis(Tool.Surface(other)) is not PlaneSurface
                        || !(Leads(wall, other, edge) > 1e-4) || Its(wall) is not { } one || Its(other) is not { } two)
                    {
                        continue;
                    }
                    var curve = new EdgeCurveAdaptor(edge);
                    (Point3D a, Point3D b) = (curve.Value(curve.FirstParameter()), curve.Value(curve.LastParameter()));
                    foreach ((Point3D start, Point3D end) in new[] { (a, b), (b, a) })
                    {
                        // (from this wall alone, by the far side of what cuts the edge off: a face beside the picked ones that this wall meets round an outer corner)
                        Vector3D way = new Vector3D(start, end).Normalized();
                        foreach (Face floor in neighbours.Edges(wall).Where(static e => !e.IsDegenerate).SelectMany(e => neighbours.Faces(e).Where(f => beside.Contains(f) && !f.IsSame(wall) && Leads(wall, f, e) < -1e-4)))
                        {
                            if (Its(floor) is not { Surface: PlaneSurface plane } far || way.Dot(Along(plane)) is var steep && Math.Abs(steep) < 1e-6 || Height(plane, end) * far.Side < 4 * off)
                            {
                                continue;
                            }
                            double t = -Height(plane, end) / steep;
                            Point3D corner = end + way * t;
                            if (t < 4 * off || above(corner) < 80 * off || below(corner) < 80 * off || KeptClassifiers.Decided(solid, end + way * (t / 2), Tolerances.Linear) != Containment.Out)
                            {
                                continue;
                            }
                            // (just past the far side, before this wall and behind the other)
                            (Vector3D f, Vector3D g, Vector3D h) = (Along(plane) * -far.Side, Along(one.Surface) * one.Side, Along(two.Surface) * -two.Side);
                            double scale = 40 * off / f.Dot(g.Cross(h));
                            Point3D q = corner + (g.Cross(h) + h.Cross(f) + f.Cross(g)) * scale;
                            if (Height(plane, q) * far.Side < -2 * off && Height(one.Surface, q) * one.Side > 2 * off && Height(two.Surface, q) * two.Side < -2 * off
                                && above(q) > 2 * off && below(q) > 2 * off && KeptClassifiers.Decided(solid, q, Tolerances.Linear) == Containment.Out
                                && KeptClassifiers.Decided(made, q, Tolerances.Linear) == Containment.Out
                                // (and where it's behind both walls the faces did add something: past the part's end there is nothing to leave out)
                                && KeptClassifiers.Decided(made, corner + (g.Cross(h) - h.Cross(f) + f.Cross(g)) * scale, Tolerances.Linear) == Containment.In)
                            {
                                return $"the moved faces would leave out part of what they add behind another hollow, by {LocalFrame.Said(q, "G6")}";
                            }
                        }
                    }
                }
            }
            return null;
        }

        // Whether each piece of the layer the faces add in is full or empty as the faces beside them say, however the result was made. Where the old surface
        // is empty past an edge of the picked faces, a hollow comes to it, and goes on in the layer between the walls it had there, carried on: what
        // no hollow has is the faces' own. The other checks ask whether each new face carries on an old one, and so may a face in the wrong place: of two grooves
        // that cross in the layer, one's wall came again past the other and cut a wedge in the new side; a bar the two cut loose was left out, 32 of
        // 19104; and where one way had refused, the next hung the side 10 below the part's own bottom, each valid and with nothing said (review 7).
        // Of flat faces, and of round ones in planes through their axis; only where every edge can be read; what lies past an edge with something that stands out in front isn't told.
        // Asked just beside each line where two of the walls cross, at some heights of the layer: every piece between them has such a corner
        string? Filled(Surface from, Surface to, List<Face> faces, bool level, double sign, Func<Point3D, double> above, Func<Point3D, double> below)
        {
            var walls = new List<Wall>();
            var sides = new HashSet<Shape>(ShapeHasher.Instance);
            foreach (Edge edge in faces.SelectMany(neighbours.Edges).Where(static e => !e.IsDegenerate).DistinctBy(static e => (Shape)e, ShapeHasher.Instance))
            {
                Face[] two = [.. neighbours.Faces(edge)];
                if (two.All(t => faces.Exists(f => f.IsSame(t))))
                {
                    continue;
                }
                if (two.Length != 2 || !two.Any(t => faces.Exists(f => f.IsSame(t))))
                {
                    return null;
                }
                (Face own, Face other) = faces.Exists(f => f.IsSame(two[0])) ? (two[0], two[1]) : (two[1], two[0]);
                if (Wall.At(edge, own, other, from, picked.Contains(other) ? moved.First(m => m.Face.IsSame(other)).To : null) is not { } wall)
                {
                    Unread();
                    return null;
                }
                walls.Add(wall);
                sides.Add(other);
            }
            // Says that the space wasn't checked, where a wall that can't be read might cut a piece loose: a strip of the picked faces no wider than three times what
            // is added there lies between it and an edge it shares no corner with
            void Unread()
            {
                if (unread is null)
                {
                    return;
                }
                (Edge Edge, Face Own, bool Reads, Point3D[] Line)[] ends = [.. faces.SelectMany(f => neighbours.Edges(f).Select(e => (Edge: e, Own: f))).Where(e => !e.Edge.IsDegenerate && neighbours.Faces(e.Edge).Any(o => !faces.Exists(f => f.IsSame(o))))
                    .Select(e => (e.Edge, e.Own, neighbours.Faces(e.Edge).All(o => faces.Exists(f => f.IsSame(o)) || Basis(Tool.Surface(o)) is PlaneSurface or CylindricalSurface or ConicalSurface), Spaced(e.Edge).ToArray()))];
                foreach ((Edge edge, Face own, bool _, Point3D[] line) in ends.Where(static e => !e.Reads))
                {
                    // (a ball reaches no further than its own size)
                    SphericalSurface? ball = neighbours.Faces(edge).Where(o => !faces.Exists(f => f.IsSame(o))).Select(static o => Basis(Tool.Surface(o))).OfType<SphericalSurface>().FirstOrDefault();
                    foreach ((Edge other, _, _, Point3D[] beside) in ends.Where(o => !o.Edge.IsSame(edge) && !o.Edge.AllVertices().Any(v => edge.AllVertices().Any(w => w.IsSame(v)))))
                    {
                        foreach (Point3D p in line)
                        {
                            for (int k = 1; k < beside.Length; k++)
                            {
                                var way = new Vector3D(beside[k - 1], beside[k]);
                                Point3D q = beside[k - 1] + way * (way.Magnitude > 0 ? Math.Clamp(new Vector3D(beside[k - 1], p).Dot(way) / way.Dot(way), 0, 1) : 0);
                                if (p.DistanceTo(q) < 3 * (Math.Abs(above(p)) + Math.Abs(below(p))) && !(ball is not null && q.DistanceTo(ball.Origin) > ball.Radius + Math.Abs(above(p)) + Math.Abs(below(p))) && Foot(from, p + new Vector3D(p, q) / 2) is { } middle && faces.Exists(f => LooseFaces.IsOn(f, middle, Tolerances.Linear) == true))
                                {
                                    unread.Add((own, middle));
                                    return;
                                }
                            }
                        }
                    }
                }
            }
            // (where the faces move level and every wall beside them runs straight along the move, no two walls cross in the layer: it's the faces' own outline
            // all the way, and has no piece to be wrong about)
            if (level && !sides.Overlaps(picked) && walls.TrueForAll(w => from is PlaneSurface ? Math.Abs(Along(w.Old).Dot(Along(from))) is var along && (w.Old is PlaneSurface ? along < 1e-12 : w.Old is CylindricalSurface && along > 1 - 1e-12)
                                                                                : w.Old is PlaneSurface && Math.Abs(Along(w.Old).Dot(Along(from))) > 1 - 1e-12))
            {
                return null;
            }
            // (of a slot's round wall that rises from a straight edge the result has nothing that is only on the half of the circle the slot isn't on, whichever way made
            // it: elsewhere the circle has come round again. It took the edge off the new side and the block's bottom, right along, 26.2 of 22395.9, valid and with
            // nothing said, review 7)
            IEnumerable<Face> Its(Wall arc) => after.Select(static a => a.Face).Where(f => !had.Contains(f) && Basis(Tool.Surface(f)) is CylindricalSurface its && SameSurface(its, arc.Now));
            foreach (Wall arc in walls.Where(static w => w.Rising is not null))
            {
                foreach (Face face in Its(arc))
                {
                    // (a face of which nothing is on that half; the round side of a bar with a flat on it is one face, on both)
                    Point3D[] skin = [.. face.AllEdges().Where(static e => !e.IsDegenerate).SelectMany(Spaced)];
                    if (walls.Where(w => w.Rising is not null && SameSurface(w.Now, arc.Now)).All(w => Array.TrueForAll(skin, p => w.Rising!.Off(p) > 0.01))
                        && skin.Where(p => above(p) > 2 * off).Select(static p => (Point3D?)p).FirstOrDefault() is { } round)
                    {
                        return $"the round wall of a slot beside the moved faces comes round again where they go, by {LocalFrame.Said(round, "G6")}";
                    }
                }
            }
            // (what another way made beside a slot's round wall that rises from a straight edge stands as it did before this was asked: that way's own answer is
            // nearly always right there, and what is left of such a slot is certain only where it meets nothing else)
            if (!strict && walls.Exists(static w => w.Rising is not null))
            {
                return null;
            }
            // The faces next to those, that the picked ones are all behind: a face that goes out past the end of the one beside it may stop at the next (a wall beside
            // a wedge that runs out to the part's end, moved past where the wedge ends, is level with the end; 0.13.1 refuses it)
            var next = new List<(Surface Surface, double Out)>();
            foreach (Face face in sides.SelectMany(s => neighbours.Edges(ShapeCasts.Face(s))).SelectMany(neighbours.Faces).Where(f => !sides.Contains(f) && !picked.Contains(f)).DistinctBy(static f => (Shape)f, ShapeHasher.Instance))
            {
                if (Basis(Tool.Surface(face)) is (PlaneSurface or CylindricalSurface or ConicalSurface) and { } its && PointOf(face) is { } on1 && Outward(face, on1) is { } away && Facing(its, face) is var round
                    && Math.Sign(Height(round, on1 + away * 1e-3) - Height(round, on1 - away * 1e-3)) is var side && walls.TrueForAll(w => Array.TrueForAll(w.Line, p => Height(round, p) * side < 4 * off)))
                {
                    next.Add((round, side));
                }
            }
            const double by = 40 * off;
            Wall[] over = [];
            Rays? rays = null;
            if ((Turned() ?? Crossed()) is { } broken)
            {
                return broken;
            }
            if (from is not PlaneSurface || to is not PlaneSurface)
            {
                return null;
            }
            (Vector3D x, Vector3D y) = (new(((PlaneSurface)from).CoordinateSystem.XDirection), new(((PlaneSurface)from).CoordinateSystem.YDirection));
            (double, double) Flat(Point3D p) => new Vector3D(((PlaneSurface)from).Origin, p) is var d ? (d.Dot(x), d.Dot(y)) : default;
            (double U, double V)[][] lines = [.. walls.Select(w => w.Line.Select(Flat).ToArray())];
            // (the corners, a few of a round edge's)
            (double U, double V)[] corners = [.. lines.SelectMany(static l => l.Where((_, k) => k % 4 == 0 || k == l.Length - 1)).Distinct()];
            // What lies past each edge: between the walls that are seen from there in the old surface
            var hollows = new List<Wall[]>();
            var unknown = new List<Wall[]>();
            foreach (Wall wall in walls)
            {
                foreach (Point3D p in walls.Count <= 60 ? wall.Past : [wall.Past[0], wall.Past[2], wall.Past[4]])
                {
                    Cancellation.ThrowIfRequested();
                    // (from inside a round hole nothing else is seen)
                    bool hole = wall.Old is not PlaneSurface && wall.Was < 0 && wall.Line[0].DistanceTo(wall.Line[^1]) < off;
                    HashSet<int> seen = hole ? [] : Seen(Flat(p));
                    List<Wall> round = [.. walls.Where((w, i) => ReferenceEquals(w, wall) || seen.Contains(i) && w.Before(p) > 0)];
                    // (as many more, the nearest first, as leave none of the picked faces past them)
                    while (walls.Select(w => Inner(w, round)).FirstOrDefault(static q => q is not null) is { } inside)
                    {
                        if (walls.Where(w => w.Before(p) > 0 && w.Before(inside) < 4 * off && !round.Contains(w)).MinBy(w => w.Before(p)) is not { } more)
                        {
                            unknown.Add([wall]);
                            round.Clear();
                            break;
                        }
                        round.Add(more);
                    }
                    if (round.Count > 0)
                    {
                        // (a wall that runs back from the old surface has a hollow, or the open, past it; one that runs forward has what stands there)
                        (wall.Ahead * sign < 0 ? hollows : unknown).Add([.. round]);
                    }
                }
            }
            // The walls whose edges are the first come to from a place, straight along the old surface: looking just to either side of each corner
            HashSet<int> Seen((double U, double V) p)
            {
                var seen = new HashSet<int>();
                // (of a great many, the nearest: what is missed is added where the picked faces show it's needed)
                foreach ((double u, double v) in corners.Length <= 200 ? corners : corners.OrderBy(c => (c.U - p.U) * (c.U - p.U) + (c.V - p.V) * (c.V - p.V)).Take(48))
                {
                    double angle = Math.Atan2(v - p.V, u - p.U);
                    foreach (double turn in new[] { -1e-5, 1e-5 })
                    {
                        (double sin, double cos) = Math.SinCos(angle + turn);
                        (double Far, int Of) first = (double.PositiveInfinity, -1);
                        for (int i = 0; i < lines.Length; i++)
                        {
                            for (int k = 1; k < lines[i].Length; k++)
                            {
                                (double au, double av, double bu, double bv) = (lines[i][k - 1].U - p.U, lines[i][k - 1].V - p.V, lines[i][k].U - p.U, lines[i][k].V - p.V);
                                double a = cos * av - sin * au, b = cos * bv - sin * bu;
                                if (a * b <= 0 && a != b && (au * cos + av * sin) + a / (a - b) * ((bu - au) * cos + (bv - av) * sin) is > 0 and var far && far < first.Far)
                                {
                                    first = (far, i);
                                }
                            }
                        }
                        if (first.Of >= 0)
                        {
                            seen.Add(first.Of);
                        }
                    }
                }
                return seen;
            }

            // A place of a wall's edge past all of some walls, if there is one: the flat ones cut the edge's straight pieces exactly
            static Point3D? Inner(Wall edge, List<Wall> round)
            {
                for (int k = 1; k < edge.Line.Length; k++)
                {
                    (Point3D a, Point3D b) = (edge.Line[k - 1], edge.Line[k]);
                    (double low, double high) = (0, 1);
                    foreach (Wall w in round.Where(static w => w.Old is PlaneSurface))
                    {
                        (double at, double to) = (w.Before(a) - 4 * off, w.Before(b) - 4 * off);
                        (low, high) = at <= 0 && to <= 0 ? (1, 0) : at < 0 ? (Math.Max(low, at / (at - to)), high) : to < 0 ? (low, Math.Min(high, at / (at - to))) : (low, high);
                    }
                    if (high - low > 1e-9)
                    {
                        foreach (double part in new[] { 0.5, 0.02, 0.25, 0.75, 0.98 })
                        {
                            Point3D q = a + new Vector3D(a, b) * (low + (high - low) * part);
                            if (round.TrueForAll(w => w.Before(q) > (w.Old is PlaneSurface ? 0 : 4 * off)))
                            {
                                return q;
                            }
                        }
                    }
                }
                return null;
            }

            static Wall[][] Once(List<Wall[]> all) => [.. all.DistinctBy(static r => string.Join(',', r.Select(static w => System.Runtime.CompilerServices.RuntimeHelpers.GetHashCode(w)).Order()))];
            Wall[][] empty = Once(hollows), untold = Once(unknown);
            // (openings that lie over each other in the old side: past the line of one's wall there is another wall of it)
            over = strict ? [] : [.. empty.Where(h => h.Any(w => h.Any(v => !ReferenceEquals(v, w) && v.Line.Any(p => w.Before(p) < -4 * off)))).SelectMany(static h => h).Distinct()];
            // The walls' planes, each once, with their edges, and the heights
            var planes = new List<(Vector3D Normal, double At, List<Point3D[]> Edges)>();
            foreach (Wall w in walls.Where(static w => w.Now is PlaneSurface))
            {
                (Vector3D n, double d) = PlaneOf(w.Now);
                int same = planes.FindIndex(q => Math.Abs(q.Normal.Dot(n)) > 1 - 1e-14 && Math.Abs(q.At - d * Math.Sign(q.Normal.Dot(n))) < off);
                if (same < 0)
                {
                    same = planes.Count;
                    planes.Add((n, d, []));
                }
                planes[same].Edges.Add(w.Line);
            }
            // (beside a great many walls only where the two can come: their crossing no further from an edge of each than three times the layer is deep there)
            bool many = planes.Count > 24;
            bool Comes(Point3D p, List<Point3D[]> edges)
            {
                double least = 3 * (Math.Abs(above(p)) + Math.Abs(below(p))) + 1e-2;
                return edges.Exists(e =>
                {
                    var way = new Vector3D(e[0], e[^1]);
                    double t = way.Magnitude > 0 ? Math.Clamp(new Vector3D(e[0], p).Dot(way) / way.Dot(way), 0, 1) : 0;
                    return (e[0] + way * t).DistanceTo(p) < least;
                });
            }
            (Vector3D fromNormal, double fromAt) = PlaneOf(from);
            (Vector3D toNormal, double toAt) = PlaneOf(to);
            (double fromSign, double toSign) = (above(Point3D.Origin + fromNormal * (fromAt + 1)) > above(Point3D.Origin + fromNormal * fromAt) ? 1 : -1, below(Point3D.Origin + toNormal * (toAt + 1)) > below(Point3D.Origin + toNormal * toAt) ? 1 : -1);
            // (where no third wall comes across a corner on its way through the layer, the pieces round it are the same all the way: asked at the new surface
            // only, and of a great many such corners a hundred)
            var plain = new List<(int I, int J)>();
            var others = new List<(int I, int J)>();
            for (int i = 0; i < planes.Count; i++)
            {
                Cancellation.ThrowIfRequested();
                for (int j = i + 1; j < planes.Count; j++)
                {
                    if (Corner(i, j, 0) is { } low && Corner(i, j, 1) is { } high)
                    {
                        (planes.Where((_, k) => k != i && k != j).Any(c => Across(c.Normal, c.At, low) * Across(c.Normal, c.At, high) <= 0) ? others : plain).Add((i, j));
                    }
                    else
                    {
                        others.Add((i, j));
                    }
                }
            }
            // (and where a round wall that rises from a straight edge crosses another: a slot that bends came down into the straight one beside it in the layer and
            // ended there, where it should have come out on that one's other side, 166.6 of 26,029 too much, valid and with nothing said, review 7)
            Wall[] arcs = [.. walls.Where(static w => w.Rising is not null)];
            // (at four levels, and at one between each two at which an arc meets another wall or turns back: the piece past a narrow slot may lie between two of the four)
            var levels = new SortedSet<double> { 0, 1, 0.75, 0.5, 0.25 };
            foreach (Wall arc in arcs)
            {
                // (a wall that bulges into its hollow and turns back before the new side: carried on, it may come round again as well as end there)
                if (arc.Rising!.Bulges && arc.Line.Prepend(arc.Line[0] + new Vector3D(arc.Line[0], arc.Line[^1]) / 2).Select(arc.Rising.Top).SelectMany(static t => new[] { t.Low, t.High })
                                                         .Where(p => above(p) > 2 * off && below(p) > 2 * off).Select(static p => (Point3D?)p).FirstOrDefault() is { } top)
                {
                    return $"the round wall of a slot beside the moved faces turns back before where they go, by {LocalFrame.Said(top, "G6")}";
                }
                // (nor is a result of this class's own given where it comes into another opening: what is left of either past there isn't certain)
                if (Enumerable.Range(0, 9).Select(k => arc.Line[0] + new Vector3D(arc.Line[0], arc.Line[^1]) * (0.02 + 0.12 * k)).SelectMany(p => arc.Rising!.Line(new Vector3D(arc.Rising.Centre, p).Dot(arc.Rising.Axis)))
                                        .Where(p => above(p) > 2 * off && below(p) > 2 * off && empty.Any(h => !h.Contains(arc) && h.All(w => w.Beyond(p) > 2 * off))).Select(static p => (Point3D?)p).FirstOrDefault() is { } into)
                {
                    return $"the round wall of a slot beside the moved faces comes into another opening on the way, by {LocalFrame.Said(into, "G6")}";
                }
                var met = new SortedSet<double>();
                Point3D[] line = [.. arc.Rising!.Line(new Vector3D(arc.Rising.Centre, all.Center).Dot(arc.Rising.Axis)).Where(p => above(p) > 0 && below(p) > 0)];
                foreach (Point3D p in line.Where((_, k) => k == 0 || k == line.Length - 1 || walls.Exists(w => !ReferenceEquals(w, arc) && w.Beyond(line[k - 1]) * w.Beyond(line[k]) <= 0)))
                {
                    met.Add(above(p) / (above(p) + below(p)));
                }
                levels.UnionWith(met.Zip(met.Skip(1), static (a, b) => (a + b) / 2).Take(20));
            }
            levels.Remove(0);
            foreach (double part in arcs.Length > 0 ? levels.Reverse() : [])
            {
                (Vector3D normal, double height) = Level(part);
                (normal, height) = (normal / normal.Magnitude, height / normal.Magnitude);
                foreach (Wall arc in arcs)
                {
                    Cancellation.ThrowIfRequested();
                    Arc own = arc.Rising!;
                    double middle = new Vector3D(own.Centre, all.Center).Dot(own.Axis);
                    // (along the arc's line in the level, from one end of the part to the other)
                    const int steps = 32;
                    Point3D[][] run = [.. Enumerable.Range(0, steps + 1).Select(k => own.At(middle + (reach + 1) * (2.0 * k / steps - 1), normal, height).ToArray())];
                    foreach (Wall other in walls.Where(w => !ReferenceEquals(w, arc) && (w.Now is PlaneSurface || w.Rising is not null)))
                    {
                        Point3D[] before = [];
                        foreach (Point3D[] here in run)
                        {
                            foreach ((Point3D a, Point3D b) in here.Length == before.Length ? before.Zip(here) : [])
                            {
                                (double first, double last) = (other.Beyond(a), other.Beyond(b));
                                if (!(first * last <= 0) || first == last || Math.Abs(first) > 1e5 || Math.Abs(last) > 1e5)
                                {
                                    continue;
                                }
                                Point3D corner = a + new Vector3D(a, b) * (first / (first - last));
                                Vector3D way = new Vector3D(a, b).Normalized(), side = normal.Cross(way);
                                double steep = Math.Abs(other.Beyond(corner + way * 1e-3) - other.Beyond(corner - way * 1e-3)) / 2e-3, drift = (other.Beyond(corner + side * 1e-3) - other.Beyond(corner - side * 1e-3)) / 2e-3;
                                if (steep < 0.02)
                                {
                                    continue;
                                }
                                // (beside the two lines: along the other wall's own, and along the arc's)
                                Vector3D its = (side - way * (drift / steep * Math.Sign(last - first))).Normalized();
                                for (int n = 0; n < 4; n++)
                                {
                                    Point3D q = corner + way * ((n & 1) == 0 ? by * Math.Max(1, 1 / steep) : -by * Math.Max(1, 1 / steep)) + its * ((n & 2) == 0 ? by : -by);
                                    if (q.DistanceTo(all.Center) < reach + 1 && Wrong(q, empty, untold) is { } why)
                                    {
                                        return why;
                                    }
                                }
                            }
                            before = here;
                        }
                    }
                }
            }

            static double Across(Vector3D normal, double at, Point3D p) => new Vector3D(Point3D.Origin, p).Dot(normal) - at;
            int each = Math.Max(1, plain.Count / 100);
            foreach (double part in new[] { 1, 0.75, 0.5, 0.25 })
            {
                foreach ((int i, int j) in part == 1 ? others.Concat(plain.Where((_, k) => k % each == 0)) : others)
                {
                    if (Corner(i, j, part) is not { } corner || !(corner.DistanceTo(all.Center) < reach + 1) || many && !(Comes(corner, planes[i].Edges) && Comes(corner, planes[j].Edges)))
                    {
                        continue;
                    }
                    Vector3D normal = Level(part).Normal, alongA = normal.Cross(planes[i].Normal).Normalized(), alongB = normal.Cross(planes[j].Normal).Normalized();
                    double far = by / Math.Max(alongA.Cross(alongB).Magnitude, 0.05);
                    for (int k = 0; k < 4; k++)
                    {
                        if (Wrong(corner + alongA * ((k & 1) == 0 ? far : -far) + alongB * ((k & 2) == 0 ? far : -far), empty, untold) is { } why)
                        {
                            return why;
                        }
                    }
                }
            }
            // (two walls that meet in a line level with the faces, at one height all along: asked there, as the four heights may miss a piece between two of them. A groove
            // that leans across another and closes just past it left its tip filled there, 0.82 of 19207.9 too much, valid and with nothing said)
            foreach ((int i, int j) in others.Where(o => Corner(o.I, o.J, 0) is null && Corner(o.I, o.J, 1) is null))
            {
                Cancellation.ThrowIfRequested();
                (Vector3D a, Vector3D b) = (planes[i].Normal, planes[j].Normal);
                Vector3D along = a.Cross(b);
                double square = along.Dot(along);
                if (square < 1e-6)
                {
                    continue;
                }
                Point3D origin = Point3D.Origin + (b.Cross(along) * planes[i].At + along.Cross(a) * planes[j].At) * (1 / square);
                double[] marks = [.. planes[i].Edges.Concat(planes[j].Edges).SelectMany(static e => new[] { e[0], e[^1] }).Select(p => new Vector3D(origin, p).Dot(along) / square).Order()];
                double far = by / Math.Max(Math.Sqrt(square), 0.05);
                Vector3D alongA = along.Cross(a).Normalized() * far, alongB = along.Cross(b).Normalized() * far;
                foreach (double at in marks.Zip(marks.Skip(1), static (low, high) => (At: (low + high) / 2, Wide: high - low)).OrderByDescending(static m => m.Wide).Take(4).Select(static m => m.At))
                {
                    Point3D corner = origin + along * at;
                    if (!(corner.DistanceTo(all.Center) < reach + 1) || above(corner) <= 0 || below(corner) <= 0 || many && !(Comes(corner, planes[i].Edges) && Comes(corner, planes[j].Edges)))
                    {
                        continue;
                    }
                    for (int k = 0; k < 4; k++)
                    {
                        if (Wrong(corner + ((k & 1) == 0 ? alongA : -alongA) + ((k & 2) == 0 ? alongB : -alongB), empty, untold) is { } why)
                        {
                            return why;
                        }
                    }
                }
            }
            return null;

            // Where a place is that part of the way from the one surface to the other: a plane; last just under the new one
            (Vector3D Normal, double At) Level(double part) =>
                (fromNormal * (fromSign * (1 - part)) - toNormal * (toSign * part), fromAt * fromSign * (1 - part) - toAt * toSign * part - (part == 1 ? by : 0));

            Point3D? Corner(int i, int j, double part)
            {
                (Vector3D normal, double height) = Level(part);
                (Vector3D a, Vector3D b) = (planes[i].Normal, planes[j].Normal);
                double volume = normal.Dot(a.Cross(b));
                return Math.Abs(volume) < 1e-6 ? null : Point3D.Origin + (a.Cross(b) * height + b.Cross(normal) * planes[i].At + normal.Cross(a) * planes[j].At) * (1 / volume);
            }

            // The same in a half plane through an axis the picked faces or the walls beside them are turned about, at a few angles: the old surface, the new
            // one and each wall is a line there, the picked faces what lies between places of the old one, and what lies past each of those a hollow, up to the
            // next. A bar with two ring grooves that cross in the layer, its side moved out past where they do, lost a loose ring, 30.4 of 5585.8, valid and
            // with nothing said (review 7)
            string? Turned()
            {
                var axes = new List<(Point3D Origin, Vector3D Along)>();
                if (from is not PlaneSurface)
                {
                    axes.Add((((ElementarySurface)from).Origin, Along(from)));
                }
                else
                {
                    // (a round wall that runs straight never comes to another: a cone does)
                    foreach (ConicalSurface round in walls.Select(static w => w.Old).OfType<ConicalSurface>())
                    {
                        Vector3D axis = Along(round);
                        if (axis.Cross(Along(from)).Magnitude < 1e-9 && axes.Count < 4 && !axes.Exists(a => new Vector3D(a.Origin, round.Origin).Cross(axis).Magnitude < off))
                        {
                            axes.Add((round.Origin, axis));
                        }
                    }
                }
                int asked = 0;
                foreach ((Point3D origin, Vector3D axis) in axes)
                {
                    Vector3D x = axis.Cross(Math.Abs(axis.X) < 0.7 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Normalized(), y = axis.Cross(x);
                    bool Ring(Surface s) => s is ElementarySurface own && Along(own).Cross(axis).Magnitude < 1e-9 && (own is PlaneSurface || new Vector3D(origin, own.Origin).Cross(axis).Magnitude < off);
                    double Angle(Point3D p) => new Vector3D(origin, p) is var d ? Math.Atan2(d.Dot(y), d.Dot(x)) : 0;
                    // (between the angles at which a wall that isn't turned about the axis, or the end of one that is, lies)
                    double[] marks = [.. walls.SelectMany(w => Ring(w.Old) ? w.Line[0].DistanceTo(w.Line[^1]) < off ? [] : new[] { w.Line[0], w.Line[^1] } : w.Line).Select(Angle).Order()];
                    double[] turns = marks.Length == 0 ? [0.3]
                        : [.. marks.Select((a, i) => (At: a, Wide: (i + 1 < marks.Length ? marks[i + 1] : marks[0] + 2 * Math.PI) - a)).OrderByDescending(static g => g.Wide).Take(6).Where(static g => g.Wide > 1e-4).Select(static g => g.At + 0.47 * g.Wide)];
                    foreach (double turn in turns)
                    {
                        Cancellation.ThrowIfRequested();
                        if (At(turn) is { } why)
                        {
                            return why;
                        }
                    }

                    string? At(double turn)
                    {
                        Vector3D away = x * Math.Cos(turn) + y * Math.Sin(turn), across = axis.Cross(away);
                        double Across(Point3D p) => new Vector3D(origin, p).Dot(across);
                        // (where the edges cross the half plane, along the old surface)
                        var met = new List<(double At, Wall Wall, bool Up, Point3D Place)>();
                        foreach (Wall w in walls)
                        {
                            for (int k = 1; k < w.Line.Length; k++)
                            {
                                if (Across(w.Line[k - 1]) * Across(w.Line[k]) >= 0)
                                {
                                    continue;
                                }
                                double first = w.Curve.FirstParameter(), all = w.Curve.LastParameter() - first, low = first + all * (k - 1) / (w.Line.Length - 1), high = first + all * k / (w.Line.Length - 1);
                                for (int step = 0; step < 40; step++)
                                {
                                    double middle = (low + high) / 2;
                                    (low, high) = Across(w.Curve.Value(middle)) * Across(w.Curve.Value(low)) > 0 ? (middle, high) : (low, middle);
                                }
                                Point3D p = w.Curve.Value(low);
                                if (new Vector3D(origin, p).Dot(away) <= 0)
                                {
                                    continue;
                                }
                                Vector3D step1 = from is PlaneSurface ? away : axis;
                                double rise = w.Before(p + step1 * 1e-4) - w.Before(p - step1 * 1e-4);
                                if (rise == 0)
                                {
                                    return null;
                                }
                                met.Add((new Vector3D(origin, p).Dot(step1), w, rise > 0, p));
                            }
                        }
                        // (nor anything where the picked faces aren't met at all)
                        if (met.Count == 0)
                        {
                            return null;
                        }
                        met.Sort(static (a, b) => a.At.CompareTo(b.At));
                        var hollow = new List<Wall[]>();
                        var other = new List<Wall[]>();
                        var mouths = new List<(Wall[] Walls, Point3D[] Edges)>();
                        for (int i = 0; i < met.Count; i++)
                        {
                            Wall[] gap = met[i].Up && i + 1 < met.Count ? [met[i].Wall, met[i + 1].Wall] : [met[i].Wall];
                            // (nor a hollow that isn't all between the two walls it ends at: a groove that opens into a hole across it)
                            if (met[i].Up && i + 1 < met.Count && (met[i + 1].Up || met[i].Wall.Before(met[i + 1].Place) < -off || met[i + 1].Wall.Before(met[i].Place) < -off) || !met[i].Up && i > 0 && !met[i - 1].Up)
                            {
                                return null;
                            }
                            if (met[i].Up || i == 0)
                            {
                                (gap.All(w => w.Ahead * sign < 0) ? hollow : other).Add(gap);
                                mouths.Add((gap, gap.Length == 2 ? [met[i].Place, met[i + 1].Place] : [met[i].Place]));
                            }
                        }
                        // (whether a place in front of an opening's walls lies past another wall of the same opening, one that isn't met here: it's beside the hollow and not in
                        // it. The nearest edge may be another opening's, or the part's end: a shaft with one five-sided pocket, its side drafted or moved out, was refused as
                        // filling the pocket by a place outside it, right in 0.13.1. Told only of an opening whose edges go once round it, each in front of all the
                        // others: what such a hollow is lies in front of every one of its walls. A pocket that opens into a groove isn't one: let through, its side moved
                        // out cut 2.17 of 30654 out of the shaft beyond the groove, valid and with nothing said. Nor told where another opening may hold the place)
                        bool Leaves(Point3D q) => mouths.Where(m => m.Walls.All(w => w.Beyond(q) > -2 * off)).ToArray() is { Length: > 0 } before
                            && Array.Exists(before, m => walls.Exists(w => !met.Exists(t => ReferenceEquals(t.Wall, w)) && Array.Exists(m.Edges, e => w.Before(e) * w.Beyond(q) <= 0)))
                            && Array.TrueForAll(before, m => Whole(m.Walls) is { } its && its.Exists(w => w.Beyond(q) < -2 * off));
                        // (the walls of an opening, where its edges go once round it and each lies in front of all the others)
                        List<Wall>? Whole(Wall[] gap)
                        {
                            var its = new List<Wall> { gap[0] };
                            for (int i = 0; i < its.Count; i++)
                            {
                                its.AddRange(walls.Where(w => !its.Contains(w) && new[] { its[i].Line[0], its[i].Line[^1] }.Any(p => p.DistanceTo(w.Line[0]) < off || p.DistanceTo(w.Line[^1]) < off)).ToArray());
                            }
                            return gap.All(its.Contains) && its.TrueForAll(w => its.TrueForAll(o => ReferenceEquals(o, w) || Array.TrueForAll(w.Line, p => o.Before(p) > -2 * off))) ? its : null;
                        }
                        // (each surface as a line, a r + b z = c)
                        (double A, double B, double C)? Line(Surface s) => s is PlaneSurface plane ? Along(plane) is var n ? (n.Dot(away), n.Dot(axis), new Vector3D(origin, plane.Origin).Dot(n)) : null
                            : !Ring(s) ? null
                            : s is CylindricalSurface cylinder ? (1, 0, cylinder.Radius)
                            : s is ConicalSurface cone && Math.Tan(cone.SemiAngle.Radians) * Math.Sign(Along(cone).Dot(axis)) is var tan ? (1, -tan, cone.ReferenceRadius - tan * new Vector3D(origin, cone.Origin).Dot(axis)) : null;
                        (double A, double B, double C)[] lines = [.. met.Select(static m => m.Wall.Now).Distinct().Prepend(to).Prepend(from).Select(Line).Where(static l => l is { } v && Math.Abs(v.A) + Math.Abs(v.B) > 1e-9).Select(static l => l!.Value)];
                        for (int i = 0; i < lines.Length; i++)
                        {
                            for (int j = i + 1; j < lines.Length; j++)
                            {
                                (double A, double B, double C) a = lines[i], b = lines[j];
                                double turned = a.A * b.B - a.B * b.A, la = Math.Sqrt(a.A * a.A + a.B * a.B), lb = Math.Sqrt(b.A * b.A + b.B * b.B);
                                if (Math.Abs(turned) < 1e-6 * la * lb)
                                {
                                    continue;
                                }
                                (double r, double z) = ((a.C * b.B - a.B * b.C) / turned, (a.A * b.C - a.C * b.A) / turned);
                                if (++asked > 2000)
                                {
                                    return null;
                                }
                                double far = by / Math.Max(Math.Abs(turned) / (la * lb), 0.05);
                                for (int k = 0; k < 4; k++)
                                {
                                    (double s, double t) = ((k & 1) == 0 ? far / la : -far / la, (k & 2) == 0 ? far / lb : -far / lb);
                                    (double rr, double zz) = (r - s * a.B - t * b.B, z + s * a.A + t * b.A);
                                    Point3D q = origin + away * rr + axis * zz;
                                    // (not where a wall that isn't met here is passed on the way, from the old surface or from the nearest edge: the side of a pocket whose floor
                                    // breaks a bore, or of a slot whose end leans)
                                    if (rr > far && q.DistanceTo(all.Center) < reach + 1 && Foot(from, q) is { } foot && met.MinBy(m => m.Place.DistanceTo(q)).Place is var edge
                                        && !walls.Exists(w => !met.Exists(m => ReferenceEquals(m.Wall, w)) && (w.Before(foot) * w.Beyond(q) <= 0 || w.Before(edge) * w.Beyond(q) <= 0))
                                        && Wrong(q, hollow, other) is { } why && !Leaves(q))
                                    {
                                        return why;
                                    }
                                }
                            }
                        }
                        return null;
                    }
                }
                return null;
            }

            // The same of a round face in planes across its axis, at a few heights: the old surface and the new one are circles there. Two keyways along a bar,
            // one leaning back over the other: the side moved out past where they cross lost the bar beyond, 75.8 of 10334 (review 7)
            string? Crossed()
            {
                if (from is not (CylindricalSurface or ConicalSurface) || to is not (CylindricalSurface or ConicalSurface) || walls.Count < 2)
                {
                    return null;
                }
                Point3D origin = ((ElementarySurface)from).Origin;
                Vector3D axis = Along(from), x = axis.Cross(Math.Abs(axis.X) < 0.7 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0)).Normalized(), y = axis.Cross(x);
                double Up(Point3D p) => new Vector3D(origin, p).Dot(axis);
                Point3D On(double angle, double r, double z) => origin + axis * z + (x * Math.Cos(angle) + y * Math.Sin(angle)) * r;
                double Radius(Surface s, double z) => s is CylindricalSurface c ? c.Radius : s is ConicalSurface k ? k.ReferenceRadius + Math.Tan(k.SemiAngle.Radians) * new Vector3D(k.Origin, origin + axis * z).Dot(Along(k)) : 0;
                double[] marks = [.. walls.SelectMany(static w => w.Line).Select(Up).Order()];
                int asked = 0;
                // (of a drafted side also just short of the end of each stretch where it has gone furthest: two keyways that lean may cross there only, and cut a piece
                // loose that comes to a point half way along: 18.7 of 7303.99 left out, valid and with nothing said, review 7)
                double Gone(double z) => Math.Abs(Radius(to, z) - Radius(from, z));
                (double At, double Wide)[] stretches = [.. marks.Zip(marks.Skip(1), static (a, b) => (At: a, Wide: b - a)).OrderByDescending(static g => g.Wide).Take(6).Where(static g => g.Wide > 1e-3)];
                foreach (double z in stretches.Where(g => Math.Abs(Gone(g.At) - Gone(g.At + g.Wide)) > off).Select(g => g.At + g.Wide * (Gone(g.At) > Gone(g.At + g.Wide) ? 0.003 : 0.997))
                                              .Concat(stretches.Select(static g => g.At + 0.47 * g.Wide)).ToArray())
                {
                    Cancellation.ThrowIfRequested();
                    if (Radius(to, z) is > 0 and var goal && Radius(from, z) is > 0 and var was && At(z, was, goal) is { } why)
                    {
                        return why;
                    }
                }
                return null;

                string? At(double z, double was, double goal)
                {
                    // (where the edges cross the plane, round the old surface)
                    var met = new List<(double At, Wall Wall, bool Up, Point3D Place)>();
                    foreach (Wall w in walls)
                    {
                        for (int k = 1; k < w.Line.Length; k++)
                        {
                            if ((Up(w.Line[k - 1]) - z) * (Up(w.Line[k]) - z) >= 0)
                            {
                                continue;
                            }
                            double first = w.Curve.FirstParameter(), all = w.Curve.LastParameter() - first, low = first + all * (k - 1) / (w.Line.Length - 1), high = first + all * k / (w.Line.Length - 1);
                            for (int step = 0; step < 40; step++)
                            {
                                double middle = (low + high) / 2;
                                (low, high) = (Up(w.Curve.Value(middle)) - z) * (Up(w.Curve.Value(low)) - z) > 0 ? (middle, high) : (low, middle);
                            }
                            Point3D p = w.Curve.Value(low);
                            double at = new Vector3D(origin, p) is var d ? Math.Atan2(d.Dot(y), d.Dot(x)) : 0, rise = w.Before(On(at + 1e-5, was, z)) - w.Before(On(at - 1e-5, was, z));
                            if (rise == 0)
                            {
                                return null;
                            }
                            met.Add((at, w, rise > 0, p));
                        }
                    }
                    // (what another way made stands where one of them is round: carried on, a hole or a bent slot comes out of the bar again further round, where
                    // there is none: a boss with one leaning hole, its side drafted, was refused, right in 0.13.1)
                    if (met.Count < 2 || met.Count % 2 != 0 || !strict && met.Exists(static m => m.Wall.Now is not PlaneSurface))
                    {
                        return null;
                    }
                    met.Sort(static (a, b) => a.At.CompareTo(b.At));
                    // Along a flat wall from the old surface towards the new one
                    Vector3D? Way(Wall w, Point3D place) => w.Now is PlaneSurface && axis.Cross(Along(w.Now)) is { Magnitude: > 1e-6 } along
                        ? along.Normalized() * (along.Dot(new Vector3D(origin + axis * z, place)) * (goal - was) < 0 ? -1 : 1) : null;
                    var hollow = new List<(Wall[] Walls, Func<Point3D, bool> Ahead)>();
                    var other = new List<(Wall[] Walls, Func<Point3D, bool> Ahead)>();
                    var ends = new List<(Wall[] Walls, Point3D[] Places)>();
                    for (int i = 0; i < met.Count; i++)
                    {
                        (double At, Wall Wall, bool Up, Point3D Place) one = met[i], next = met[(i + 1) % met.Count];
                        if (one.Up == next.Up)
                        {
                            return null;
                        }
                        if (!one.Up)
                        {
                            continue;
                        }
                        double wide = next.At - one.At + (i + 1 < met.Count ? 0 : 2 * Math.PI);
                        bool sole = one.Wall.Now is PlaneSurface && next.Wall.Now is PlaneSurface && SameSurface(one.Wall.Now, next.Wall.Now) || ReferenceEquals(one.Wall, next.Wall);
                        if (!sole && (wide > Math.PI || one.Wall.Before(next.Place) < -off || next.Wall.Before(one.Place) < -off))
                        {
                            return null;
                        }
                        // (the planes of a slot's two walls hold places behind its mouth as well, on the far side of the bar: only what lies ahead of it is in it)
                        Wall[] gap = sole ? [one.Wall] : [one.Wall, next.Wall];
                        Vector3D mouth = new(origin + axis * z, On(one.At + wide / 2, 1, z));
                        // (a floor or ceiling, which lies more across the axis than along it, says nothing of that: along it the plane runs sideways out of the opening)
                        bool Level(Wall w) => w.Now is PlaneSurface && Math.Abs(axis.Dot(Along(w.Now))) > 0.7;
                        Vector3D? a = Level(one.Wall) ? null : Way(one.Wall, one.Place), b = Level(next.Wall) ? null : Way(next.Wall, next.Place);
                        // (what lies ahead along a floor alone isn't told: a pocket's end that leans by more than half a right angle is level by this and goes on there)
                        if (!sole && (Level(one.Wall) || Level(next.Wall)))
                        {
                            (Vector3D? c, Vector3D? d) = (Way(one.Wall, one.Place), Way(next.Wall, next.Place));
                            Func<Point3D, bool> told = Ahead(a, b, one.Place, next.Place, mouth), level = Ahead(c, d, one.Place, next.Place, mouth);
                            other.Add((gap, p => level(p) && !told(p)));
                        }
                        ends.Add((gap, [one.Place, next.Place]));
                        (gap.All(w => w.Ahead * sign < 0) ? hollow : other).Add((gap, sole && (one.Wall.Now is PlaneSurface || Along(one.Wall.Now).Cross(axis).Magnitude < 0.5) ? static _ => true
                            : Ahead(a, b, one.Place, next.Place, mouth)));
                    }
                    // Whether a place lies ahead of a mouth, along one of its walls
                    Func<Point3D, bool> Ahead(Vector3D? a, Vector3D? b, Point3D one, Point3D next, Vector3D mouth) => p => a is null && b is null ? new Vector3D(origin + axis * z, p).Dot(mouth) > 0
                        : a is { } along && Within(new Vector3D(one, p).Dot(along), one, along) || b is { } beside && Within(new Vector3D(next, p).Dot(beside), next, beside);
                    // (the floor of a pocket that leans along the axis crosses the plane between its two sides: one opening, met as two, each of them ended by the other's walls
                    // too. A place just past the one side was taken to be in the other's part, and six of 219 ordinary parts right in 0.13.1 were refused, review 9)
                    var joined = new List<(Wall[] Walls, Func<Point3D, bool> Ahead)>();
                    for (int i = 0; i < hollow.Count; i++)
                    {
                        (Wall[] its, Func<Point3D, bool> ahead) = hollow[i];
                        Point3D[] places = ends.First(e => ReferenceEquals(e.Walls, its)).Places;
                        Wall[] more = [.. ends.Where(e => !ReferenceEquals(e.Walls, its) && e.Walls.Any(its.Contains)
                                                          && e.Walls.Concat(its).All(w => places.Concat(e.Places).All(p => w.Before(p) > -off))).SelectMany(static e => e.Walls).Except(its).Distinct()];
                        joined.Add(([.. its, .. more], ahead));
                    }
                    hollow = joined;
                    bool Within(double t, Point3D place, Vector3D along) => t > 0 && (goal > was || t < Far(place, along) + 40 * off);
                    // (to the new circle; in a bore a wall that passes it by, to the bore's far side)
                    double Far(Point3D place, Vector3D along)
                    {
                        Vector3D outwards = new(origin + axis * z, place);
                        double half = outwards.Dot(along), root = goal * goal - outwards.Dot(outwards) + half * half;
                        return goal > was ? Math.Sqrt(Math.Max(0, root)) - half : root > 0 ? -half - Math.Sqrt(root) : -2 * half;
                    }
                    // (along the new surface, and along each flat wall from the old surface to the new one, where another wall is crossed)
                    const int parts = 48;
                    double just = goal - Math.Sign(goal - was) * by;
                    var lines = new List<(Func<double, Point3D> At, double High, Wall? Of)> { (a => On(a, just, z), 2 * Math.PI, null) };
                    foreach ((_, Wall w, _, Point3D place) in met.Where(static m => m.Wall.Now is PlaneSurface))
                    {
                        if (Way(w, place) is not { } along)
                        {
                            continue;
                        }
                        // (a wall that is drafted too, put back on where it goes)
                        Vector3D n = Along(w.Now), side = n - axis * n.Dot(axis);
                        Point3D start = place - side * (new Vector3D(((PlaneSurface)w.Now).Origin, place).Dot(n) / side.Dot(side));
                        lines.Add((t => start + along * t, Far(place, along), w));
                    }
                    foreach ((Func<double, Point3D> line, double high, Wall? of) in lines)
                    {
                        foreach (Wall w in met.Select(static m => m.Wall).Distinct().Where(w => !ReferenceEquals(w, of)))
                        {
                            double last = w.Beyond(line(0));
                            for (int k = 1; k <= parts; k++)
                            {
                                double now = w.Beyond(line(high * k / parts));
                                if (last * now < 0)
                                {
                                    double a = high * (k - 1) / parts, b = high * k / parts;
                                    for (int step = 0; step < 40; step++)
                                    {
                                        double middle = (a + b) / 2;
                                        (a, b) = w.Beyond(line(middle)) * last > 0 ? (middle, b) : (a, middle);
                                    }
                                    Point3D corner = line(a);
                                    Vector3D along = new Vector3D(corner, line(a + high * 1e-4)).Normalized(), aside = axis.Cross(along);
                                    for (int q = 0; q < 4; q++)
                                    {
                                        Point3D p = corner + along * ((q & 1) == 0 ? by : -by) + aside * ((q & 2) == 0 ? by : -by);
                                        if (++asked > 1000)
                                        {
                                            return null;
                                        }
                                        Wall[][] There(List<(Wall[] Walls, Func<Point3D, bool> Ahead)> all) => [.. all.Where(h => h.Ahead(p)).Select(static h => h.Walls)];
                                        if (p.DistanceTo(origin + axis * z) > by && Foot(from, p) is { } foot && met.MinBy(m => m.Place.DistanceTo(p)).Place is var edge
                                            && !walls.Exists(v => !met.Exists(m => ReferenceEquals(m.Wall, v)) && (v.Before(foot) * v.Beyond(p) <= 0 || v.Before(edge) * v.Beyond(p) <= 0))
                                            && Wrong(p, There(hollow), There(other)) is { } why)
                                        {
                                            return why;
                                        }
                                    }
                                }
                                last = now;
                            }
                        }
                    }
                    return null;
                }
            }

            string? Wrong(Point3D q, IReadOnlyList<Wall[]> empty, IReadOnlyList<Wall[]> untold)
            {
                if (above(q) <= 2 * off || below(q) <= 2 * off || untold.Any(u => u.All(w => w.Beyond(q) > -2 * off))
                    || groups.Exists(g => !ReferenceEquals(g.Faces, faces) && Layered(g.From, g.To, q)))
                {
                    return null;
                }
                // (a round wall that has turned back closes a hollow between two such; of a pocket that opens into a hole along the side, only the hole is closed
                // there and the pocket goes on: not told)
                if (empty.Any(h => h.Count(static w => w.Rising is not null) == 1 && h.All(w => w.Beyond(q) > -2 * off || w.Rising is not null && w.Beyond(q) < -1e5) && h.Any(w => w.Beyond(q) < -1e5)))
                {
                    return null;
                }
                // (nor past where a wall that bulges into its hollow has turned back: there nothing bounds it on that side)
                if (empty.Any(h => h.Any(w => w.Beyond(q) > 1e5) && h.All(w => w.Beyond(q) > -2 * off)))
                {
                    return null;
                }
                // (whether a place is no further from a wall's edge than three times the layer is deep)
                bool Reaches(Point3D p, Wall w)
                {
                    double least = 3 * (Math.Abs(above(q)) + Math.Abs(below(q))) + 1e-2;
                    for (int k = 1; k < w.Line.Length; k++)
                    {
                        var way = new Vector3D(w.Line[k - 1], w.Line[k]);
                        double t = way.Magnitude > 0 ? Math.Clamp(new Vector3D(w.Line[k - 1], p).Dot(way) / way.Dot(way), 0, 1) : 0;
                        if ((w.Line[k - 1] + way * t).DistanceTo(p) < least)
                        {
                            return true;
                        }
                    }
                    return false;
                }
                bool hollow = false, near = false;
                foreach (Wall[] h in empty)
                {
                    double least = h.Min(w => w.Beyond(q));
                    hollow |= least > 2 * off;
                    near |= least > -2 * off;
                }
                if (!hollow && near || hollow && !after.Any(a => a.Box.Contains(q)) && !made.BoundsOrThrow(optimal: false).Contains(q))
                {
                    return null;
                }
                Containment now = KeptClassifiers.Decided(made, q, Tolerances.Linear);
                if (now == Containment.On || now == Containment.In != hollow || KeptClassifiers.Decided(solid, q, Tolerances.Linear) != Containment.Out)
                {
                    return null;
                }
                // (nor of what another way made in front of openings that lie over each other in the old side: where the one's wall comes past the other's, either may
                // end the hollow. Pockets with leaning walls, two and three over each other, right in 0.13.1, were refused)
                if (!strict && Foot(from, q) is { } under && (hollow && empty.Any(h => h.All(w => w.Before(under) > 2 * off) && h.Any(w => w.Beyond(q) < -2 * off))
                                                              || over.Length > 0 && (over.Any(w => Reaches(under, w)) || !picked.Any(f => LooseFaces.IsOn(ShapeCasts.Face(f), under, Tolerances.Linear) == true))))
                {
                    return null;
                }
                if (hollow)
                {
                    return $"the moved faces would fill part of a hollow that goes on past them, by {LocalFrame.Said(q, "G6")}";
                }

                // (what is behind something else of the solid isn't the faces' to fill)
                return next.Exists(n => Height(n.Surface, q) * n.Out > 0) || Foot(from, q) is { } foot && (rays ??= new Rays(solid, Containment.Out)).Leaves(q, foot, 0) is { } first && !picked.Contains(first) ? null
                    : $"the moved faces would leave out part of what they add, by {LocalFrame.Said(q, "G6")}";
            }

            static (Vector3D Normal, double At) PlaneOf(Surface plane) => new Vector3D(((PlaneSurface)plane).Axis.Direction) is var n ? (n, new Vector3D(Point3D.Origin, ((PlaneSurface)plane).Origin).Dot(n)) : default;
        }

        // Whether the straight line between two places on a flat face crosses an edge of it, in short straight pieces
        static bool Crosses((double U, double V) a, (double U, double V) b, (double U, double V)[] line)
        {
            for (int i = 1; i < line.Length; i++)
            {
                (double U, double V) c = line[i - 1], d = line[i];
                if (Turn(a, b, c) * Turn(a, b, d) < 0 && Turn(c, d, a) * Turn(c, d, b) < 0)
                {
                    return true;
                }
            }
            return false;

            static double Turn((double U, double V) from, (double U, double V) to, (double U, double V) at) => (to.U - from.U) * (at.V - from.V) - (to.V - from.V) * (at.U - from.U);
        }

        // Away from what was taken, through what is left and out of the result: there the solid ended before too, and nowhere on the way is it the
        // solid straight behind a picked face, which is no more than a ledge on the moved wall (decisions 88302 and 88304)
        bool Hangs(Point3D p, Vector3D away, Surface from, List<Face> faces)
        {
            var line = new ShapeIntersector();
            line.Load(made, Tolerances.Linear);
            line.Perform(new Line3D(p, new Direction3D(away)), 0, 2 * made.BoundsOrThrow(optimal: false).Size.Magnitude);
            for (int i = 1; line.IsDone && i <= line.PntCount; i++)
            {
                Point3D beyond = p + away * (line.WParameter(i) + off);
                if (KeptClassifiers.Decided(made, beyond, Tolerances.Linear) != Containment.In)
                {
                    var rays = new Rays(solid, Containment.In);
                    return KeptClassifiers.Decided(solid, beyond, Tolerances.Linear) != Containment.In
                           && !Enumerable.Range(1, 11).Select(k => p + away * (line.WParameter(i) * k / 12)).Any(q => Foot(from, q) is { } foot && rays.Leaves(q, foot, 2 * off) is { } ending && faces.Any(f => f.IsSame(ending)));
                }
            }
            return false;
        }

        // Places of a face just inside the edges it has with picked faces (a cap's corner inside a rounded corner is too small to be found by a grid)
        IEnumerable<Point3D> Beside(Face face, List<Face> faces)
        {
            if (Tool.Surface(face) is not { } surface)
            {
                yield break;
            }
            foreach (Edge edge in neighbours.Edges(face).Where(e => !e.IsDegenerate && neighbours.Faces(e).Any(f => faces.Any(m => m.IsSame(f)))))
            {
                var curve = new EdgeCurveAdaptor(edge);
                foreach (double part in new[] { 0.5, 0.2, 0.8 })
                {
                    double t = curve.FirstParameter() + (curve.LastParameter() - curve.FirstParameter()) * part;
                    if (Inside(face, surface, curve, t, curve.Value(t), 0.1) is { } inner)
                    {
                        yield return inner;
                    }
                }
            }
        }

        static IEnumerable<Point3D> Spaced(Edge edge) =>
            new EdgeCurveAdaptor(edge) is var curve ? Enumerable.Range(0, 9).Select(k => curve.Value(curve.FirstParameter() + (curve.LastParameter() - curve.FirstParameter()) * k / 8)) : [];

        static bool IsRound(Surface surface) => surface is CylindricalSurface or ConicalSurface;
        static Vector3D Along(Surface surface) => new(((ElementarySurface)surface).Axis.Direction);
    }

    // A wall beside a picked face, at an edge: its surface as it was and as it will be, the side of each that lies past the edge, how far in front
    // of the picked face it is a little way along, and the edge with some places just past it
    private sealed record Wall(EdgeCurveAdaptor Curve, Surface Old, Surface Now, double Was, double Will, double Ahead, Point3D[] Line, Point3D[] Past)
    {
        /// <summary>The wall as an arc that rises from a straight edge in a flat face, where it is one and stays as it is.</summary>
        public Arc? Rising { get; private init; }

        /// <summary>The wall another face makes beside one on the surface <paramref name="from"/>, itself going to <paramref name="onto"/> where it is picked too; null where it can't be read or runs level with the surface.</summary>
        public static Wall? At(Edge edge, Face own, Face other, Surface from, Surface? onto)
        {
            if (Tool.Surface(other) is not { } its || Basis(its) is not (PlaneSurface or CylindricalSurface or ConicalSurface) || SameSurface(Basis(its)!, from) || Tool.Surface(own) is not { } flat)
            {
                return null;
            }
            Surface old = Facing(Basis(its)!, other), now = old;
            if (onto is not null)
            {
                // (a rounded side's cylinder is drafted to a cone)
                if (Basis(onto) is not { } goes || goes.GetType() != old.GetType() && !(IsRoundWall(goes) && IsRoundWall(old)))
                {
                    return null;
                }
                now = Facing(goes, other);
            }
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), last = curve.LastParameter(), middle = (first + last) / 2;
            Point3D at = curve.Value(middle);
            if (Inside(own, flat, curve, middle, at, 0.1) is not { } inner || Inside(other, its, curve, middle, at, 0.1) is not { } along || Math.Abs(Height(from, along)) < 1e-3 * at.DistanceTo(along))
            {
                return null;
            }
            int pieces = curve.GetType() == CurveKind.Line ? 1 : 32;
            Point3D[] line = [.. Enumerable.Range(0, pieces + 1).Select(k => curve.Value(first + (last - first) * k / pieces))];
            double length = line.Zip(line.Skip(1), static (a, b) => a.DistanceTo(b)).Sum(), nudge = pieces == 1 ? Math.Min(1e-3 * length, 1e-4) : 3e-3 * length;
            if (Outward(own, at) is not { } normal)
            {
                return null;
            }
            double way = Math.Sign(new Vector3D(at, inner).Dot(normal.Cross(Tangent(curve, middle)))) * -1;
            double beyond = Math.Sign(Height(old, at + normal.Cross(Tangent(curve, middle)) * (way * 1e-4)) - Height(old, at));
            // (of a flat face only)
            Point3D[] past = from is not PlaneSurface ? [] : [.. new[] { 0.03, 0.25, 0.5, 0.75, 0.97 }.Select(part => first + (last - first) * part).Select(t => curve.Value(t) + normal.Cross(Tangent(curve, t)) * (way * nudge))];
            if (way == 0 || beyond == 0)
            {
                return null;
            }
            double turns = now is PlaneSurface went && old is PlaneSurface was && new Vector3D(was.Axis.Direction).Dot(new Vector3D(went.Axis.Direction)) < 0 ? -beyond : beyond;
            return new Wall(curve, old, now, beyond, turns, Height(from, along), line, past)
            {
                Rising = onto is null && pieces == 1 && from is PlaneSurface plane && old is CylindricalSurface round ? Arc.Of(plane, round, at, past[2]) : null,
            };
        }

        private static bool IsRoundWall(Surface surface) => surface is CylindricalSurface or ConicalSurface;

        public double Before(Point3D p) => Rising?.Past(p) ?? Height(Old, p) * Was;

        public double Beyond(Point3D p) => Rising?.Past(p) ?? Height(Now, p) * Will;
    }

    // A slot's round wall that comes to a flat face along a straight edge, carried on from there. One that bulges into the hollow counts only for the quarter of its
    // circle it is on, up to where it turns back, one place for each height: read all round, the wall of one slot took a bite out of the part's top
    // edge far above it, 7.85 of 22045, valid and with nothing said (review 7). One that closes round the hollow holds it inside its circle
    private sealed record Arc(Point3D Centre, Vector3D Axis, Vector3D Across, Vector3D Up, double Radius, double Branch, double Side)
    {
        public static Arc? Of(PlaneSurface from, CylindricalSurface round, Point3D at, Point3D past)
        {
            (Vector3D axis, Vector3D up) = (new(round.Axis.Direction), new(from.Axis.Direction));
            if (Math.Abs(axis.Dot(up)) > 1e-9)
            {
                return null;
            }
            Vector3D across = up.Cross(axis);
            double branch = Math.Sign(new Vector3D(round.Axis.Origin, at).Dot(across)), side = Math.Sign(new Vector3D(at, past).Dot(across));
            return branch == 0 || side == 0 ? null : new Arc(round.Axis.Origin, axis, across, up, round.Radius, branch, side);
        }

        public bool Bulges => Side == Branch;

        // How far a place of the wall is from the half of its circle that rises from the edge
        public double Off(Point3D p) => new Vector3D(Centre, p) is var d ? Math.Abs(d.Dot(Across) - Branch * Math.Sqrt(Math.Max(0, Radius * Radius - d.Dot(Up) * d.Dot(Up)))) : 0;

        public double Past(Point3D p)
        {
            var d = new Vector3D(Centre, p);
            double high = d.Dot(Up), wide = Radius * Radius - high * high;
            return wide <= 0 ? (Bulges ? 1e6 : -1e6) : Bulges ? (d.Dot(Across) - Branch * Math.Sqrt(wide)) * Side : Math.Sqrt(wide) - Math.Abs(d.Dot(Across));
        }

        // Where the wall turns back, to either side of the flat face, at a place's distance along the axis
        public (Point3D Low, Point3D High) Top(Point3D at) => (On(new Vector3D(Centre, at).Dot(Axis), -Math.PI / 2), On(new Vector3D(Centre, at).Dot(Axis), Math.PI / 2));

        private Point3D On(double along, double angle) => Centre + Axis * along + Across * (Branch * Radius * Math.Cos(angle)) + Up * (Radius * Math.Sin(angle));

        // The wall from end to end at that distance along the axis
        public IEnumerable<Point3D> Line(double along) => Enumerable.Range(0, 193).Select(k => On(along, (k / 192.0 - 0.5) * Math.PI));

        // The place at that distance along the axis where the wall crosses a plane: of the places it does, one for each stretch of the wall that comes to it
        public IEnumerable<Point3D> At(double along, Vector3D normal, double height)
        {
            const int parts = 48;
            double Off(double angle) => new Vector3D(Point3D.Origin, On(along, angle)).Dot(normal) - height;
            for (int k = 0; k < parts; k++)
            {
                (double a, double b) = ((k - parts / 2.0) * Math.PI / parts, (k + 1 - parts / 2.0) * Math.PI / parts);
                double low = Off(a);
                if (low * Off(b) > 0)
                {
                    continue;
                }
                for (int i = 0; i < 40; i++)
                {
                    double middle = (a + b) / 2;
                    (a, b) = Off(middle) * low > 0 ? (middle, b) : (a, middle);
                }
                yield return On(along, (a + b) / 2);
            }
        }
    }

    // An edge of a face that may be made longer: whether a picked face is beside it there; how far a place is on the face's own side of it, where it ends
    // the face; and, on a flat face, where it runs
    private sealed record Bound(EdgeCurveAdaptor Curve, bool Moves, Func<Point3D, double, double>? Side, (double U, double V)[]? Line, Func<Point3D, double>? Across = null)
    {
        public bool Apart { get; init; }

        // Whether the face beside it there falls away behind the face, the solid's own outer edge
        public bool Falls { get; init; }

        // Whether it stands up out of the face there, a hollow's wall at the hollow's end or floor
        public bool Rises { get; init; }
    }

    // The faces the picked ones reach: those beside them, and from each the next over any edge that has a part in the layer
    private static HashSet<Shape> Reach(HashSet<Shape> beside, HashSet<Shape> picked, FilletLimits.Neighbours neighbours, Func<Point3D, bool> within)
    {
        const int parts = 8;
        HashSet<Shape> reached = new(beside, ShapeHasher.Instance);
        var next = new Queue<Shape>(beside);
        while (next.TryDequeue(out Shape face))
        {
            foreach (Edge edge in neighbours.Edges(ShapeCasts.Face(face)).Where(static e => !e.IsDegenerate))
            {
                var curve = new EdgeCurveAdaptor(edge);
                double first = curve.FirstParameter(), last = curve.LastParameter();
                if (!Enumerable.Range(0, parts + 1).Any(i => within(curve.Value(first + (last - first) * Math.Clamp(i / (double)parts, 1e-3, 1 - 1e-3)))))
                {
                    continue;
                }
                foreach (Face other in neighbours.Faces(edge))
                {
                    if (!picked.Contains(other) && reached.Add(other))
                    {
                        next.Enqueue(other);
                    }
                }
            }
        }
        return reached;
    }

    // The places faces are asked at, worked out once for each face however many layers ask: a grid over the face's parameters (which of its places
    // are on the face is told when a layer first wants one), a place inside it for a strip too narrow for the grid, and one just inside the middle
    // of each edge
    private sealed class Spots
    {
        private const int Parts = 7;
        private readonly Dictionary<Shape, Spot> _known = new(ShapeHasher.Instance);

        private sealed class Spot
        {
            public required Point3D[] Grid;
            public required bool?[] On;
            public bool Asked;
            public Point3D? One;
            public (EdgeCurveAdaptor Curve, double Middle, Point3D At)[]? Edges;
            public (bool Asked, Point3D? Inner)[]? Inside;
        }

        private Spot Of(Face face)
        {
            if (!_known.TryGetValue(face, out Spot? spot))
            {
                BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
                Surface surface = Tool.Surface(face)!;
                var grid = new Point3D[Parts * Parts];
                for (int i = 0; i < grid.Length; i++)
                {
                    grid[i] = surface.Value(u0 + (u1 - u0) * (i % Parts + 0.47) / Parts, v0 + (v1 - v0) * (i / Parts + 0.56) / Parts);
                }
                _known.Add(face, spot = new Spot { Grid = grid, On = new bool?[grid.Length] });
            }
            return spot;
        }

        /// <summary>Up to nine points of a face that are wanted, spread over it; or one inside it, where the grid has places that are wanted and none of them on the face.</summary>
        public IEnumerable<Point3D> PointsOf(Face face, Func<Point3D, bool>? wanted = null)
        {
            Spot spot = Of(face);
            int found = 0;
            bool any = wanted is null;
            for (int i = 0; i < spot.Grid.Length && found < 9; i++)
            {
                // (in an order that jumps about)
                int at = i * 17 % spot.Grid.Length;
                Point3D p = spot.Grid[at];
                if (wanted?.Invoke(p) == false)
                {
                    continue;
                }
                any = true;
                if (spot.On[at] ??= LooseFaces.IsOn(face, p, Tolerances.Linear) == true)
                {
                    found++;
                    yield return p;
                }
            }
            if (found == 0 && any)
            {
                if (!spot.Asked)
                {
                    (spot.Asked, spot.One) = (true, PointOf(face));
                }
                if (spot.One is { } one && wanted?.Invoke(one) != false)
                {
                    yield return one;
                }
            }
        }

        /// <summary>
        /// The place of a face that is deepest by a measure, looked for from the best of the grid's places by steps over the face that halve: where only a
        /// thin strip of a face lies in a layer, at its edge, none of the places spread over the face is in it, and this one is (the lowest
        /// part of a hole a plate rises a little way past), and with it places round it on the face, half way, nine tenths and all but the whole of the way out in
        /// sixteen directions to where the face stops being wanted. Nothing where the surface can't be read, no place of the grid is on the
        /// face, or the deepest place isn't wanted.
        /// </summary>
        public IEnumerable<Point3D> Deepest(Face face, Func<Point3D, double> depth, Func<Point3D, bool> wanted)
        {
            Spot spot = Of(face);
            if (Tool.Surface(face) is not { } surface)
            {
                yield break;
            }
            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            (double U, double V, double Depth)? best = null;
            // (from the three deepest of the grid's places that are on the face, since the deepest of all may lie in another lobe)
            foreach (int at in Enumerable.Range(0, spot.Grid.Length).OrderByDescending(i => depth(spot.Grid[i])).Where(i => spot.On[i] ??= LooseFaces.IsOn(face, spot.Grid[i], Tolerances.Linear) == true).Take(3))
            {
                double u = u0 + (u1 - u0) * (at % Parts + 0.47) / Parts, v = v0 + (v1 - v0) * (at / Parts + 0.56) / Parts, now = depth(spot.Grid[at]);
                for (double step = 0.5 / Parts; step > 1e-7;)
                {
                    bool moved = false;
                    foreach ((double du, double dv) in new[] { (step, 0.0), (-step, 0), (0, step), (0, -step) })
                    {
                        double nu = Math.Clamp(u + du * (u1 - u0), u0, u1), nv = Math.Clamp(v + dv * (v1 - v0), v0, v1);
                        Point3D q = surface.Value(nu, nv);
                        if (depth(q) is var d && d > now + 1e-12 && LooseFaces.IsOn(face, q, Tolerances.Linear) == true)
                        {
                            (u, v, now, moved) = (nu, nv, d, true);
                            break;
                        }
                    }
                    if (!moved)
                    {
                        step /= 2;
                    }
                }
                if (best is null || now > best.Value.Depth)
                {
                    best = (u, v, now);
                }
            }
            if (best is not { } found || surface.Value(found.U, found.V) is var deepest && !wanted(deepest))
            {
                yield break;
            }
            yield return surface.Value(found.U, found.V);
            for (int turn = 0; turn < 16; turn++)
            {
                double du = Math.Cos(turn * Math.PI / 8) * (u1 - u0), dv = Math.Sin(turn * Math.PI / 8) * (v1 - v0);
                Point3D At(double t) => surface.Value(Math.Clamp(found.U + t * du, u0, u1), Math.Clamp(found.V + t * dv, v0, v1));
                bool Still(double t) => At(t) is var q && wanted(q) && LooseFaces.IsOn(face, q, Tolerances.Linear) == true;
                double last = 0, beyond = 1e-4;
                while (beyond < 1 && Still(beyond))
                {
                    (last, beyond) = (beyond, beyond * 2);
                }
                beyond = Math.Min(beyond, 1);
                for (int halving = 0; halving < 8; halving++)
                {
                    double middle = (last + beyond) / 2;
                    (last, beyond) = Still(middle) ? (middle, beyond) : (last, middle);
                }
                if (last > 0)
                {
                    yield return At(0.5 * last);
                    yield return At(0.9 * last);
                    yield return At(0.98 * last);
                }
            }
        }

        /// <summary>Places in a face that are wanted: spread over it, and beside the middle of each of its edges.</summary>
        public IEnumerable<Point3D> Places(Face face, Func<Point3D, bool> wanted)
        {
            foreach (Point3D p in PointsOf(face, wanted))
            {
                yield return p;
            }
            Spot spot = Of(face);
            if (Tool.Surface(face) is not { } surface)
            {
                yield break;
            }
            if (spot.Edges is null)
            {
                spot.Edges = [.. face.AllEdges().Where(static e => !e.IsDegenerate).Select(static e =>
                {
                    var curve = new EdgeCurveAdaptor(e);
                    double middle = (curve.FirstParameter() + curve.LastParameter()) / 2;
                    return (curve, middle, curve.Value(middle));
                })];
                spot.Inside = new (bool, Point3D?)[spot.Edges.Length];
            }
            for (int i = 0; i < spot.Edges.Length; i++)
            {
                (EdgeCurveAdaptor curve, double middle, Point3D at) = spot.Edges[i];
                if (!wanted(at))
                {
                    continue;
                }
                if (!spot.Inside![i].Asked)
                {
                    spot.Inside[i] = (true, Inside(face, surface, curve, middle, at, 0.1));
                }
                if (spot.Inside[i].Inner is { } p && wanted(p))
                {
                    yield return p;
                }
            }
        }
    }

    // No less than the most a surface's height is over a box, times a sign: a height is greatest at a corner; its least is no less than from the
    // ball round the box
    private static double Most(Surface surface, BoundingBox box, double sign)
    {
        (Point3D low, Point3D high) = (box.Minimum, box.Maximum);
        double most = double.NegativeInfinity;
        for (int i = 0; i < 8; i++)
        {
            most = Math.Max(most, sign * Height(surface, new Point3D((i & 1) == 0 ? low.X : high.X, (i & 2) == 0 ? low.Y : high.Y, (i & 4) == 0 ? low.Z : high.Z)));
        }
        return surface is PlaneSurface || sign > 0 ? most : Math.Max(most, -Height(surface, box.Center)) + box.Size.Magnitude * (surface is ConicalSurface cone ? 1 + Math.Abs(Math.Tan(cone.SemiAngle.Radians)) : 1);
    }

    private static Vector3D Tangent(EdgeCurveAdaptor curve, double t)
    {
        double by = (curve.LastParameter() - curve.FirstParameter()) * 1e-4;
        Vector3D along = new(curve.Value(t - by), curve.Value(t + by));
        return along.Magnitude > 0 ? along.Normalized() : along;
    }

    // Where on an edge's curve the place nearest a point is
    private static double Nearest(EdgeCurveAdaptor curve, Point3D p)
    {
        const int parts = 16;
        double first = curve.FirstParameter(), last = curve.LastParameter();
        double best = Enumerable.Range(0, parts + 1).Select(i => first + (last - first) * i / parts).MinBy(t => curve.Value(t).DistanceTo(p));
        for (double step = (last - first) / parts / 2; step > (last - first) * 1e-12; step /= 2)
        {
            best = new[] { best, Math.Max(best - step, first), Math.Min(best + step, last) }.MinBy(t => curve.Value(t).DistanceTo(p));
        }
        return best;
    }

    // A place inside a face, beside a place on its edge
    private static Point3D? Inside(Face face, Surface surface, EdgeCurveAdaptor curve, double t, Point3D at, double reach)
    {
        double by = (curve.LastParameter() - curve.FirstParameter()) * 1e-4;
        Vector3D along = new(curve.Value(t - by), curve.Value(t + by));
        if (!(along.Magnitude > 0) || Outward(face, at) is not { } outward)
        {
            return null;
        }
        Vector3D across = outward.Cross(along.Normalized());
        for (double step = Math.Min(reach / 10, 1e-2); step > 3 * Tolerances.Linear; step /= 10)
        {
            foreach (Point3D p in new[] { at + across * step, at - across * step })
            {
                if (Place(surface, p) is { } place && surface.Value(place.U, place.V) is var q && q.DistanceTo(at) > step / 2 && LooseFaces.IsOn(face, q, Tolerances.Linear) == true)
                {
                    return q;
                }
            }
        }
        return null;
    }

    // A cone as the half of it that a face lies on has it: the radius along the axis more than nothing on the face's side of the apex. The same
    // surface, its origin as far beyond the apex and its half-angle the other way
    private static Surface Facing(Surface surface, Face face)
    {
        if (surface is not ConicalSurface cone)
        {
            return surface;
        }
        double tan = Math.Tan(cone.SemiAngle.Radians), most = 0;
        foreach (Vertex corner in face.AllVertices())
        {
            double radius = cone.ReferenceRadius + new Vector3D(cone.Origin, Tool.Pnt(corner)).Dot(new Vector3D(cone.Axis.Direction)) * tan;
            most = Math.Abs(radius) > Math.Abs(most) ? radius : most;
        }
        if (most >= 0)
        {
            return surface;
        }
        CoordinateSystem at = cone.CoordinateSystem;
        return new ConicalSurface(new CoordinateSystem(cone.Origin + new Vector3D(cone.Axis.Direction) * (-2 * cone.ReferenceRadius / tan), cone.Axis.Direction, at.XDirection), -cone.SemiAngle, cone.ReferenceRadius);
    }

    // How far out from a plane, or from the side of a cylinder or a cone, a place is, straight along its normal or out from its axis. Past a cone's
    // apex there is no side, and the place is as far out as it is from the axis and the more the further past: a countersink drafted steeper so
    // that it runs on down its hole past where its own cone came to a point was refused, the hole's side there taken for a place outside
    // the layer, inside the cone's other half (review 6)
    private static double Height(Surface surface, Point3D at)
    {
        var round = (ElementarySurface)surface;
        var from = new Vector3D(round.Origin, at);
        Vector3D axis = new(round.Axis.Direction);
        double z = from.Dot(axis);
        if (surface is SphericalSurface or ToroidalSurface)
        {
            // (out from a ball's middle, or from the circle along the middle of a ring)
            return surface is ToroidalSurface ring ? Math.Sqrt(Math.Pow((from - axis * z).Magnitude - ring.MajorRadius, 2) + z * z) - ring.MinorRadius : from.Magnitude - ((SphericalSurface)surface).Radius;
        }
        return surface is PlaneSurface ? z : (from - axis * z).Magnitude - (surface is ConicalSurface cone ? cone.ReferenceRadius + z * Math.Tan(cone.SemiAngle.Radians) : ((CylindricalSurface)surface).Radius);
    }

    // A point inside a face: of a grid over it or, for a strip too narrow for that, beside the middle of an edge
    private static Point3D? PointOf(Face face)
    {
        if (MovedLevel.PointOf(face) is { } one)
        {
            return one;
        }
        Surface surface = Tool.Surface(face)!;
        foreach (Edge edge in face.AllEdges().Where(static e => !e.IsDegenerate))
        {
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), last = curve.LastParameter(), middle = (first + last) / 2;
            Point3D at = curve.Value(middle);
            Vector3D along = new(curve.Value(middle - (last - first) * 1e-3), curve.Value(middle + (last - first) * 1e-3));
            if (!(along.Magnitude > 0) || Outward(face, at) is not { } outward)
            {
                continue;
            }
            Vector3D across = outward.Cross(along.Normalized());
            for (double by = along.Magnitude * 100; by > 3 * Tolerances.Linear; by /= 3)
            {
                foreach (Point3D p in new[] { at + across * by, at - across * by })
                {
                    if (Place(surface, p) is { } place && surface.Value(place.U, place.V) is var q && q.DistanceTo(at) > by / 2 && LooseFaces.IsOn(face, q, Tolerances.Linear) == true)
                    {
                        return q;
                    }
                }
            }
        }
        return null;
    }

    // Up to nine points of a face, spread over it
    private static IEnumerable<Point3D> PointsOf(Face face, Func<Point3D, bool>? wanted = null)
    {
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        Surface surface = Tool.Surface(face)!;
        const int parts = 7;
        int found = 0;
        for (int i = 0; i < parts * parts && found < 9; i++)
        {
            // (in an order that jumps about)
            int at = i * 17 % (parts * parts);
            Point3D p = surface.Value(u0 + (u1 - u0) * (at % parts + 0.47) / parts, v0 + (v1 - v0) * (at / parts + 0.56) / parts);
            if (wanted?.Invoke(p) != false && LooseFaces.IsOn(face, p, Tolerances.Linear) == true)
            {
                found++;
                yield return p;
            }
        }
        if (found == 0 && PointOf(face) is { } one && wanted?.Invoke(one) != false)
        {
            yield return one;
        }
    }

    // The place on a plane straight above a point, or on a cylinder or cone straight out from the axis
    private static Point3D? Foot(Surface surface, Point3D at)
    {
        var round = (ElementarySurface)surface;
        var from = new Vector3D(round.Origin, at);
        Vector3D axis = new(round.Axis.Direction);
        double z = from.Dot(axis);
        if (surface is PlaneSurface)
        {
            return at - axis * z;
        }
        Vector3D away = from - axis * z;
        double radius = surface is ConicalSurface cone ? cone.ReferenceRadius + z * Math.Tan(cone.SemiAngle.Radians) : ((CylindricalSurface)surface).Radius;
        return away.Magnitude > Near ? round.Origin + axis * z + away * (Math.Abs(radius) / away.Magnitude) : null;
    }

    // The place of a surface at the height of another, across the pull of a draft; straight out from the surface where there is none
    private static Point3D? Level(Surface surface, Point3D at, Vector3D? pull)
    {
        if (pull is not { } up || surface is not PlaneSurface plane || !(up.Magnitude > 0))
        {
            return Foot(surface, at);
        }
        Vector3D normal = new(plane.Axis.Direction), level = normal - up * (normal.Dot(up) / up.Dot(up));
        double lean = level.Dot(normal);
        return lean < 1e-9 ? Foot(surface, at) : at + level * (new Vector3D(at, plane.Origin).Dot(normal) / lean);
    }

    // The solid with what the faces swept added or taken away, and merged with the faces it carries on; checked
    private static Outcome Made(Shape solid, List<Swept> swept, List<(IReadOnlyList<Face> Faces, Surface From, Surface To)> moved, Vector3D? pull, Expects expected)
    {
        Shape made = solid;
        var history = new History();
        double volume = MeasureOperations.IntegrateVolumeOrThrow(solid, Precise);
        foreach (Swept part in swept)
        {
            Cancellation.ThrowIfRequested();
            Result<ShapeWithHistory<Shape>> joined = part.Adds ? BooleanOperations.Fuse([made], part.Solids, Apart) : BooleanOperations.Cut([made], part.Solids, Apart);
            if (!joined.TryGetValue(out ShapeWithHistory<Shape>? next))
            {
                return $"what a moved face passes through couldn't be {(part.Adds ? "added" : "taken away")}";
            }
            double after = MeasureOperations.IntegrateVolumeOrThrow(next.Shape, Precise);
            if (part.Adds)
            {
                double added = part.Solids.Sum(static s => MeasureOperations.IntegrateVolumeOrThrow(s, Precise));
                if (!(Math.Abs(after - volume - added) <= 1e-8 * (volume + added)))
                {
                    return "a moved face runs into another part of the solid";
                }
            }
            volume = after;
            made = next.Shape;
            history.Merge(next.History.ToEngine(), keepsMakers: true);
        }
        if (made.AllSolids().Length != 1)
        {
            return "the moved faces leave no solid, or more than one";
        }

        // Merged only where something was added or taken away: any other edge or corner between faces that run into each other was the solid's own
        var unify = new UnifySameDomain(made);
        var together = new FilletLimits.Neighbours(made);
        (Face Face, BoundingBox Box)[] walls = [.. swept.SelectMany(static s => s.Solids).SelectMany(static s => s.AllFaces()).Select(static f => (f, f.BoundsOrThrow(optimal: false).Enlarged(2 * Tolerances.Linear)))];
        foreach (Shape part in made.AllEdges().Select(static e => (Shape)e).Concat(made.AllVertices().Select(static v => (Shape)v)))
        {
            // (a seam is no edge between faces, and a face kept from losing its seam can't be merged)
            if (!(part.Type == ShapeKind.Edge && together.Faces(ShapeCasts.Edge(part)).Count == 1) && !(Middle(part) is { } at && walls.Any(w => w.Box.Contains(at) && LooseFaces.IsOn(w.Face, at, 2 * Tolerances.Linear) != false)))
            {
                unify.KeepShape(part);
            }
        }
        unify.Build();
        if (unify.Shape().AllSolids() is not { Length: 1 } solids || unify.History() is not { } merged
            || !(Math.Abs(MeasureOperations.IntegrateVolumeOrThrow(solids[0], Precise) - volume) <= 1e-9 * volume))
        {
            return "the faces the moved ones carry on couldn't be made one with them";
        }
        history.Merge(merged, keepsMakers: true);

        // Every face the solid hadn't is a moved one where it now is, or carries on one beside it
        HashSet<Shape> known = new(ShapeHasher.Instance);
        HashSet<Shape> before = new(moved.SelectMany(static m => m.Faces).Select(static f => (Shape)f), ShapeHasher.Instance);
        HashSet<Shape> now = new(solids[0].AllFaces().Select(static f => (Shape)f), ShapeHasher.Instance);
        foreach (Face face in solid.AllFaces())
        {
            Shape[] images = [face, .. history.Modified(face)];
            if (!before.Contains(face))
            {
                known.UnionWith(images);
            }
            else if (images.Any(i => now.Contains(i) && !(PointOf(ShapeCasts.Face(i)) is { } p && moved.Any(m => Distance(m.To, p) <= Near))))
            {
                return "part of a moved face stays where it was";
            }
        }
        var there = new List<Shape>[moved.Count];
        FilletLimits.Neighbours? neighbours = null;
        var gone = new List<(Face Face, Point3D At)>();
        for (int i = 0; i < moved.Count; i++)
        {
            there[i] = [];
        }
        // (or a face the solid had, past an edge that couldn't be merged away)
        var carried = new FilletLimits.Neighbours(solids[0]);
        foreach (Face face in solids[0].AllFaces())
        {
            if (known.Contains(face))
            {
                continue;
            }
            if (PointOf(face) is not { } at || Outward(face, at) is not { } outward)
            {
                return "a face of the result couldn't be told";
            }
            int of = moved.FindIndex(m => Distance(m.To, at) <= Near);
            if (of >= 0)
            {
                there[of].Add(face);
            }
            else if (!expected(at, outward) && !carried.Edges(face).SelectMany(carried.Faces).Any(f => known.Contains(f) && Basis(Tool.Surface(f)) is { } own && Distance(own, at) <= Near
                                                                                                      && Outward(f, at) is { } its && its.Dot(outward) > 0.5))
            {
                return $"a moved face goes past the end of one beside it, by {LocalFrame.Said(at, "G6")}";
            }
        }
        for (int i = 0; i < moved.Count; i++)
        {
            if (there[i].Count == 0)
            {
                return "a moved face closes up, or comes level with another";
            }
            // Of several faces moved as one, each is where points of what was made come straight from it, a draft's at their own height (straight out from
            // a side that leans, a narrow piece came in front of the groove beside it, and was said to be gone): what comes from none is no one's. One with no part in
            // any closes up between its neighbours carried on (a land between two slots that widen outwards), and the history has it gone
            (IReadOnlyList<Face> faces, Surface from, Surface to) = moved[i];
            List<Shape>[] images = [.. faces.Select(_ => faces.Count == 1 ? there[i] : [])];
            if (faces.Count > 1)
            {
                var round = new Wall[faces.Count][];
                // (and the other way, where one of the two is far the wider)
                Point3D[][] over = [.. faces.Select(f => PointsOf(f).Select(p => pull is not null && to is PlaneSurface ? Level(to, p, pull) : Place(to, p) is { } q ? to.Value(q.U, q.V) : null).OfType<Point3D>().ToArray())];
                foreach (Shape image in there[i])
                {
                    Point3D[] feet = [.. PointsOf(ShapeCasts.Face(image)).Select(p => Level(from, p, pull)).OfType<Point3D>()];
                    for (int k = 0; k < faces.Count; k++)
                    {
                        // (and by the face's own walls, where it lies on one side of each: a piece that is all past one of them is another face's, and one
                        // with a place between them all is this one's. A land that a groove falls past the end of was taken to be there
                        // still, the land above having come down to its height)
                        bool its = feet.Any(foot => LooseFaces.IsOn(faces[k], foot, Tolerances.Linear) == true) || over[k].Any(p => LooseFaces.IsOn(ShapeCasts.Face(image), p, Tolerances.Linear) == true);
                        // (a draft's: OffsetFaces refuses a face that is gone, and what it makes is right though a face's history here be another's)
                        if (pull is not null && from is PlaneSurface && to is PlaneSurface && (round[k] ??= Walls(faces[k], from)) is { Length: > 0 } between)
                        {
                            Point3D[] places = [.. PointsOf(ShapeCasts.Face(image)), .. image.AllEdges().Where(static e => !e.IsDegenerate).SelectMany(static e => new EdgeCurveAdaptor(e) is var c ? new[] { c.Value(c.FirstParameter()), c.Value((c.FirstParameter() + c.LastParameter()) / 2), c.Value(c.LastParameter()) } : [])];
                            its = its && !Array.Exists(between, w => Array.TrueForAll(places, p => w.Beyond(p) > -5 * Near))
                                  || !its && Array.Exists(places, p => Array.TrueForAll(between, w => w.Beyond(p) < -5 * Near));
                        }
                        if (its)
                        {
                            images[k].Add(image);
                        }
                    }
                }
            }
            for (int k = 0; k < faces.Count; k++)
            {
                if (images[k].Count == 0)
                {
                    history.Remove(faces[k]);
                    if (PointOf(faces[k]) is { } was)
                    {
                        gone.Add((faces[k], was));
                    }
                    continue;
                }
                history.ReplaceModified(faces[k], images[k][0]);
                foreach (Shape more in images[k].Skip(1))
                {
                    history.AddModified(faces[k], more);
                }
            }
        }
        Corners(solid, solids[0], moved.SelectMany(static m => m.Faces), history);
        return new Outcome(solids[0], history, null, made) { Gone = gone };

        // The walls round a flat face, where all can be read and the face is on one side of each; else none
        Wall[] Walls(Face face, Surface from)
        {
            neighbours ??= new FilletLimits.Neighbours(solid);
            var walls = new List<Wall>();
            foreach (Edge edge in neighbours.Edges(face).Where(static e => !e.IsDegenerate))
            {
                Face[] others = [.. neighbours.Faces(edge).Where(f => !f.IsSame(face))];
                int of = others.Length == 1 ? moved.FindIndex(m => m.Faces.Any(f => f.IsSame(others[0]))) : -1;
                if (others.Length != 1 || Wall.At(edge, face, others[0], from, of >= 0 ? moved[of].To : null) is not { } wall)
                {
                    return [];
                }
                walls.Add(wall);
            }
            return walls.TrueForAll(w => walls.TrueForAll(o => Array.TrueForAll(o.Line, p => w.Before(p) < 5 * Near))) ? [.. walls] : [];
        }
    }

    // Where the moved faces' corners went: to the one corner of the result where the same faces meet, told from the faces' own history. The
    // Booleans know only that one went and another came, and a tag on it was lost. A corner that is still there, for a face that stayed, is both
    private static void Corners(Shape solid, Solid made, IEnumerable<Face> moved, History history)
    {
        Face[] before = [.. solid.AllFaces()], after = [.. made.AllFaces()];
        Vertex[] corners = [.. made.AllVertices()];
        Face[] gone = [.. moved];
        foreach (Vertex corner in gone.SelectMany(static f => f.AllVertices()).DistinctBy(static v => (Shape)v, ShapeHasher.Instance))
        {
            // (a face that only touches the moved one there stays behind)
            Edge[] sides = [.. gone.SelectMany(static f => f.AllEdges()).Where(e => e.AllVertices().Any(v => v.IsSame(corner)))];
            Face[][] meet = [.. before.Where(f => f.AllEdges().Any(e => sides.Any(s => s.IsSame(e))))
                                      .Select(f => (Shape[])[f, .. history.Modified(f)]).Select(images => after.Where(a => images.Any(i => i.IsSame(a))).ToArray())];
            if (meet.Length < 3 || corners.Where(c => meet.All(m => m.Any(f => f.AllVertices().Any(v => v.IsSame(c))))).Take(2).ToArray() is not [var now] || now.IsSame(corner)
                || history.Modified(corner).Any(m => m.IsSame(now)))
            {
                continue;
            }
            if (corners.Any(c => c.IsSame(corner)) && !history.Modified(corner).Any())
            {
                history.AddModified(corner, corner);
            }
            history.AddModified(corner, now);
        }
    }

    // Two moved faces with a corner in common: where they go, each is beside the other, and neither stays to be carried on
    private static string? Together(IReadOnlyList<Face> faces, IReadOnlyList<Face>? others = null)
    {
        for (int i = 0; i < faces.Count; i++)
        {
            if ((others ?? faces.Skip(i + 1)).Any(o => MovedFacesMeet.SharesVertex(faces[i], o)))
            {
                return "two moved faces meet at a corner";
            }
        }
        return null;
    }

    // Whether the face beside a flat one runs along its normal at their edge, so that a prism carries it on
    private static bool RunsAlong(Edge edge, Face beside, Vector3D normal)
    {
        switch (Basis(Tool.Surface(beside)))
        {
            case PlaneSurface plane:
                return Math.Abs(normal.Dot(new Vector3D(plane.Axis.Direction))) < 1e-9;
            case CylindricalSurface cylinder:
                return normal.Cross(new Vector3D(cylinder.Axis.Direction)).Magnitude < 1e-9;
            case ExtrusionSurface extrusion:
                return normal.Cross(new Vector3D(extrusion.Direction)).Magnitude < 1e-9;
            case BSplineSurface spline:
                return Ruled(spline, normal);
            default:
                return edge.IsDegenerate;
        }
    }

    // Whether a spline surface is a curve swept straight along the direction: one way of degree 1 between two rows of poles, each pair as far
    // apart along it as the next
    private static bool Ruled(BSplineSurface spline, Vector3D along)
    {
        (Grid<Point3D> poles, Grid<double> weights) = (spline.ControlPoints, spline.Weights);
        return Rows(poles.RowCount, poles.ColumnCount, spline.VDegree, (i, j) => (poles[i, j], weights[i, j]))
               || Rows(poles.ColumnCount, poles.RowCount, spline.UDegree, (i, j) => (poles[j, i], weights[j, i]));

        bool Rows(int count, int across, int degree, Func<int, int, (Point3D Pole, double Weight)> at)
        {
            if (across != 2 || degree != 1)
            {
                return false;
            }
            Vector3D first = at(0, 1).Pole - at(0, 0).Pole;
            if (!(first.Cross(along).Magnitude <= 1e-9 * first.Magnitude))
            {
                return false;
            }
            for (int i = 0; i < count; i++)
            {
                ((Point3D p, double w), (Point3D q, double x)) = (at(i, 0), at(i, 1));
                if (((q - p) - first).Magnitude > 1e-9 * first.Magnitude || Math.Abs(w - x) > 1e-12 * w)
                {
                    return false;
                }
            }
            return true;
        }
    }

    // The solids between a face's surface and the one it goes to, wider than the solid, and whether the face adds each or takes it away: one, or
    // two either side of where the surfaces cross. Null for surfaces that have none so
    private static List<(Shape Layer, bool Adds)>? Layers(Face face, Surface from, Surface to, Point3D middle, double size, Shape? solid)
    {
        var layers = new List<(Shape, bool)>();
        if (from is PlaneSurface flat && to is PlaneSurface onto)
        {
            Vector3D normal = MovedFacesMeet.FlatNormal(face)!.Value, turned = new(onto.Axis.Direction);
            turned = turned.Dot(normal) < 0 ? -turned : turned;
            Point3D centre = middle - normal * new Vector3D(flat.Origin, middle).Dot(normal);
            Vector3D along = normal.Cross(turned);
            if (!(turned.Dot(normal) > 1e-3))
            {
                return null;
            }
            if (along.Magnitude < 1e-12)
            {
                Vector3D side = new(flat.CoordinateSystem.XDirection), other = normal.Cross(side);
                double by = new Vector3D(flat.Origin, onto.Origin).Dot(normal), wide = 2 * size + 2 * Math.Abs(by);
                return Outline([centre + side * wide + other * wide, centre - side * wide + other * wide, centre - side * wide - other * wide, centre + side * wide - other * wide]) is { } square
                       && square.Extrude(normal * by).TryGetValue(out ShapeWithHistory<Shape>? slab)
                    ? [(slab.Shape, by > 0)] : null;
            }
            along = along.Normalized();
            Vector3D across = along.Cross(normal);
            double slope = -turned.Dot(across) / turned.Dot(normal), half = 2 * size;
            double t = new Vector3D(centre, onto.Origin).Dot(turned) / across.Dot(turned);
            // From the line the two planes meet in
            Point3D line = centre + across * t;
            foreach ((double low, double high) in new[] { (Math.Max(0, -t - half), -t + half), (-t - half, Math.Min(0, -t + half)) })
            {
                if (high - low <= Near)
                {
                    continue;
                }
                Point3D start = line - along * half;
                Point3D[] outline = low == 0 ? [start, start + across * high, start + across * high + normal * (slope * high)]
                    : high == 0 ? [start, start + across * low, start + across * low + normal * (slope * low)]
                    : [start + across * low, start + across * high, start + across * high + normal * (slope * high), start + across * low + normal * (slope * low)];
                if (Outline(outline) is not { } section || !section.Extrude(along * (2 * half)).TryGetValue(out ShapeWithHistory<Shape>? wedge))
                {
                    return null;
                }
                layers.Add((wedge.Shape, slope * (low + high) > 0));
            }
            return layers;
        }

        // About one axis: the area between two lines, turned
        if (from is not (CylindricalSurface or ConicalSurface) || to is not (CylindricalSurface or ConicalSurface) || PointOf(face) is not { } on)
        {
            return null;
        }
        var its = (ElementarySurface)from;
        Point3D origin = its.Origin;
        Vector3D axis = new(its.Axis.Direction), radial = solid is { } all ? Clear(all, its) : new(its.CoordinateSystem.XDirection);
        double height = new Vector3D(origin, on).Dot(axis);
        if (Outward(face, on) is not { } outward || Line(from) is not { } a || Line(to) is not { } b)
        {
            return null;
        }
        Vector3D away = new Vector3D(origin, on) - axis * height;
        double way = Math.Sign(outward.Dot(away)), mid = new Vector3D(origin, middle).Dot(axis);
        double bottom = mid - size, top = mid + size;
        // Not past either's point
        foreach ((double at0, double grow) in new[] { a, b })
        {
            if (grow != 0)
            {
                double tip = -at0 / grow;
                (bottom, top) = grow > 0 ? (Math.Max(bottom, tip), top) : (bottom, Math.Min(top, tip));
            }
        }
        if (!(top - bottom > Near))
        {
            return null;
        }
        double cross = a.Grow == b.Grow ? double.NaN : (b.At - a.At) / (a.Grow - b.Grow);
        (double, double)[] spans = cross > bottom + Near && cross < top - Near ? [(bottom, cross), (cross, top)] : [(bottom, top)];
        foreach ((double low, double high) in spans)
        {
            Point3D P((double At, double Grow) l, double z) => origin + axis * z + radial * Math.Max(0, l.At + l.Grow * z);
            var outline = new List<Point3D>();
            foreach (Point3D p in new[] { P(a, low), P(b, low), P(b, high), P(a, high) })
            {
                if (outline.Count == 0 || outline[^1].DistanceTo(p) > Near && outline[0].DistanceTo(p) > Near)
                {
                    outline.Add(p);
                }
            }
            if (outline.Count < 3)
            {
                continue;
            }
            double half = (low + high) / 2, gap = b.At + b.Grow * half - a.At - a.Grow * half;
            if (Outline(outline) is not { } section || !section.Revolve(new Axis3D(origin, new Direction3D(axis))).TryGetValue(out ShapeWithHistory<Shape>? ring))
            {
                return null;
            }
            layers.Add((ring.Shape, gap * way > 0));
        }
        return layers;

        // A cylinder's or cone's radius by the height along the axis, positive where the face is; null for one about another axis
        (double At, double Grow)? Line(Surface surface)
        {
            var round = (ElementarySurface)surface;
            Vector3D own = new(round.Axis.Direction), off = new(origin, round.Origin);
            if (own.Cross(axis).Magnitude > 1e-9 || off.Cross(axis).Magnitude > Tolerances.Linear)
            {
                return null;
            }
            if (surface is CylindricalSurface cylinder)
            {
                return (cylinder.Radius, 0);
            }
            var cone = (ConicalSurface)surface;
            double grow = Math.Tan(cone.SemiAngle.Radians) * Math.Sign(own.Dot(axis));
            double at0 = cone.ReferenceRadius - grow * off.Dot(axis);
            return at0 + grow * height < 0 ? (-at0, -grow) : (at0, grow);
        }
    }

    private static Face? Outline(IReadOnlyList<Point3D> corners) =>
        Wire.Polygon([.. corners], closed: true).TryGetValue(out Wire wire) && Face.FromWire(wire, planarOnly: true).TryGetValue(out Face face) ? face : null;

    // The direction from a round surface's axis furthest from the solid's corners and the middles of its edges, all round
    private static Vector3D Clear(Shape solid, ElementarySurface round)
    {
        Vector3D x = new(round.CoordinateSystem.XDirection), axis = new(round.Axis.Direction), y = axis.Cross(x);
        double[] angles = [.. solid.AllVertices().Select(static v => v.Point).Concat(solid.AllEdges().Select(static e => Middle(e)).OfType<Point3D>())
                                   .Select(p => new Vector3D(round.Origin, p)).Where(d => d.Cross(axis).Magnitude > Near)
                                   .Select(d => Math.Atan2(d.Dot(y), d.Dot(x))).Order()];
        if (angles.Length == 0)
        {
            return x;
        }
        (double best, double at) = (angles[0] + 2 * Math.PI - angles[^1], (angles[0] + 2 * Math.PI + angles[^1]) / 2);
        for (int i = 1; i < angles.Length; i++)
        {
            if (angles[i] - angles[i - 1] > best)
            {
                (best, at) = (angles[i] - angles[i - 1], (angles[i] + angles[i - 1]) / 2);
            }
        }
        return x * Math.Cos(at) + y * Math.Sin(at);
    }

    // A face's surface as one wide face, further out than anything looked at; null for a surface that isn't known beyond the face
    private static Shape? CarriedOn(Face face, Surface surface, Point3D middle, double wide, Shape? solid)
    {
        Result<Face> made;
        switch (surface)
        {
            case PlaneSurface plane:
                Vector3D normal = new(plane.Axis.Direction);
                made = Face.FromSurface(new PlaneSurface(middle - normal * new Vector3D(plane.Origin, middle).Dot(normal), plane.Axis.Direction),
                                        (new Interval(-wide, wide), new Interval(-wide, wide)));
                break;
            case CylindricalSurface or ConicalSurface:
                var round = (ElementarySurface)surface;
                double at = new Vector3D(round.Origin, middle).Dot(new Vector3D(round.Axis.Direction)), low = at - wide, high = at + wide;
                if (surface is ConicalSurface cone)
                {
                    BrepTools.UVBounds(face, out _, out _, out double v0, out double v1);
                    double sin = Math.Sin(cone.SemiAngle.Radians), tip = -cone.ReferenceRadius / sin;
                    (low, high) = (v0 + v1) / 2 > tip ? (tip, Math.Max(high, tip + wide)) : (Math.Min(low, tip - wide), tip);
                }
                if (solid is { } all)
                {
                    // Its seam clear of the solid's corners: some crossings with one near a seam come out wrong
                    var frame = new CoordinateSystem(round.Origin, round.Axis.Direction, new Direction3D(Clear(all, round)));
                    surface = surface is ConicalSurface own ? new ConicalSurface(frame, own.SemiAngle, own.ReferenceRadius) : new CylindricalSurface(frame, ((CylindricalSurface)surface).Radius);
                }
                made = Face.FromSurface(surface, (new Interval(0, 2 * Math.PI), new Interval(low, high)));
                break;
            case SphericalSurface or ToroidalSurface:
                made = Face.FromSurface(surface);
                break;
            case ExtrusionSurface { IsUClosed: true } extrusion:
                extrusion.ParameterBounds(out double u0, out double u1, out _, out _);
                double from = new Vector3D(extrusion.Value(u0, 0), middle).Dot(new Vector3D(extrusion.Direction));
                made = Face.FromSurface(surface, (new Interval(u0, u1), new Interval(from - wide, from + wide)));
                break;
            default:
                return null;
        }
        return made.TryGetValue(out Face built) ? (Shape)built : null;
    }

    // Whether a piece's face lies on the moved faces, by points of it
    private static bool StandsOn(Face piece, Surface from, List<Face> faces, Shape solid)
    {
        if (PointOf(piece) is not { } one || Distance(from, one) > Near)
        {
            return false;
        }
        // (and by points of theirs, where the piece is far the wider)
        if (On(one) || faces.SelectMany(static f => PointsOf(f)).Any(p => LooseFaces.IsOn(piece, p, Tolerances.Linear) == true && On(p)))
        {
            return true;
        }
        BrepTools.UVBounds(piece, out double u0, out double u1, out double v0, out double v1);
        Surface surface = Tool.Surface(piece)!;
        const int parts = 15;
        for (int i = 0; i < parts * parts; i++)
        {
            Point3D p = surface.Value(u0 + (u1 - u0) * (i % parts + 0.47) / parts, v0 + (v1 - v0) * (i / parts + 0.53) / parts);
            if (LooseFaces.IsOn(piece, p, Tolerances.Linear) == true && On(p))
            {
                return true;
            }
        }
        return false;

        // (within an edge's tolerance of a face isn't on it: two pins that overlap by a hair, with the solid all round there)
        bool On(Point3D p) => faces.Any(f => LooseFaces.IsOn(f, p, Tolerances.Linear) == true) && KeptClassifiers.Decided(solid, p, Tolerances.Linear) == Containment.On;
    }

    private static Point3D? Middle(Shape part)
    {
        if (part.Type == ShapeKind.Vertex)
        {
            return ShapeCasts.Vertex(part).Point;
        }
        Edge edge = ShapeCasts.Edge(part);
        if (edge.IsDegenerate)
        {
            return null;
        }
        var curve = new EdgeCurveAdaptor(edge);
        return curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
    }

    private static bool SameSurface(Surface a, Surface b)
    {
        if (ReferenceEquals(a, b))
        {
            return true;
        }
        if (a.GetType() != b.GetType() || a is not ElementarySurface || b is not ElementarySurface second)
        {
            return false;
        }
        // By points of one on the other, over a turn and well along
        double r = 1 + second switch
        {
            CylindricalSurface c => c.Radius,
            ConicalSurface c => c.ReferenceRadius,
            SphericalSurface s => s.Radius,
            ToroidalSurface t => t.MajorRadius,
            _ => 0,
        };
        for (int i = 0; i < 12; i++)
        {
            double u = 0.3 + i * 0.5, v = second is SphericalSurface or ToroidalSurface ? -1.2 + 0.2 * i : (i % 4 - 1.5) * r;
            if (second is PlaneSurface)
            {
                u = (i / 4 - 1) * 10;
                v = (i % 4 - 1.5) * 10;
            }
            if (Distance(a, second.Value(u, v)) > Tolerances.Linear)
            {
                return false;
            }
        }
        return true;
    }

    private static double Distance(Surface surface, Point3D at)
    {
        if (surface is ElementarySurface round)
        {
            var from = new Vector3D(round.Origin, at);
            Vector3D axis = new(round.Axis.Direction);
            double z = from.Dot(axis), r = (from - axis * z).Magnitude;
            switch (surface)
            {
                case PlaneSurface:
                    return Math.Abs(z);
                case CylindricalSurface cylinder:
                    return Math.Abs(r - cylinder.Radius);
                case ConicalSurface cone:
                    (double sin, double cos) = Math.SinCos(cone.SemiAngle.Radians);
                    return Math.Min(Math.Abs((r - cone.ReferenceRadius) * cos - z * sin), Math.Abs((-r - cone.ReferenceRadius) * cos - z * sin));
                case SphericalSurface sphere:
                    return Math.Abs(from.Magnitude - sphere.Radius);
                case ToroidalSurface torus:
                    return Math.Abs(Math.Sqrt((r - torus.MajorRadius) * (r - torus.MajorRadius) + z * z) - torus.MinorRadius);
            }
        }
        var project = new ProjectPointOnSurface(at, surface);
        return project.IsDone && project.NbPoints() > 0 ? project.LowerDistance() : double.PositiveInfinity;
    }

    // A face's normal out of the solid at the place on its surface nearest a point
    private static Vector3D? Outward(Face face, Point3D at)
    {
        if (Basis(Tool.Surface(face)) is not { } surface)
        {
            return null;
        }
        var project = new ProjectPointOnSurface(at, surface);
        if (!project.IsDone || project.NbPoints() == 0)
        {
            return null;
        }
        project.LowerDistanceParameters(out double u, out double v);
        surface.D1(u, v, out _, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        return normal.Magnitude > 1e-12 ? normal * ((face.Orientation == Orientation.Reversed ? -1 : 1) / normal.Magnitude) : null;
    }

    private static Surface? Basis(Surface? surface)
    {
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }
        return surface;
    }
}
