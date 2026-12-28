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
    internal readonly record struct Outcome(Solid? Solid, History? History, string? Why, Shape Divided = default, bool Stopped = false)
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
        return Made(solid, swept, [.. flats.Select(f => ((IReadOnlyList<Face>)[f.Face], (Surface)f.Plane, (Surface)f.Plane.Translated(f.Normal * distance)))], (at, outward) =>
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
        Outcome made = Made(solid, swept, [.. groups.Select(static g => ((IReadOnlyList<Face>)g.Faces, g.From, g.To))], (at, outward) =>
                beside.Any(b => Distance(b.Surface, at) <= Near && Outward(b.Face, at) is { } own && groups.Exists(g => Faces(g.From, b.Face, at))
                                && (own.Dot(outward) > 0.5 || stands.Any(t => t.Face.IsSame(b.Face)) && swept.TrueForAll(static s => !s.Adds))));
        if (made.Solid is not null && Ledge(solid, made.Divided, moved) is { } ledged)
        {
            return ledged;
        }
        return made.Solid is not null && LeftStanding(solid, made.Divided, passages, to: [.. groups.Select(static g => g.To)], stands) is { } left ? left : made;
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
    // isn't bounded by what goes, so left or taken with as much reason
    private enum Fate { Unknown, Goes, Stays, Ledge }

    // The rule for a point that is open in the layer (decision 88304), by what is met straight out from it towards the old surface
    private sealed class Rule(Shape solid, IReadOnlyList<(Face Face, Surface To)> moved, FilletLimits.Neighbours neighbours, Surface from, List<Face> faces, Containment through)
    {
        private readonly Rays _rays = new(solid, through);
        private readonly HashSet<Shape> _edging = new(moved.SelectMany(m => neighbours.Edges(m.Face)).SelectMany(neighbours.Faces).Select(static f => (Shape)f), ShapeHasher.Instance);
        // (of these alone: a floor beside another moved face, as where it comes out of the part's end, is no less a floor)
        private readonly HashSet<Shape> _own = new(faces.SelectMany(neighbours.Edges).SelectMany(neighbours.Faces).Concat(moved.Select(static m => m.Face)).Select(static f => (Shape)f), ShapeHasher.Instance);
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
        /// Whether what lies at a point can't be left there: a face the solid had closes it off, and straight out from there is a moved face, or the moved faces lie
        /// round it. Not where a moved face or one beside it closes it off: the layer is divided where those are carried on, and what is past there may stay (what a
        /// slot's side that leans leaves over the wall; a boss that goes on up past the wall's end), which <c>LeftStanding</c> tells by the walls that are left.
        /// </summary>
        public bool Strands(Point3D p) => Foot(from, p) is { } foot && _rays.Leaves(p, foot, 10 * Near) is { } ending && !_own.Contains(ending)
                                          && (faces.Any(f => LooseFaces.IsOn(f, foot, Near) == true) || Between(foot, inside: true));

        // A moved face or one beside it; or one with only such faces round its outside, and the moved faces both sides of it (a notch's back in a
        // wall, but not the lower half of a round step); or one of a few that have only such faces round them all (a floor in steps)
        private bool Goes(Face face, Point3D foot)
        {
            if (_edging.Contains(face))
            {
                return true;
            }
            if (!Between(foot))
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
            var seen = new List<(double From, double To)>();
            foreach ((double u0, double v0, double u1, double v1) in _outline)
            {
                double x0 = u0 - at.U, x1 = u1 - at.U;
                if (from is not PlaneSurface)
                {
                    double back = 2 * Math.PI * Math.Round((x0 + x1) / 2 / (2 * Math.PI));
                    (x0, x1) = (x0 - back, x1 - back);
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

    // The judge of decision 88308: whether something is left between a moved face's old surface and its new one that goes with the faces round it.
    // Each face of the result is followed to where it is furthest past the new surface, on the side that was taken, which for a flat face and a flat
    // surface is at a corner; what lies under it there answers to the rule
    internal static string? Ledge(Shape solid, Shape made, IReadOnlyList<(Face Face, Surface To)> moved)
    {
        const double off = 5 * Near;
        const int places = 12;
        const double steep = 0.5;
        var groups = new List<(Surface From, Surface To, List<Face> Faces)>();
        foreach ((Face face, Surface onto) in moved)
        {
            // (what a face on any other surface goes through isn't judged)
            if (Basis(Tool.Surface(face)) is not { } was || Basis(onto) is not { } now || !(was is PlaneSurface && now is PlaneSurface || IsRound(was) && IsRound(now)))
            {
                continue;
            }
            if (groups.FindIndex(g => SameSurface(g.From, was) && SameSurface(g.To, now)) is >= 0 and var at)
            {
                groups[at].Faces.Add(face);
            }
            else
            {
                groups.Add((was, now, [face]));
            }
        }
        if (groups.Count == 0)
        {
            return null;
        }
        (Face Face, BoundingBox Box)[] after = [.. made.AllFaces().Select(static f => (f, f.BoundsOrThrow(optimal: false)))];
        FilletLimits.Neighbours? neighbours = null;
        foreach ((Surface from, Surface to, List<Face> faces) in groups)
        {
            if (PointOf(faces[0]) is not { } on || Outward(faces[0], on) is not { } facing)
            {
                return "a moved face couldn't be read";
            }
            bool turned = from is PlaneSurface && Along(from).Dot(Along(to)) < 0, outward = Height(from, on + facing * off) > Height(from, on - facing * off);
            foreach (bool adds in new[] { false, true })
            {
                Containment through = adds ? Containment.Out : Containment.In;
                Rule? rule = null;
                // How far a place is off the old surface to the new one's side, and past the new one; both more than nothing between them
                double sign = outward == adds ? 1 : -1;
                double Off(Point3D p) => Height(from, p) * sign;
                double Past(Point3D p) => Height(to, p) * (turned ? sign : -sign);
                // (neither grows faster than this with the distance)
                double most = Math.Max(Steepest(from), Steepest(to));
                foreach ((Face face, BoundingBox box) in after)
                {
                    Cancellation.ThrowIfRequested();
                    double reach = most * (box.Size.Magnitude / 2 + Near);
                    if (Past(box.Center) < -reach || Off(box.Center) < -reach)
                    {
                        continue;
                    }
                    foreach ((Point3D p, Edge? by, double t) in Furthest(face, Past, Off, straight: to is PlaneSurface).Where(p => Past(p.At) > 2 * off && Off(p.At) > 2 * off).Take(places))
                    {
                        if (Outward(face, p) is { } side && p + side * (adds ? off : -off) is var under && KeptClassifiers.Decided(solid, under, Tolerances.Linear) == through
                            && (rule ??= new Rule(solid, moved, neighbours ??= new FilletLimits.Neighbours(solid), from, faces, through)).Strands(under)
                            && !(Basis(Tool.Surface(face)) is { } own && LeadsOut(solid, from, adds, p, own, face, least: steep)) && !((by is { } edge ? (edge, t) : NearestEdge(face, p, within: Past(p) / 2)) is { } start && ClimbsOut(face, [.. after.Select(static a => a.Face)], start.Item1, start.Item2, Off, steep)))
                        {
                            return $"the moved faces would leave a face beside them standing on its own, by {LocalFrame.Said(p, "G6")}";
                        }
                    }
                }
            }
        }
        return null;

        static double Steepest(Surface surface) => surface is ConicalSurface cone ? 1 + Math.Abs(Math.Tan(cone.SemiAngle.Radians)) : 1;
        static bool IsRound(Surface surface) => surface is CylindricalSurface or ConicalSurface;
        static Vector3D Along(Surface surface) => new(((ElementarySurface)surface).Axis.Direction);
    }

    // Places in a face, those furthest past a surface first: by its edges (with the edge, and where on it), over it, and at its top where it bulges out between them
    private static IEnumerable<(Point3D At, Edge? By, double T)> Furthest(Face face, Func<Point3D, double> past, Func<Point3D, double> off, bool straight)
    {
        const int parts = 8;
        if (Tool.Surface(face) is not { } surface)
        {
            return [];
        }
        var found = new List<(double Past, Point3D At, Edge? By, double T)>();
        foreach (Edge edge in face.AllEdges().Where(static e => !e.IsDegenerate))
        {
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), last = curve.LastParameter();
            // (the ends just inside it)
            double[] at = [.. Enumerable.Range(0, parts + 1).Select(i => first + (last - first) * Math.Clamp(i / (double)parts, 1e-3, 1 - 1e-3))];
            double best = at.MaxBy(t => past(curve.Value(t)));
            for (double step = (last - first) / parts / 2; curve.GetType() != CurveKind.Line && step > (last - first) * 1e-4; step /= 2)
            {
                best = new[] { best, Math.Max(best - step, at[0]), Math.Min(best + step, at[^1]) }.MaxBy(t => past(curve.Value(t)));
            }
            foreach (double t in curve.GetType() == CurveKind.Line ? at : at.Append(best))
            {
                Point3D p = curve.Value(t);
                if (past(p) > 0 && off(p) > 0 && Inside(face, surface, curve, t, p, past(p)) is { } q)
                {
                    found.Add((past(q), q, edge, t));
                }
            }
        }
        found.AddRange(PointsOf(face).Select(p => (past(p), p, (Edge?)null, 0.0)).Where(static f => f.Item1 > 0));
        if (Bulge() is { } top)
        {
            found.Add((past(top), top, null, 0));
        }
        return found.OrderByDescending(static f => f.Past).Select(static f => (f.At, f.By, f.T));

        Point3D? Bulge()
        {
            // (a flat face is furthest past a flat surface at a corner)
            if (straight && Basis(surface) is PlaneSurface)
            {
                return null;
            }
            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            double At((double U, double V) q) => past(surface.Value(q.U, q.V));
            bool On((double U, double V) q) => q.U >= u0 && q.U <= u1 && q.V >= v0 && q.V <= v1 && LooseFaces.IsOn(face, surface.Value(q.U, q.V), Tolerances.Linear) == true;
            var starts = Enumerable.Range(0, parts * parts).Select(i => (U: u0 + (u1 - u0) * (i % parts + 0.5) / parts, V: v0 + (v1 - v0) * (i / parts + 0.5) / parts)).OrderByDescending(At).ToArray();
            // (nowhere near it)
            if (At(starts[0]) < -(At(starts[0]) - At(starts[^1])) || !starts.Any(On))
            {
                return null;
            }
            (double U, double V) best = starts.First(On);
            double du = (u1 - u0) / parts, dv = (v1 - v0) / parts;
            for (int i = 0; i < 60 && du > (u1 - u0) * 1e-4; i++)
            {
                (double U, double V) now = best;
                foreach ((int a, int b) in new[] { (1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1) })
                {
                    (double U, double V) next = (now.U + a * du, now.V + b * dv);
                    best = At(next) > At(best) && On(next) ? next : best;
                }
                if (best == now)
                {
                    du /= 2;
                    dv /= 2;
                }
            }
            return surface.Value(best.U, best.V);
        }
    }

    // The edge of a face nearest a place in it, and where on it, if it is near enough
    private static (Edge Edge, double T)? NearestEdge(Face face, Point3D at, double within)
    {
        const int parts = 16;
        (Edge, double)? nearest = null;
        foreach (Edge edge in face.AllEdges().Where(static e => !e.IsDegenerate))
        {
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), last = curve.LastParameter();
            double best = Enumerable.Range(0, parts + 1).Select(i => first + (last - first) * i / parts).MinBy(t => curve.Value(t).DistanceTo(at));
            for (double step = (last - first) / parts / 2; step > (last - first) * 1e-5; step /= 2)
            {
                best = new[] { best, Math.Max(best - step, first), Math.Min(best + step, last) }.MinBy(t => curve.Value(t).DistanceTo(at));
            }
            if (curve.Value(best).DistanceTo(at) is var far && far <= within)
            {
                (nearest, within) = ((edge, best), far);
            }
        }
        return nearest;
    }

    // Whether a face's outline, from a place on it, goes on out to the old surface and past it without turning back: it is then the end of something
    // that stands out of the old surface as well (a pin in the mouth of a notch), and that place is only where the notch closes
    private static bool ClimbsOut(Face face, Face[] all, Edge edge, double at, Func<Point3D, double> off, double steep)
    {
        const int parts = 32, most = 8;
        // (with the faces of the same surface it may go on in, the far side of where the old surface divided it)
        Edge[] edges = [.. (Basis(Tool.Surface(face)) is { } own ? all.Where(f => Basis(Tool.Surface(f)) is { } its && SameSurface(own, its)) : [face])
                           .SelectMany(static f => f.AllEdges()).Where(static e => !e.IsDegenerate)];
        return Climbs(edge, at, forward: true, 0) || Climbs(edge, at, forward: false, 0);

        bool Climbs(Edge by, double from, bool forward, int count)
        {
            var curve = new EdgeCurveAdaptor(by);
            double end = forward ? curve.LastParameter() : curve.FirstParameter();
            Point3D last = curve.Value(from);
            for (int i = 1; i <= parts; i++)
            {
                Point3D next = curve.Value(from + (end - from) * i / parts);
                double rise = off(last) - off(next), length = last.DistanceTo(next);
                if (rise < steep * length - Tolerances.Linear)
                {
                    return false;
                }
                if (off(next) < -5 * Near)
                {
                    return true;
                }
                last = next;
            }
            if (count == most)
            {
                return false;
            }
            foreach (Edge other in edges.Where(e => !e.IsSame(by)))
            {
                var on = new EdgeCurveAdaptor(other);
                double first = on.FirstParameter(), final = on.LastParameter();
                double reach = 10 * Math.Max(Tolerances.Linear, Tool.Tolerance(by));
                if (on.Value(first).DistanceTo(last) <= reach && Climbs(other, first, forward: true, count + 1)
                    || on.Value(final).DistanceTo(last) <= reach && Climbs(other, final, forward: false, count + 1))
                {
                    return true;
                }
            }
            return false;
        }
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

    // How far out from a plane, or from the side of a cylinder or a cone, a place is, straight along its normal or out from its axis
    private static double Height(Surface surface, Point3D at)
    {
        var round = (ElementarySurface)surface;
        var from = new Vector3D(round.Origin, at);
        Vector3D axis = new(round.Axis.Direction);
        double z = from.Dot(axis);
        return surface is PlaneSurface ? z : (from - axis * z).Magnitude - Math.Abs(surface is ConicalSurface cone ? cone.ReferenceRadius + z * Math.Tan(cone.SemiAngle.Radians) : ((CylindricalSurface)surface).Radius);
    }

    // Whether solid (or what is empty, where the layer is added) goes on beside a wall from a place on it, along the wall's surface to the old one and past it;
    // by a wall no flatter to the old surface than asked, as one all but level with it would lead right off the part
    private static bool LeadsOut(Shape solid, Surface from, bool adds, Point3D p, Surface surface, Face wall, double least = 1e-2)
    {
        const double off = 5 * Near;
        const int steps = 12;
        double step = double.NaN;
        for (int i = 0; i <= steps; i++)
        {
            if (Foot(from, p) is not { } foot || Outward(wall, p) is not { } side)
            {
                return false;
            }
            Vector3D way = new(p, foot);
            double far = way.Magnitude;
            if (i == 0)
            {
                step = far / steps;
            }
            if (far <= Tolerances.Linear)
            {
                return false;
            }
            way /= far;
            Vector3D along = way - side * way.Dot(side);
            if (along.Magnitude < least)
            {
                return false;
            }
            double lean = along.Dot(along);
            // The last a little past the old surface
            double by = i < steps - 1 ? step : i == steps - 1 ? far - off : far + off;
            p += along * (by / lean);
            if (surface is not PlaneSurface)
            {
                var project = new ProjectPointOnSurface(p, surface);
                if (!project.IsDone || project.NbPoints() == 0)
                {
                    return false;
                }
                p = project.NearestPoint();
            }
            if (Outward(wall, p) is not { } now || KeptClassifiers.Decided(solid, p + (adds ? now : -now) * off, Tolerances.Linear) != (adds ? Containment.Out : Containment.In))
            {
                return false;
            }
        }
        return true;
    }

    // Whether something is left that should have gone, told from the result alone, and not by the pieces of the layer (the check of decision
    // 88304): beside each wall that what was added or taken away leaves, followed back to the old surface, the solid it was must go on, and out past
    // that surface. What a draft leaves hanging over a flat neighbour must not lead back to something taken
    private static string? LeftStanding(Shape solid, Shape made, List<Passage> passages, Surface[] to, List<(Face Face, Surface Surface)> stands)
    {
        const double off = 5 * Near;
        foreach ((Surface from, List<Face> faces, Solid[] taken, bool adds) in passages)
        {
            Cancellation.ThrowIfRequested();
            Containment through = adds ? Containment.Out : Containment.In;
            bool Was(Point3D p) => KeptClassifiers.Decided(solid, p, Tolerances.Linear) == through;
            bool Is(Point3D p) => KeptClassifiers.Decided(made, p, Tolerances.Linear) == through;
            foreach (Face wall in made.AllFaces())
            {
                if (Basis(Tool.Surface(wall)) is not { } surface)
                {
                    continue;
                }
                foreach (Point3D p in PointsOf(wall))
                {
                    if (Distance(from, p) <= 2 * off || to.Any(t => Distance(t, p) <= 2 * off) || Outward(wall, p) is not { } outward)
                    {
                        continue;
                    }
                    // A wall that's new: solid either side of it before, and beside what was taken
                    if (!Was(p) || !taken.Any(c => KeptClassifiers.Decided(c, p, Tolerances.Linear) == Containment.On))
                    {
                        break;
                    }
                    Vector3D left = adds ? outward : -outward;
                    if (!Follows(p, surface, wall) && !Edge(p, surface, wall) && !(!adds && Under(p + left * off, left)) && !Straight(p + left * off)
                        && !(stands.Any(b => b.Surface is PlaneSurface && Distance(b.Surface, p) <= Near) && Hangs(p + left * off, left)))
                    {
                        return $"the moved faces would leave a face beside them standing on its own, by {LocalFrame.Said(p, "G6")}";
                    }
                }
            }

            // Whether a place is at the very edge of what goes on out: a step along the wall, half of the way to the old surface, comes to where
            // it does: what lies there is a sliver of one that stays
            bool Edge(Point3D p, Surface surface, Face wall)
            {
                if (Foot(from, p) is not { } foot || Outward(wall, p) is not { } side)
                {
                    return false;
                }
                Vector3D way = new(p, foot), along = way - side * way.Dot(side);
                if (!(along.Magnitude > 1e-2 * way.Magnitude))
                {
                    return false;
                }
                along = along.Normalized();
                Vector3D across = side.Cross(along);
                double by = way.Magnitude / 2;
                return new[] { across, -across, across + along, along - across, across - along, -across - along }.Any(to =>
                    Step(to.Normalized() * (by / 2)) is { } half && Bare(half) && Step(to.Normalized() * by) is { } beside && Bare(beside) && Follows(beside, surface, wall));

                Point3D? Step(Vector3D to) => Place(surface, p + to) is { } at ? surface.Value(at.U, at.V) : null;

                // (the wall may be in pieces yet)
                bool Bare(Point3D at) => made.AllFaces().Any(f => LooseFaces.IsOn(f, at, Tolerances.Linear) == true);
            }

            bool Follows(Point3D p, Surface surface, Face wall) => LeadsOut(solid, from, adds, p, surface, wall);

            bool Straight(Point3D p) => Foot(from, p) is { } foot && new Rays(solid, through).Leaves(p, foot, 2 * off) is null;

            // Whether what lies there leads out past the old surface from further in: a pocket's floor beyond a hole across it, whose solid goes on
            // under the hole
            bool Under(Point3D p, Vector3D away)
            {
                if (Foot(from, p) is not { } foot)
                {
                    return false;
                }
                double way = p.DistanceTo(foot);
                var rays = new Rays(solid, through);
                return new[] { 0.5, 1, 2, 4 }.Any(by => p + away * (by * way) is var deep && rays.Leaves(p, deep, 0) is null && Was(deep) && Straight(deep));
            }

            // Away from what was taken, out of the result: there the solid ended before too. And nowhere on the way is it the solid behind a moved
            // face: that is the moved wall's own, further along, and what lies there is no more than a ledge on it. (Refuses a few that
            // are right, where the way goes on in under the new surface; let by, a ledge passed)
            bool Hangs(Point3D p, Vector3D away)
            {
                double reach = 2 * made.BoundsOrThrow(optimal: false).Size.Magnitude;
                var line = new ShapeIntersector();
                line.Load(made, Tolerances.Linear);
                line.Perform(new Line3D(p, new Direction3D(away)), 0, reach);
                for (int i = 1; line.IsDone && i <= line.PntCount; i++)
                {
                    Point3D after = p + away * (line.WParameter(i) + off);
                    if (!Is(after))
                    {
                        var rays = new Rays(solid, through);
                        return !Was(after) && !Enumerable.Range(1, 11).Select(k => p + away * (line.WParameter(i) * k / 12))
                                                         .Any(q => Foot(from, q) is { } foot && rays.Leaves(q, foot, 2 * off) is { } ending && faces.Any(f => f.IsSame(ending)));
                    }
                }
                return false;
            }
        }
        return null;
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
    private static IEnumerable<Point3D> PointsOf(Face face)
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
            if (LooseFaces.IsOn(face, p, Tolerances.Linear) == true)
            {
                found++;
                yield return p;
            }
        }
        if (found == 0 && PointOf(face) is { } one)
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

    // The solid with what the faces swept added or taken away, and merged with the faces it carries on; checked
    private static Outcome Made(Shape solid, List<Swept> swept, List<(IReadOnlyList<Face> Faces, Surface From, Surface To)> moved, Expects expected)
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
            // Of several faces moved as one, each is where points of what was made come straight from it: what comes from none is no one's. One with no part in
            // any closes up between its neighbours carried on (a land between two slots that widen outwards), and the history has it gone
            (IReadOnlyList<Face> faces, Surface from, Surface to) = moved[i];
            List<Shape>[] images = [.. faces.Select(_ => faces.Count == 1 ? there[i] : [])];
            if (faces.Count > 1)
            {
                // (and the other way, where one of the two is far the wider)
                Point3D[][] over = [.. faces.Select(f => PointsOf(f).Select(p => Place(to, p) is { } q ? to.Value(q.U, q.V) : (Point3D?)null).OfType<Point3D>().ToArray())];
                foreach (Shape image in there[i])
                {
                    Point3D[] feet = [.. PointsOf(ShapeCasts.Face(image)).Select(p => Foot(from, p)).OfType<Point3D>()];
                    for (int k = 0; k < faces.Count; k++)
                    {
                        if (feet.Any(foot => LooseFaces.IsOn(faces[k], foot, Tolerances.Linear) == true) || over[k].Any(p => LooseFaces.IsOn(ShapeCasts.Face(image), p, Tolerances.Linear) == true))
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
        return new Outcome(solids[0], history, null, made);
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
        if (On(one) || faces.SelectMany(PointsOf).Any(p => LooseFaces.IsOn(piece, p, Tolerances.Linear) == true && On(p)))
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
