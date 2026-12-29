// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Meshing;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Whether two faces of a result go through each other where neither the validity check nor the operation looked
/// (decision 88205): the validity check looks at each face by itself.
/// </summary>
/// <remarks>
/// <para>Two faces of one solid (or of one shell that is in none) are asked unless they came as they are from one body of the
/// inputs, where their boxes meet, they share no corner, no flat face of the two has the other all on one side, and a round one isn't clear of the
/// other about its axis (<see cref="RoundFace"/>), and boxes of their pieces, worked out by arithmetic, don't prove them apart (<see cref="FacePieces"/>).
/// Most results have no such pair; then, if nothing was passed over either, nothing
/// crosses, proved. The faces of those that are left are meshed coarsely. Where the meshes of two cross,
/// a point on both surfaces is sought from there (Newton's method); one that lies inside both faces, where they aren't parallel, is a
/// crossing, whatever the meshes say. Two with none are meshed five times finer and asked again, and if none is found then either, they
/// lie closer than the mesh tells and don't cross.</para>
/// <para>So a crossing shallower than the coarse mesh is from its faces can be missed, and passing is sampled, not proved. Solids of one
/// result that go through each other aren't looked for: an operation may be asked for them (a pattern whose copies overlap), and the
/// Booleans look for themselves. Two faces that share a corner aren't asked: near it their meshes always meet. Where two were passed over that
/// no plane tells apart, or a face could cross itself, nothing is said to be proved, and what was left out is said (<see cref="Left"/>).</para>
/// <para>The work is counted, not timed, so the same shape gives the same answer on any machine: past the budget the check is
/// undecided, and says so.</para>
/// </remarks>
internal static class CrossingFaces
{
    // The coarse mesh's distance from its faces, as a share of the result's size, and how much finer the second look is
    private const double Coarse = 5e-3, Finer = 0.2;

    // How many times the looseness of their loosest edge two faces must go past each other to be said to cross, and a common point lie inside both
    internal const double Past = 10;

    // The most of each kind of work: pairs of boxes compared, pairs left to mesh, triangles meshed (some to start with and a
    // share for each face: right ones take far fewer, and a bad one could take seconds), pairs of triangles, and places of a
    // pair a common point is sought from
    private const int MostBoxPairs = 20_000_000, MostPairs = 50_000, MostTriangles = 100_000, TrianglesFirst = 30_000, TrianglesEach = 500, MostTrianglePairs = 50_000_000, MostSeeds = 24;

    // The most pairs of pieces of faces compared before faces are meshed instead
    private const long MostPieces = 2_000_000;

    // The most faces of a body that came as it is that are looked at to say whether any were left out
    private const int MostGivenAsked = 64;

    /// <summary>The least sine of the angle two faces cross at: under it they may only touch.</summary>
    internal const double LeastCrossing = 1e-2;

    // A larger box is of a face drawn with no end to it, not of a part
    private const double MostSize = 1e9;

    // Boxes this near meet; a face no further than this past a plane is on the one side of it
    private const double Gap = 1e-6;

    /// <summary>What was found: the outcome, how it was decided, why not where it wasn't (or what wasn't asked, where it passed), the two
    /// faces that cross and where, whether they bound a solid, and whose the crossing is.</summary>
    internal readonly record struct Found(CheckOutcome Outcome, FigureBasis? Basis, string Reason, Shape A, Shape B, Point3D At, bool InSolid = false,
                                          CrossingFrom From = CrossingFrom.Operation);

    // Two faces, by their places in their group's list, the lower first
    private readonly record struct Two(int A, int B);

    /// <summary>Where the meshes of two faces cross: the middle of the piece two triangles share, on each surface, and its length.</summary>
    internal readonly record struct Seed(Point2D A, Point2D B, double Length);

    /// <summary>Every crossing found between the faces of one body: the two faces, the place and its parameters on each, at as many places of each two as were
    /// looked from; the places where it couldn't be told; and whether every pair was looked at.</summary>
    internal sealed class Listing
    {
        internal readonly record struct Crossing(Shape A, Shape B, Point3D At, Point2D P, Point2D Q);

        internal List<Crossing> Found { get; } = [];
        internal List<Point3D> Doubts { get; } = [];
        internal bool Whole { get; set; } = true;
    }

    /// <summary>Lists the crossings of a body's faces as they are, looked for as those of a result are, and once more five times finer.</summary>
    internal static Listing All(List<Shape> faces, CancellationToken cancellationToken)
    {
        var all = new Listing();
        long boxPairs = 0;
        Left left = Left.None;
        try
        {
            OfGroup([.. faces.Select(static f => (f, Array.Empty<int>(), FaceFacts.Of(f)))], Listed, ref boxPairs, ref left, cancellationToken, all);
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            all.Whole = false;
        }
        return all;

        CrossingFrom Listed(Shape a, Shape b, Point3D at, Point2D p, Point2D q, double size)
        {
            all.Found.Add(new Listing.Crossing(a, b, at, p, q));
            return CrossingFrom.Input;
        }
    }

    // What wasn't asked of a result that passed
    [Flags]
    private enum Left
    {
        None = 0,
        Neighbours = 1,
        AsGiven = 2,
        Itself = 4,
    }

    /// <summary>
    /// Looks at the faces of <paramref name="shape"/>, but at no two that <paramref name="inherited"/> knows from one body of the inputs, and asks
    /// it whose each crossing found is: one the operation made is wanted, so one it was given doesn't end the search.
    /// </summary>
    internal static Found Check(Shape shape, InheritedCrossings inherited, CancellationToken cancellationToken)
    {
        // As drawn, near the origin, as the validity check looks: the faces' places in the shape are the same in both
        Validity.DrawnShape drawn = Validity.Drawn(shape);
        using LocalFrame.Scope? inUse = drawn.Frame?.Use();
        // Proof: CrossingFaces.Beside, RoundFace.IsClearOf, and FacePieces.IsClearOf: until a pair is told apart only by its meshes, or left out
        FigureBasis basis = FigureBasis.Proved;
        Left left = Left.None;
        string? undecided = null;
        Found? theirs = null;
        long boxPairs = 0;
        int bodies = 0;
        bool inSolid = false;
        foreach ((List<(Shape Face, int[] From, FaceFacts Facts)> group, bool solid) in Groups(shape, drawn, inherited))
        {
            bodies++;
            inSolid = solid;
            if (group.Exists(static f => f.Facts.MayCrossItself))
            {
                left |= Left.Itself;
            }
            if (group.Count > MostGivenAsked && group.Select(static f => f.From).Aggregate(static (all, own) => [.. all.Intersect(own)]).Length > 0)
            {
                // A large body that came as it is
                left |= Left.AsGiven;
                continue;
            }
            Found found;
            try
            {
                found = OfGroup(group, Whose, ref boxPairs, ref left, cancellationToken);
            }
            catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
            {
                found = Undecided("one of its faces couldn't be measured to look");
            }
            if (found.Outcome == CheckOutcome.Failed)
            {
                found = found with { A = drawn.Back(found.A), B = drawn.Back(found.B), At = drawn.ToGiven.Transform * found.At, InSolid = solid };
                if (found.From == CrossingFrom.Operation)
                {
                    return found;
                }
                if (theirs is not { } had || found.From < had.From)
                {
                    theirs = found;
                }
                continue;
            }
            if (found.Outcome == CheckOutcome.Undecided)
            {
                undecided ??= found.Reason;
            }
            else if (found.Basis == FigureBasis.AtLeast)
            {
                basis = FigureBasis.AtLeast;
            }
        }
        if (theirs is { } was)
        {
            return was;
        }
        var notes = new List<string>();
        if (left.HasFlag(Left.Neighbours))
        {
            notes.Add("faces that share a corner weren't asked of each other");
        }
        if (left.HasFlag(Left.AsGiven))
        {
            notes.Add("faces it was given weren't asked of each other again");
        }
        if (left.HasFlag(Left.Itself))
        {
            notes.Add("a free-form face wasn't asked whether it crosses itself");
        }
        if (bodies > 1)
        {
            notes.Add("its bodies weren't asked of each other");
        }
        basis = left == Left.None ? basis : FigureBasis.AtLeast;
        return undecided is null ? new Found(CheckOutcome.Passed, basis, string.Join("; ", notes), default, default, default) : Undecided(undecided);

        CrossingFrom Whose(Shape a, Shape b, Point3D at, Point2D p, Point2D q, double size) =>
            inherited.Of(drawn.Back(a), drawn.Back(b), drawn.ToGiven.Transform * at, p, q, size, inSolid);
    }

    // Whose a crossing is: the two faces, the place, its parameters on each, and the size of what they bound
    private delegate CrossingFrom Origin(Shape a, Shape b, Point3D at, Point2D p, Point2D q, double size);

    private static Found Undecided(string why) => new(CheckOutcome.Undecided, null, why, default, default, default);

    // The faces that bound one thing together, each solid's, each shell's that is in no solid and each loose face, as drawn,
    // and which bodies of the inputs each came from as it is
    private static IEnumerable<(List<(Shape Face, int[] From, FaceFacts Facts)> Faces, bool Solid)> Groups(Shape given, Validity.DrawnShape asDrawn, InheritedCrossings inherited)
    {
        // Moved only to be looked at, nothing is kept with the faces
        (Shape drawn, bool keep) = (asDrawn.Shape, asDrawn.Frame is null);
        bool inPlace = drawn.IsSame(given);
        foreach ((ShapeKind kind, ShapeKind avoid) in new[] { (ShapeKind.Solid, ShapeKind.Shape), (ShapeKind.Shell, ShapeKind.Solid), (ShapeKind.Face, ShapeKind.Shell) })
        {
            var seen = new HashSet<Shape>(ShapeComparer.Same);
            var alike = inPlace ? default : new Explorer(drawn, kind, avoid);
            // Whichever way it is held: one held as internal is a body all the same
            for (var all = new Explorer(given, kind, avoid); all.More(); all.Next())
            {
                Shape asLies = inPlace ? all.Current() : Taken(ref alike);
                if (!seen.Add(all.Current()))
                {
                    continue;
                }
                var faces = new List<(Shape, int[], FaceFacts)>();
                var held = new HashSet<Shape>(ShapeComparer.Same);
                var its = inPlace ? default : new Explorer(asLies.Oriented(Orientation.Forward), ShapeKind.Face);
                for (var own = new Explorer(all.Current().Oriented(Orientation.Forward), ShapeKind.Face); own.More(); own.Next())
                {
                    Shape lies = inPlace ? own.Current() : Taken(ref its);
                    // One that bounds nothing may go through anything
                    if (own.Current().Orientation is Orientation.Forward or Orientation.Reversed && held.Add(own.Current()))
                    {
                        faces.Add((lies, inherited.Given.TryGetValue(own.Current(), out (int[] Bodies, bool Loose) from) ? from.Bodies : [], FaceFacts.Of(lies, keep)));
                    }
                }
                yield return (faces, kind == ShapeKind.Solid);
            }
        }

        static Shape Taken(ref Explorer from)
        {
            Shape current = from.Current();
            from.Next();
            return current;
        }
    }

    private static Found OfGroup(List<(Shape Face, int[] From, FaceFacts Facts)> faces, Origin whose, ref long boxPairs, ref Left left, CancellationToken cancellationToken,
                                 Listing? all = null)
    {
        int n = faces.Count;
        var boxes = new BoundingBox[n];
        BoundingBox whole = BoundingBox.Empty;
        for (int i = 0; i < n; i++)
        {
            boxes[i] = faces[i].Facts.Box;
            whole = whole.Union(boxes[i]);
        }
        cancellationToken.ThrowIfCancellationRequested();
        double size = whole.IsEmpty ? 0 : whole.Minimum.DistanceTo(whole.Maximum);
        int[] order = [.. Enumerable.Range(0, n).Where(i => !boxes[i].IsEmpty).OrderBy(i => boxes[i].Minimum.X)];
        var pairs = new HashSet<Two>();
        var pieces = new (bool Read, FacePieces? Pieces)[n];
        long asked = 0;
        for (int x = 0; x < order.Length; x++)
        {
            int i = order[x];
            for (int y = x + 1; y < order.Length && boxes[order[y]].Minimum.X <= boxes[i].Maximum.X + Gap; y++)
            {
                if (++boxPairs > MostBoxPairs)
                {
                    return Stopped("it has too many faces beside each other to look at every pair");
                }
                int j = order[y];
                if (!Meet(boxes[i], boxes[j]))
                {
                    continue;
                }
                Left passes = Given(faces[i].From, faces[j].From) ? Left.AsGiven : faces[i].Facts.SharesCorner(faces[j].Facts) ? Left.Neighbours : Left.None;
                if (passes != Left.None)
                {
                    // Only whether anything was left out is wanted
                    if (!left.HasFlag(passes) && !Apart(i, j))
                    {
                        left |= passes;
                    }
                    continue;
                }
                if (Apart(i, j) || ApartInPieces(i, j))
                {
                    continue;
                }
                pairs.Add(new Two(Math.Min(i, j), Math.Max(i, j)));
                if (pairs.Count > MostPairs)
                {
                    return Stopped("too many pairs of its faces lie close together to look at each");
                }
            }
        }
        if (pairs.Count == 0)
        {
            // Proof: CrossingFaces.Beside, RoundFace.IsClearOf, and FacePieces.IsClearOf: every pair whose boxes meet lies on two sides of a plane, or is apart
            // about an axis or by boxes of its pieces
            return new Found(CheckOutcome.Passed, FigureBasis.Proved, "", default, default, default);
        }
        if (!(size < MostSize))
        {
            // Every distance here goes by it
            return Stopped("one of its faces has no end that is known, or none within 1e9, so there is no size to go by");
        }
        string? why = null;
        Found? theirs = null;
        double[] deflections = [Coarse * size, Coarse * Finer * size, Coarse * Finer * Finer * size];
        // The finest only to list what an input has: too much work there leaves nothing out that was looked for in the result
        for (int look = 0; look < (all is null ? 2 : 3); look++)
        {
            double deflection = deflections[look];
            Dictionary<Two, List<Seed>> near = Near(faces, pairs, deflection, cancellationToken, out string? stopped);
            why ??= stopped;
            if (all is not null && stopped is not null && look < 2)
            {
                all.Whole = false;
            }
            pairs.Clear();
            foreach ((Two pair, List<Seed> seeds) in near.OrderBy(static n => (n.Key.A, n.Key.B)))
            {
                cancellationToken.ThrowIfCancellationRequested();
                Shape a = faces[pair.A].Face, b = faces[pair.B].Face;
                switch (Common((Face)a, (Face)b, seeds, size, whose, all is null, out Point3D at, out CrossingFrom from))
                {
                    case MovedFacesMeet.Meeting.Crossing:
                        var crossing = new Found(CheckOutcome.Failed, FigureBasis.AtLeast, "", a, b, at, From: from);
                        if (from == CrossingFrom.Operation)
                        {
                            return crossing;
                        }
                        if (theirs is not { } had || from < had.From)
                        {
                            theirs = crossing;
                        }
                        break;
                    case MovedFacesMeet.Meeting.Apart:
                        pairs.Add(pair);
                        break;
                    default:
                        all?.Doubts.Add(at);
                        why ??= $"two of its faces come too close together near {LocalFrame.Said(at, "G6")} to tell whether they cross";
                        break;
                }
            }
            if (pairs.Count == 0)
            {
                break;
            }
        }
        return theirs ?? (why is null ? new Found(CheckOutcome.Passed, FigureBasis.AtLeast, "", default, default, default) : Undecided(why));

        Found Stopped(string reason)
        {
            if (all is not null)
            {
                all.Whole = false;
            }
            return Undecided(reason);
        }

        static bool Given(int[] a, int[] b) => a.Length > 0 && b.Length > 0 && a.Intersect(b).Any();

        // Whether two whose boxes meet are proved not to cross
        bool Apart(int i, int j) =>
            Beside(i, j) || Beside(j, i)
            || Round(i) is { } round && (Round(j) is { } other ? round.IsClearOf(other) : Flat(j) is { } flat && round.IsClearOf(flat))
            || Round(i) is null && Round(j) is { } second && Flat(i) is { } first && second.IsClearOf(first);

        // The same by boxes of their pieces, for two that are to be meshed otherwise. Not of two too loose to tell whether they cross, which are said to be so
        bool ApartInPieces(int i, int j)
        {
            if (asked > MostPieces || !(size < MostSize) || Past * Math.Max(faces[i].Facts.Loosest, faces[j].Facts.Loosest) > Coarse * Finer * size)
            {
                return false;
            }
            try
            {
                return Pieces(i) is { } one && Pieces(j) is { } two && one.IsClearOf(two, ref asked);
            }
            catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
            {
                return false;
            }
        }

        FacePieces? Pieces(int i)
        {
            if (!pieces[i].Read)
            {
                pieces[i] = (true, null);
                pieces[i] = (true, FacePieces.Of((Face)faces[i].Face));
            }
            return pieces[i].Pieces;
        }

        FlatFace? Flat(int i) => faces[i].Facts.Flat;

        RoundFace? Round(int i) => faces[i].Facts.Round;

        Plane3D? Plane(int i) => faces[i].Facts.Plane;

        // Whether a flat face has the whole of another on one side of it: its box, or its corners where straight edges bound it in a plane. Of
        // two straight-sided faces of one height, a gear's flanks, one always has the other so unless they cross
        bool Beside(int one, int other)
        {
            if (Plane(one) is not { } plane)
            {
                return false;
            }
            var normal = new Vector3D(plane.CoordinateSystem.ZDirection);
            BoundingBox box = boxes[other];
            Vector3D half = 0.5 * new Vector3D(box.Minimum, box.Maximum);
            double off = Math.Abs(new Vector3D(plane.Origin, box.Minimum + half).Dot(normal));
            if (off + Gap >= Math.Abs(half.X * normal.X) + Math.Abs(half.Y * normal.Y) + Math.Abs(half.Z * normal.Z))
            {
                return true;
            }
            if (Plane(other) is null || Flat(other) is not { StraightSided: true } straight)
            {
                return false;
            }
            (double low, double high) = (double.PositiveInfinity, double.NegativeInfinity);
            foreach (Point3D corner in straight.Corners)
            {
                double at = new Vector3D(plane.Origin, corner).Dot(normal);
                (low, high) = (Math.Min(low, at), Math.Max(high, at));
            }
            return low >= -Gap || high <= Gap;
        }
    }

    private static bool Meet(in BoundingBox a, in BoundingBox b) =>
        a.Minimum.X <= b.Maximum.X + Gap && b.Minimum.X <= a.Maximum.X + Gap && a.Minimum.Y <= b.Maximum.Y + Gap && b.Minimum.Y <= a.Maximum.Y + Gap
        && a.Minimum.Z <= b.Maximum.Z + Gap && b.Minimum.Z <= a.Maximum.Z + Gap;

    // How two faces lie at the points their surfaces share near where their meshes cross, and whose the crossing is: the operation's if any is
    private static MovedFacesMeet.Meeting Common(Face a, Face b, List<Seed> seeds, double size, Origin whose, bool deepOnly, out Point3D at, out CrossingFrom from)
    {
        (at, from) = (default, CrossingFrom.Input);
        var worst = MovedFacesMeet.Meeting.Apart;
        try
        {
            // A point must lie this far inside both faces: near its edges a face may stop at the other, as loosely as they are drawn
            double loosest = Math.Max(Loosest(a), Loosest(b)), inside = Past * loosest;
            var one = new Side(a);
            var two = new Side(b);
            // One further in than that but not ten times leaves it in doubt: a face narrower than twenty times its edges' looseness holds no other
            Point3D? doubt = null;
            foreach (Seed seed in seeds)
            {
                if (!Shared(one, two, seed, size, out Point2D p, out Point2D q, out Point3D point, out double sine))
                {
                    continue;
                }
                if (!one.Holds(p, inside) || !two.Holds(q, inside))
                {
                    if (doubt is null && sine >= LeastCrossing && loosest > Tolerances.Linear && one.Holds(p, loosest) && two.Holds(q, loosest))
                    {
                        doubt = point;
                    }
                }
                else
                {
                    if (sine >= LeastCrossing && deepOnly && !(GoesPast(one, two, p, q, inside) && GoesPast(two, one, q, p, inside)))
                    {
                        // One sunk in the other by about as much as their edges are loose: a Boolean may rightly have left them whole
                        doubt ??= point;
                    }
                    else if (sine >= LeastCrossing)
                    {
                        CrossingFrom its = whose(a, b, point, p, q, size);
                        if (worst != MovedFacesMeet.Meeting.Crossing || its < from)
                        {
                            (worst, at, from) = (MovedFacesMeet.Meeting.Crossing, point, its);
                        }
                        if (from == CrossingFrom.Operation)
                        {
                            return worst;
                        }
                    }
                    else if (worst != MovedFacesMeet.Meeting.Crossing)
                    {
                        (worst, at) = (MovedFacesMeet.Meeting.Touching, point);
                    }
                }
            }
            if (worst == MovedFacesMeet.Meeting.Apart && doubt is { } there)
            {
                at = there;
                return MovedFacesMeet.Meeting.Unknown;
            }
            if (worst == MovedFacesMeet.Meeting.Apart && inside > Coarse * Finer * size)
            {
                // Too loose to have looked
                at = one.Surface.Value(seeds[0].A.X, seeds[0].A.Y);
                return MovedFacesMeet.Meeting.Unknown;
            }
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            return worst == MovedFacesMeet.Meeting.Crossing ? worst : MovedFacesMeet.Meeting.Unknown;
        }
        return worst;
    }

    // Whether a face goes further than a distance past another's surface on both sides of the line they share, followed square to it from a place both ways:
    // until it is so far past, comes back to the other, or ends
    private static bool GoesPast(Side side, Side other, Point2D from, Point2D foot, double distance)
    {
        if (side.Normal(from) is not { } n || other.Normal(foot) is not { } m)
        {
            return false;
        }
        Vector3D line = n.Cross(m);
        return GoesPast(side, other, from, foot, line, 1, distance) && GoesPast(side, other, from, foot, line, -1, distance);
    }

    /// <summary>The same on one side alone of a line the two share: the way is 1 for that of the line crossed with what is square to the face's surface, or -1.</summary>
    internal static bool GoesPast(Side side, Side other, Point2D at, Point2D under, in Vector3D line, int way, double distance)
    {
        double step = distance, before = 0;
        for (int i = 0; i < 200; i++, step *= 1.3)
        {
            if (side.Normal(at) is not { } normal || line.Cross(normal) is var along && !(along.Magnitude > 0))
            {
                return false;
            }
            Point2D next = side.Stepped(at, way * step / along.Magnitude * along);
            if (side.Near(at, next, 0.5 * step) || !side.Has(next))
            {
                return false;
            }
            at = next;
            Point3D here = side.Surface.Value(at.X, at.Y);
            for (int j = 0; j < 8; j++)
            {
                under = other.Stepped(under, new Vector3D(other.Surface.Value(under.X, under.Y), here));
            }
            if (other.Normal(under) is not { } up)
            {
                return false;
            }
            double off = new Vector3D(other.Surface.Value(under.X, under.Y), here).Dot(up);
            if (off * before < 0)
            {
                return false;
            }
            if (Math.Abs(off) > distance)
            {
                return true;
            }
            before = off;
        }
        return false;
    }

    internal static double Loosest(Face face)
    {
        double loosest = Tool.Tolerance(face);
        for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
        {
            loosest = Math.Max(loosest, Tool.Tolerance((Edge)edges.Current()));
        }
        return loosest;
    }

    /// <summary>One of the two faces: its surface, where it runs, and which points lie inside it by some distance.</summary>
    internal sealed class Side
    {
        private readonly FClass2d _classifier;
        private readonly double _u0, _u1, _v0, _v1;

        // How far a parameter goes for a whole turn, where the face goes all the way round; else 0
        private readonly double _uTurn, _vTurn;

        internal Side(Face face)
        {
            Surface = new FaceSurfaceAdaptor(face);
            BrepTools.UVBounds(face, out _u0, out _u1, out _v0, out _v1);
            // No further than the surface goes: a file's edge may be drawn past its end, where it would be carried on to who knows where
            var all = new FaceSurfaceAdaptor(face, false);
            if (!all.IsUPeriodic)
            {
                (_u0, _u1) = Within(_u0, _u1, all.FirstUParameter(), all.LastUParameter());
            }
            if (!all.IsVPeriodic)
            {
                (_v0, _v1) = Within(_v0, _v1, all.FirstVParameter(), all.LastVParameter());
            }
            _uTurn = all.IsUPeriodic && _u1 - _u0 >= all.UPeriod() * (1 - 1e-9) ? all.UPeriod() : 0;
            _vTurn = all.IsVPeriodic && _v1 - _v0 >= all.VPeriod() * (1 - 1e-9) ? all.VPeriod() : 0;
            _classifier = new FClass2d(face, Math.Max(Surface.UResolution(Tolerances.Linear), Surface.VResolution(Tolerances.Linear)));
        }

        private static (double, double) Within(double from, double to, double least, double most) =>
            Math.Max(from, least) < Math.Min(to, most) ? (Math.Max(from, least), Math.Min(to, most)) : (from, to);

        // A parameter of a surface that comes round, as near the middle of a face's as its turns take it
        private static double Turned(double at, double from, double to, double period) => at - period * Math.Round((at - (from + to) / 2) / period);

        internal FaceSurfaceAdaptor Surface { get; }

        /// <summary>Whether a point of the surface is in the face, and those round it at a distance: each way by the surface's own measure there, as a long
        /// face's parameters may run far further for the same step along it than across.</summary>
        internal bool Holds(Point2D point, double inside)
        {
            Surface.D1(point.X, point.Y, out _, out Vector3D du, out Vector3D dv);
            double u = Math.Min(inside / du.Magnitude, _u1 - _u0), v = Math.Min(inside / dv.Magnitude, _v1 - _v0), aslant = Math.Sqrt(0.5);
            foreach ((double x, double y) in (ReadOnlySpan<(double, double)>)[(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1),
                                                                              (aslant, aslant), (-aslant, aslant), (aslant, -aslant), (-aslant, -aslant)])
            {
                if (_classifier.Perform(new Point2D(point.X + x * u, point.Y + y * v)) is Containment.Out or Containment.Unknown)
                {
                    return false;
                }
            }
            return true;
        }

        /// <summary>Whether a point of the surface is in the face.</summary>
        internal bool Has(Point2D point) => _classifier.Perform(point) is not (Containment.Out or Containment.Unknown);

        /// <summary>What is square to the surface at a place, or null where it can't be told (a ball's pole).</summary>
        internal Vector3D? Normal(Point2D at)
        {
            Surface.D1(at.X, at.Y, out _, out Vector3D du, out Vector3D dv);
            Vector3D across = du.Cross(dv);
            return across.Magnitude > 0 ? 1 / across.Magnitude * across : null;
        }

        /// <summary>The parameters nearest these within where the face runs; past the seam of one that goes all the way round, on from its other side.</summary>
        internal Point2D Kept(double u, double v) => new(Kept(u, _u0, _u1, _uTurn), Kept(v, _v0, _v1, _vTurn));

        private static double Kept(double at, double from, double to, double turn) =>
            Math.Clamp(turn > 0 && (at < from || at > to) ? at - turn * Math.Floor((at - from) / turn) : at, from, to);

        /// <summary>Whether two places on the surface are within a distance of each other.</summary>
        internal bool Near(Point2D p, Point2D q, double distance) => Surface.Value(p.X, p.Y).DistanceTo(Surface.Value(q.X, q.Y)) <= distance;

        /// <summary>The place a step along the surface from another, as near as it goes.</summary>
        internal Point2D Stepped(Point2D from, in Vector3D step)
        {
            Surface.D1(from.X, from.Y, out _, out Vector3D du, out Vector3D dv);
            double uu = du.Dot(du), uv = du.Dot(dv), vv = dv.Dot(dv), u = du.Dot(step), v = dv.Dot(step), flat = uu * vv - uv * uv;
            return flat > 0 ? Kept(from.X + (u * vv - v * uv) / flat, from.Y + (v * uu - u * uv) / flat) : from;
        }

        /// <summary>Where the face's surface comes square under a point, within a distance of it; and if <paramref name="beyond"/>, for a point past the
        /// face's end, where it ends.</summary>
        internal List<Point2D> Feet(Face face, Point3D point, double distance, bool beyond)
        {
            var feet = new List<Point2D>();
            var found = new ProjectPointOnSurface(point, Tool.Surface(face)!, _u0, _u1, _v0, _v1);
            for (int i = 1; i <= found.NbPoints(); i++)
            {
                if (found.Distance(i) <= distance)
                {
                    found.Parameters(i, out double u, out double v);
                    feet.Add(Kept(u, v));
                }
            }
            if (beyond && feet.Count == 0)
            {
                found = new ProjectPointOnSurface(point, Tool.Surface(face)!);
                var all = new FaceSurfaceAdaptor(face, false);
                for (int i = 1; i <= found.NbPoints(); i++)
                {
                    found.Parameters(i, out double u, out double v);
                    Point2D end = Kept(all.IsUPeriodic ? Turned(u, _u0, _u1, all.UPeriod()) : u, all.IsVPeriodic ? Turned(v, _v0, _v1, all.VPeriod()) : v);
                    if (Surface.Value(end.X, end.Y).DistanceTo(point) <= distance)
                    {
                        feet.Add(end);
                    }
                }
            }
            return feet;
        }
    }

    /// <summary>A point on both surfaces, by Newton's method from a place: three equations in four unknowns, so each step is the shortest there is.</summary>
    internal static bool Shared(Side one, Side two, Seed seed, double size, out Point2D p, out Point2D q, out Point3D at, out double sine)
    {
        (p, q) = (seed.A, seed.B);
        (at, sine) = (default, 0);
        double close = Math.Clamp(1e-12 * size, 0.01 * Tolerances.Linear, Tolerances.Linear);
        Span<double> g = stackalloc double[9];
        for (int step = 0; step < 25; step++)
        {
            one.Surface.D1(p.X, p.Y, out at, out Vector3D au, out Vector3D av);
            two.Surface.D1(q.X, q.Y, out Point3D other, out Vector3D bu, out Vector3D bv);
            Vector3D n = au.Cross(av), m = bu.Cross(bv);
            double flat = n.Magnitude * m.Magnitude;
            if (!(flat > 0))
            {
                return false;
            }
            sine = n.Cross(m).Magnitude / flat;
            var off = new Vector3D(at, other);
            if (off.Magnitude <= close)
            {
                return true;
            }
            // The step d of the shortest length with J d = off, J's columns au, av, -bu, -bv: d = Jt y, (J Jt) y = off
            g.Clear();
            foreach (Vector3D c in (ReadOnlySpan<Vector3D>)[au, av, bu, bv])
            {
                ReadOnlySpan<double> x = [c.X, c.Y, c.Z];
                for (int i = 0; i < 9; i++)
                {
                    g[i] += x[i / 3] * x[i % 3];
                }
            }
            Vector3D r0 = new(g[0], g[1], g[2]), r1 = new(g[3], g[4], g[5]), r2 = new(g[6], g[7], g[8]);
            double det = r0.Dot(r1.Cross(r2));
            if (!(Math.Abs(det) > 1e-14 * r0.Magnitude * r1.Magnitude * r2.Magnitude))
            {
                return false;
            }
            Vector3D y = (1 / det) * (off.X * r1.Cross(r2) + off.Y * r2.Cross(r0) + off.Z * r0.Cross(r1));
            p = one.Kept(p.X + au.Dot(y), p.Y + av.Dot(y));
            q = two.Kept(q.X - bu.Dot(y), q.Y - bv.Dot(y));
        }
        return false;
    }

    // Which of the pairs' meshes, made to a deflection, cross, and where; and why, if one couldn't be told
    private static Dictionary<Two, List<Seed>> Near(List<(Shape Face, int[] From, FaceFacts Facts)> faces, HashSet<Two> pairs, double deflection,
                                                        CancellationToken cancellationToken, out string? why)
    {
        int[] needed = [.. pairs.SelectMany(static p => new[] { p.A, p.B }).Distinct().Order()];
        var builder = new BrepBuilder();
        var compound = new Compound();
        builder.MakeCompound(ref compound);
        foreach (int i in needed)
        {
            builder.Add(compound, faces[i].Face);
        }
        int most = (int)Math.Min(MostTriangles, TrianglesFirst + (long)TrianglesEach * needed.Length);
        ToolParameters parameters = new MeshOptions { LinearDeflection = Math.Max(deflection, Gap), Parallel = false, MaxTriangles = most }.ToEngine();
        // The mesh is read here and dropped: no shape is written, and no fit it keeps is the result's
        using InexactFits.Scope fits = InexactFits.WatchIsolated();
        try
        {
            (Dictionary<Two, List<Seed>> Crossed, string? Why) read = IncrementalMesh.ReadMeshed((Shape)compound, parameters, target => Read(target, needed, pairs, cancellationToken),
                                                                                          new ProgressRange(), out _);
            why = read.Crossed is null ? "its faces couldn't be meshed to look" : read.Why;
            return read.Crossed ?? [];
        }
        catch (Exception e) when (e is not OperationCanceledException && (ExpectedFailures.Is(e) || Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e) || e is MeshTooLargeException))
        {
            why = "its faces couldn't be meshed to look";
            return [];
        }
    }

    private static (Dictionary<Two, List<Seed>> Crossed, string? Why) Read(Shape meshed, int[] needed, HashSet<Two> pairs, CancellationToken cancellationToken)
    {
        var shared = new SharedPoints(null);
        var triangles = new List<int>();
        var faceOf = new List<int>();
        // The parameters of each triangle's corners
        var on = new List<Point2D>();
        string? why = null;
        int at = 0;
        for (var its = new Iterator(meshed); its.More(); its.Next(), at++)
        {
            var face = (Face)its.Value();
            if (Tool.Triangulation(face, out Placement location) is not { TriangleCount: > 0 } mesh)
            {
                why = "one of its faces couldn't be meshed to look";
                continue;
            }
            int[] ids = shared.Of(face, mesh, location);
            for (int t = 1; t <= mesh.TriangleCount; t++)
            {
                mesh.Triangle(t).Get(out int a, out int b, out int c);
                if (ids[a] != ids[b] && ids[b] != ids[c] && ids[a] != ids[c])
                {
                    triangles.Add(ids[a]);
                    triangles.Add(ids[b]);
                    triangles.Add(ids[c]);
                    faceOf.Add(needed[at]);
                    on.AddRange(mesh.HasUVNodes ? [mesh.UVNode(a), mesh.UVNode(b), mesh.UVNode(c)] : [default, default, default]);
                }
            }
        }
        var found = new Dictionary<Two, List<Seed>>();
        int[] indices = [.. triangles];
        long asked = 0;
        // Each pair is tested as it is considered, so one look over the triangles finds every place wanted
        MeshCrossings.Count(shared.Buffer, indices, 1, out _, cancellationToken, Consider);
        if (asked > MostTrianglePairs)
        {
            why ??= "its faces have too many triangles beside each other to look at every pair";
        }
        return (found, why);

        bool Consider(int a, int b)
        {
            if (faceOf[a] == faceOf[b] || ++asked > MostTrianglePairs)
            {
                return false;
            }
            (int x, int y) = faceOf[a] < faceOf[b] ? (a, b) : (b, a);
            var pair = new Two(faceOf[x], faceOf[y]);
            if (!pairs.Contains(pair) || !MeshCrossings.Touch(shared.Buffer, indices, a, b))
            {
                return false;
            }
            Seed seed = Between(x, y);
            if (!found.TryGetValue(pair, out List<Seed>? seeds))
            {
                found[pair] = seeds = [];
            }
            if (seeds.Count < MostSeeds)
            {
                seeds.Add(seed);
            }
            else if (seeds.MinBy(static s => s.Length) is var least && least.Length < seed.Length)
            {
                // The longest, as those are furthest inside both
                seeds[seeds.IndexOf(least)] = seed;
            }
            return false;
        }

        // The middle of what two triangles share, on each: there two flat faces have a common point at once, and it is inside both, where from the
        // middles of the triangles the common point nearest may be past the edge of a small face
        Seed Between(int x, int y)
        {
            Span<Point3D> ends = stackalloc Point3D[6];
            int count = 0;
            Ends(x, y, ends, ref count);
            Ends(y, x, ends, ref count);
            (int p, int q, double length) = (0, 0, 0.0);
            for (int i = 0; i < count; i++)
            {
                for (int j = i + 1; j < count; j++)
                {
                    double between = ends[i].DistanceTo(ends[j]);
                    if (between > length)
                    {
                        (p, q, length) = (i, j, between);
                    }
                }
            }
            if (count == 0)
            {
                return new Seed(Placed(x, 1.0 / 3, 1.0 / 3), Placed(y, 1.0 / 3, 1.0 / 3), 0);
            }
            Point3D middle = ends[p] + 0.5 * new Vector3D(ends[p], ends[q]);
            (double u, double v) = Within(x, middle);
            (double s, double t) = Within(y, middle);
            return new Seed(Placed(x, u, v), Placed(y, s, t), length);
        }

        // Where the sides of one triangle go through another
        void Ends(int from, int through, Span<Point3D> ends, ref int count)
        {
            Point3D o = Corner(through, 0);
            Vector3D normal = new Vector3D(o, Corner(through, 1)).Cross(new Vector3D(o, Corner(through, 2)));
            for (int i = 0; i < 3; i++)
            {
                Point3D a = Corner(from, i), b = Corner(from, (i + 1) % 3);
                double before = normal.Dot(new Vector3D(o, a)), after = normal.Dot(new Vector3D(o, b));
                if (before == after || before * after > 0)
                {
                    continue;
                }
                Point3D at = a + before / (before - after) * new Vector3D(a, b);
                (double u, double v) = Within(through, at);
                if (u >= -1e-9 && v >= -1e-9 && u + v <= 1 + 1e-9)
                {
                    ends[count++] = at;
                }
            }
        }

        Point3D Corner(int triangle, int i) => shared[indices[3 * triangle + i]];

        // A point of a triangle's plane as shares of its two sides from its first corner
        (double U, double V) Within(int triangle, Point3D point)
        {
            Point3D o = Corner(triangle, 0);
            Vector3D a = new(o, Corner(triangle, 1)), b = new(o, Corner(triangle, 2)), c = new(o, point);
            Vector3D normal = a.Cross(b);
            double square = normal.Dot(normal);
            return square > 0 ? (c.Cross(b).Dot(normal) / square, a.Cross(c).Dot(normal) / square) : (1.0 / 3, 1.0 / 3);
        }

        Point2D Placed(int triangle, double u, double v)
        {
            Point2D o = on[3 * triangle], a = on[3 * triangle + 1], b = on[3 * triangle + 2];
            return new Point2D(o.X + u * (a.X - o.X) + v * (b.X - o.X), o.Y + u * (a.Y - o.Y) + v * (b.Y - o.Y));
        }
    }
}
