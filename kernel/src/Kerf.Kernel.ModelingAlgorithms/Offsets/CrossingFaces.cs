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
/// <para>Two faces of one solid (or of one shell that is in none) are asked where at least one of them isn't one of the inputs' faces,
/// their boxes meet, they share no corner, no flat face of the two has the other all on one side, and they aren't two round
/// faces about one axis that keep apart (<see cref="RoundFace"/>). Most results have few such pairs or none; then, if no two that share a
/// corner were passed over either, nothing crosses, proved. The faces of those that are left are meshed coarsely. Where the meshes of two cross,
/// a point on both surfaces is sought from there (Newton's method); one that lies inside both faces, where they aren't parallel, is a
/// crossing, whatever the meshes say. Two with none are meshed five times finer and asked again, and if none is found then either, they
/// lie closer than the mesh tells and don't cross.</para>
/// <para>So a crossing shallower than the coarse mesh is from its faces can be missed, and passing is sampled, not proved. Solids of one
/// result that go through each other aren't looked for: an operation may be asked for them (a pattern whose copies overlap), and the
/// Booleans look for themselves. Two faces that share a corner aren't asked: near it their meshes always meet. Where two were passed over
/// so that no plane tells apart, nothing is said to be proved.</para>
/// <para>The work is counted, not timed, so the same shape gives the same answer on any machine: past the budget the check is
/// undecided, and says so.</para>
/// </remarks>
internal static class CrossingFaces
{
    // The coarse mesh's distance from its faces, as a share of the result's size, and how much finer the second look is
    private const double Coarse = 5e-3, Finer = 0.2;

    // The most of each kind of work: pairs of boxes compared, pairs left to mesh, triangles meshed (some to start with and a
    // share for each face: right ones take far fewer, and a bad one could take seconds), pairs of triangles, and places of a
    // pair a common point is sought from
    private const int MostBoxPairs = 20_000_000, MostPairs = 50_000, MostTriangles = 100_000, TrianglesFirst = 30_000, TrianglesEach = 500, MostTrianglePairs = 50_000_000, MostSeeds = 24;

    /// <summary>The least sine of the angle two faces cross at: under it they may only touch.</summary>
    internal const double LeastCrossing = 1e-2;

    // Boxes this near meet; a face no further than this past a plane is on the one side of it
    private const double Gap = 1e-6;

    /// <summary>What was found: the outcome, how it was decided, why not where it wasn't (or what wasn't asked, where it passed), the two
    /// faces that cross and where, whether they bound a solid, and whose the crossing is.</summary>
    internal readonly record struct Found(CheckOutcome Outcome, FigureBasis? Basis, string Reason, Shape A, Shape B, Point3D At, bool InSolid = false,
                                          CrossingFrom From = CrossingFrom.Operation);

    // Two faces, by their places in their group's list, the lower first
    private readonly record struct Two(int A, int B);

    // Where the meshes of two faces cross: the middles of the two triangles, on each surface
    internal readonly record struct Seed(Point2D A, Point2D B);

    /// <summary>
    /// Looks at the faces of <paramref name="shape"/> that aren't among <paramref name="unchanged"/>, and asks <paramref name="inherited"/> whose
    /// each crossing found is: one the operation made is wanted, so one it was given doesn't end the search.
    /// </summary>
    internal static Found Check(Shape shape, HashSet<Shape> unchanged, InheritedCrossings inherited, CancellationToken cancellationToken)
    {
        // As drawn, near the origin, as the validity check looks: the faces' places in the shape are the same in both
        Validity.DrawnShape drawn = Validity.Drawn(shape);
        using LocalFrame.Scope? inUse = drawn.Frame?.Use();
        FigureBasis basis = FigureBasis.Proved;
        string? undecided = null;
        Found? theirs = null;
        long boxPairs = 0;
        int solids = 0;
        foreach ((List<(Shape Face, bool Changed)> group, bool solid) in Groups(shape, drawn.Shape, unchanged))
        {
            solids += solid ? 1 : 0;
            if (!group.Any(static f => f.Changed))
            {
                continue;
            }
            Found found;
            try
            {
                found = OfGroup(group, Whose, ref boxPairs, cancellationToken);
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
        string left = (basis == FigureBasis.AtLeast, solids > 1) switch
        {
            (true, true) => "faces that share a corner weren't asked, nor its solids of each other",
            (true, false) => "faces that share a corner weren't asked",
            (false, true) => "its solids weren't asked of each other",
            _ => "",
        };
        return undecided is null ? new Found(CheckOutcome.Passed, basis, left, default, default, default) : Undecided(undecided);

        CrossingFrom Whose(Shape a, Shape b, Point3D at, Point2D p, Point2D q, double size) =>
            inherited.Of(drawn.Back(a), drawn.Back(b), drawn.ToGiven.Transform * at, p, q, size);
    }

    // Whose a crossing is: the two faces, the place, its parameters on each, and the size of what they bound
    private delegate CrossingFrom Origin(Shape a, Shape b, Point3D at, Point2D p, Point2D q, double size);

    private static Found Undecided(string why) => new(CheckOutcome.Undecided, null, why, default, default, default);

    // The faces that bound one thing together, each solid's and each shell's that is in no solid, as drawn, and whether each changed
    private static IEnumerable<(List<(Shape Face, bool Changed)> Faces, bool Solid)> Groups(Shape given, Shape drawn, HashSet<Shape> unchanged)
    {
        foreach ((ShapeKind kind, ShapeKind avoid) in new[] { (ShapeKind.Solid, ShapeKind.Shape), (ShapeKind.Shell, ShapeKind.Solid) })
        {
            var seen = new HashSet<Shape>(ShapeComparer.Same);
            var alike = new Explorer(drawn, kind, avoid);
            for (var all = new Explorer(given, kind, avoid); all.More(); all.Next(), alike.Next())
            {
                if (!seen.Add(all.Current()))
                {
                    continue;
                }
                var faces = new List<(Shape, bool)>();
                var held = new HashSet<Shape>(ShapeComparer.Same);
                var its = new Explorer(alike.Current(), ShapeKind.Face);
                for (var own = new Explorer(all.Current(), ShapeKind.Face); own.More(); own.Next(), its.Next())
                {
                    if (held.Add(own.Current()))
                    {
                        faces.Add((its.Current(), !unchanged.Contains(own.Current())));
                    }
                }
                yield return (faces, kind == ShapeKind.Solid);
            }
        }
    }

    private static Found OfGroup(List<(Shape Face, bool Changed)> faces, Origin whose, ref long boxPairs, CancellationToken cancellationToken)
    {
        int n = faces.Count;
        var boxes = new BoundingBox[n];
        BoundingBox whole = BoundingBox.Empty;
        for (int i = 0; i < n; i++)
        {
            boxes[i] = faces[i].Face.BoundsOrThrow(optimal: false);
            whole = whole.Union(boxes[i]);
        }
        cancellationToken.ThrowIfCancellationRequested();
        int[] order = [.. Enumerable.Range(0, n).Where(i => !boxes[i].IsEmpty).OrderBy(i => boxes[i].Minimum.X)];
        var corners = new HashSet<Shape>?[n];
        var planes = new (bool Read, Plane3D? Plane)[n];
        var rounds = new (bool Read, RoundFace? Round)[n];
        var pairs = new HashSet<Two>();
        // Whether two that share a corner were passed over, though they could cross elsewhere
        bool passedOver = false;
        for (int x = 0; x < order.Length; x++)
        {
            int i = order[x];
            for (int y = x + 1; y < order.Length && boxes[order[y]].Minimum.X <= boxes[i].Maximum.X + Gap; y++)
            {
                if (++boxPairs > MostBoxPairs)
                {
                    return Undecided("it has too many faces beside each other to look at every pair");
                }
                int j = order[y];
                if (!faces[i].Changed && !faces[j].Changed || !Meet(boxes[i], boxes[j]))
                {
                    continue;
                }
                if (Corners(i).Overlaps(Corners(j)))
                {
                    passedOver = passedOver || !Beside(i, boxes[j]) && !Beside(j, boxes[i]);
                    continue;
                }
                if (Beside(i, boxes[j]) || Beside(j, boxes[i]) || Round(i) is { } round && Round(j) is { } other && round.IsClearOf(other))
                {
                    continue;
                }
                pairs.Add(new Two(Math.Min(i, j), Math.Max(i, j)));
                if (pairs.Count > MostPairs)
                {
                    return Undecided("too many pairs of its faces lie close together to look at each");
                }
            }
        }
        if (pairs.Count == 0)
        {
            // Proof: CrossingFaces.Beside, and RoundFace.IsClearOf: every pair whose boxes meet lies on two sides of a plane, or about one axis apart
            return new Found(CheckOutcome.Passed, passedOver ? FigureBasis.AtLeast : FigureBasis.Proved, "", default, default, default);
        }
        double size = whole.Minimum.DistanceTo(whole.Maximum);
        string? why = null;
        Found? theirs = null;
        foreach (double deflection in new[] { Coarse * size, Coarse * Finer * size })
        {
            Dictionary<Two, List<Seed>> near = Near(faces, pairs, deflection, cancellationToken, out string? stopped);
            why ??= stopped;
            pairs.Clear();
            foreach ((Two pair, List<Seed> seeds) in near.OrderBy(static n => (n.Key.A, n.Key.B)))
            {
                cancellationToken.ThrowIfCancellationRequested();
                Shape a = faces[pair.A].Face, b = faces[pair.B].Face;
                switch (Common((Face)a, (Face)b, seeds, size, whose, out Point3D at, out CrossingFrom from))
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

        RoundFace? Round(int i)
        {
            if (!rounds[i].Read)
            {
                rounds[i] = (true, RoundFace.Of((Face)faces[i].Face));
            }
            return rounds[i].Round;
        }

        HashSet<Shape> Corners(int i) => corners[i] ??= new HashSet<Shape>(((Face)faces[i].Face).AllVertices().Select(static v => (Shape)v), ShapeComparer.Same);

        // Whether a flat face has the whole of a box on one side of it
        bool Beside(int flat, in BoundingBox box)
        {
            if (!planes[flat].Read)
            {
                var surface = new FaceSurfaceAdaptor((Face)faces[flat].Face);
                planes[flat] = (true, surface.GetType() == SurfaceKind.Plane ? surface.Plane() : null);
            }
            if (planes[flat].Plane is not { } plane)
            {
                return false;
            }
            var normal = new Vector3D(plane.CoordinateSystem.ZDirection);
            Vector3D half = 0.5 * new Vector3D(box.Minimum, box.Maximum);
            double off = Math.Abs(new Vector3D(plane.Origin, box.Minimum + half).Dot(normal));
            return off + Gap >= Math.Abs(half.X * normal.X) + Math.Abs(half.Y * normal.Y) + Math.Abs(half.Z * normal.Z);
        }
    }

    private static bool Meet(in BoundingBox a, in BoundingBox b) =>
        a.Minimum.X <= b.Maximum.X + Gap && b.Minimum.X <= a.Maximum.X + Gap && a.Minimum.Y <= b.Maximum.Y + Gap && b.Minimum.Y <= a.Maximum.Y + Gap
        && a.Minimum.Z <= b.Maximum.Z + Gap && b.Minimum.Z <= a.Maximum.Z + Gap;

    // How two faces lie at the points their surfaces share near where their meshes cross, and whose the crossing is: the operation's if any is
    private static MovedFacesMeet.Meeting Common(Face a, Face b, List<Seed> seeds, double size, Origin whose, out Point3D at, out CrossingFrom from)
    {
        (at, from) = (default, CrossingFrom.Input);
        var worst = MovedFacesMeet.Meeting.Apart;
        try
        {
            // A point must lie this far inside both faces: near its edges a face may stop at the other, as loosely as they are drawn
            double inside = 10 * Math.Max(Loosest(a), Loosest(b));
            var one = new Side(a, inside);
            var two = new Side(b, inside);
            foreach (Seed seed in seeds)
            {
                if (Shared(one, two, seed, size, out Point2D p, out Point2D q, out Point3D point, out double sine)
                    && one.Holds(p) && two.Holds(q))
                {
                    if (sine >= LeastCrossing)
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

    private static double Loosest(Face face)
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

        internal Side(Face face, double inside)
        {
            Surface = new FaceSurfaceAdaptor(face);
            BrepTools.UVBounds(face, out _u0, out _u1, out _v0, out _v1);
            _classifier = new FClass2d(face, Math.Max(Surface.UResolution(inside), Surface.VResolution(inside)));
        }

        internal FaceSurfaceAdaptor Surface { get; }

        internal bool Holds(Point2D point) => _classifier.Perform(point) == Containment.In;

        internal Point2D Kept(double u, double v) => new(Math.Clamp(u, _u0, _u1), Math.Clamp(v, _v0, _v1));

        /// <summary>Whether two places on the surface are within a distance of each other.</summary>
        internal bool Near(Point2D p, Point2D q, double distance) => Surface.Value(p.X, p.Y).DistanceTo(Surface.Value(q.X, q.Y)) <= distance;

        /// <summary>Where the face's surface comes square under a point, within a distance of it.</summary>
        internal List<Point2D> Feet(Face face, Point3D point, double distance)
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
            return feet;
        }
    }

    /// <summary>A point on both surfaces, by Newton's method from a place: three equations in four unknowns, so each step is the shortest there is.</summary>
    internal static bool Shared(Side one, Side two, Seed seed, double size, out Point2D p, out Point2D q, out Point3D at, out double sine)
    {
        (p, q) = (seed.A, seed.B);
        (at, sine) = (default, 0);
        double close = Math.Max(1e-12 * size, 0.01 * Tolerances.Linear);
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
    private static Dictionary<Two, List<Seed>> Near(List<(Shape Face, bool Changed)> faces, HashSet<Two> pairs, double deflection,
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
        var middles = new List<Point2D>();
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
                    middles.Add(mesh.HasUVNodes ? Middle(mesh.UVNode(a), mesh.UVNode(b), mesh.UVNode(c)) : default);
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
            if (!pairs.Contains(pair) || found.TryGetValue(pair, out List<Seed>? seeds) && seeds.Count == MostSeeds || !MeshCrossings.Touch(shared.Buffer, indices, a, b))
            {
                return false;
            }
            if (seeds is null)
            {
                found[pair] = seeds = [];
            }
            seeds.Add(new Seed(middles[x], middles[y]));
            return false;
        }

        static Point2D Middle(Point2D a, Point2D b, Point2D c) => new((a.X + b.X + c.X) / 3, (a.Y + b.Y + c.Y) / 3);
    }
}
