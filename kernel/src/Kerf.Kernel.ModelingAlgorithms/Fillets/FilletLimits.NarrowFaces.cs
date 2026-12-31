// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

// Whether the faces beside a chamfer's edges are wide enough for it (lane CRN2, the owner's ruling of 28 December 2026; decisions 89621 on).
//
// The contact is the line on a face that the chamfer should end on, its length from the edge. A face is judged along the edge itself: at each place along
// it, square to it, the way into the face either gets to the contact or leaves the face first. What the contact does beyond the edge's ends doesn't count.
//   - It leaves over the edge that bounds the face at an end of the chamfered edge, and that edge goes on as far as the contact: an acute corner, as a
//     triangle's. The contact ends there, and there is room. Where the chamfer takes the whole of that edge, as one that breaks the corner, the next edge
//     round counts as the end's own if it turns away from the chamfered edge by 45 degrees or more, and so on round. A corner rounded off is asked that of
//     the way the round comes to, as the sharp corner would be of its next edge.
//   - It leaves over another convex edge, and the contact doesn't come back onto the face before the edge's end: the face has run out.
//   - It leaves over one and comes back, as at a hole: the lengths off the face are added up, and where they're more than half of the contact between the
//     edge's two ends, the face has run out. Otherwise the hole's own rule holds (3178, 3189, 3194).
//     A hole whose rim is closed inside the face counts so at the edge's end too, as the contact comes back past the end, and so does one that opens
//     through the side there, where the side goes on beyond it on the same line.
//   - It leaves over a concave edge, where something stands on the face or beside it: the same. Where the chamfered edge is an outside one it's said apart, as no chamfer
//     goes on into that (189602); an inside edge's adds, and what it adds goes on over what stands there, as a post's foot by a pocket's wall.
//   - It leaves onto a face that carries on smoothly: the rules of those stand (1899, 3197, 3199).
// Two chamfers on one face that face each other have run out of room where the one's contact lies in what the other takes; of a convex and a concave edge, where
// the one takes and the other adds, 88712's rule stands. A contact within the tolerance of
// where it would leave is on the face.
//
// All of it is read in one flat frame for each face and edge, a place along the edge and a depth into the face, so that the contact is a line of
// one depth and the way in is a line at one place: a plane's own beside a straight edge, turned about the axis beside a circle, unrolled on a cylinder.
internal static partial class FilletLimits
{
    // Two chamfers on a face are facing where the ways in from them are more than 120 degrees apart; less, and they make a corner, whether or not a
    // short edge lies between them
    private const double Facing = -0.5 - 1e-9;

    // How far an edge next to a corner taken whole turns away from the chamfered edge to count as that corner's own, as Kerf ruled: 45 degrees
    private static readonly double LeastTurnAway = (Math.PI / 4) - 1e-7;

    // How many steps of the length are tried for the most that fits, before the step it fails in is halved
    private const int LimitSteps = 48;

    /// <summary>A chamfer one of whose faces is too narrow for it.</summary>
    /// <param name="Edge">The chamfered edge.</param>
    /// <param name="Face">The face beside it that runs out.</param>
    /// <param name="Spec">Which of the chamfers asked, also where it's on an edge that one runs on to.</param>
    /// <param name="Length">The length asked on that face.</param>
    /// <param name="Limit">The most that length can be; for a chamfer by an angle whose other face runs out, the most its distance can be.</param>
    /// <param name="From">Where along the edge the face starts to run out.</param>
    /// <param name="To">Where that ends.</param>
    /// <param name="Opposite">The chamfered edge it meets, where that's why.</param>
    /// <param name="What">The face, as a message says it.</param>
    /// <param name="Walled">Whether it's an outside edge's chamfer, and the face runs out at a concave edge somewhere, against what stands there.</param>
    /// <param name="PerDistance">For a chamfer by an angle, the length on that face for each unit of its distance; otherwise nought.</param>
    /// <param name="OnReference">Whether the length is the chamfer's first, on its reference face.</param>
    /// <param name="Both">Whether the face on the edge's other side runs out too, at the same place along it.</param>
    /// <param name="Tolerance">The face's and the edge's.</param>
    /// <param name="AllRound">Whether it runs out all the way round a closed edge.</param>
    /// <param name="PocketDepth">Whether the most that fits is the depth of the pocket whose rim the edge is on.</param>
    /// <param name="Over">The edge of the face that the contact leaves it over, as said where no size is; null where it isn't one, as all the way round.</param>
    /// <param name="Inside">Whether the edge is an inside one, whose chamfer adds.</param>
    internal sealed record Narrow(Edge Edge, Face Face, int Spec, double Length, double Limit, Point3D From, Point3D To, Edge? Opposite, string What, bool Walled, double PerDistance, bool OnReference, bool Both, double Tolerance, bool AllRound, bool PocketDepth, string? Over, bool Inside);

    /// <summary>What the faces beside a chamfer's edges have room for.</summary>
    /// <param name="Narrow">The first chamfer a face is too narrow for, with the most that fits; null where all have room.</param>
    /// <param name="Walls">The edges whose chamfer passes through a flat wall between the face beside it and an opening in the other.</param>
    /// <param name="Length">The longest length asked.</param>
    /// <param name="Openings">Where all have room, but one reaches an opening through the side at an end of its edge: the walls it reaches, and whether what is left of one
    /// says the opening was opened, as a flat one does and a round hole's doesn't (decision 3178), nor one beside a chamfer that adds; else null.</param>
    internal sealed record FaceRoom(Narrow? Narrow, Edge[] Walls, double Length, (Face Wall, bool Tells)[]? Openings = null);

    /// <summary>Whether the faces beside the chamfers' edges have room; null where they have, or where this can't tell: an edge that is
    /// neither straight nor a circle, or a face that is no plane, cylinder or cone beside it.</summary>
    internal static FaceRoom? NarrowFaces(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options)
    {
        if (options.Mode != ChamferMode.ByDistances)
        {
            return null;
        }
        try
        {
            var neighbours = new Neighbours(shape);
            List<FaceStrip> strips = Strips(neighbours, specs, RunOn(neighbours, specs) ? AlongChains(shape, neighbours, specs, referenceFaces) : [.. specs.Select((s, i) => (s.Edge, i, referenceFaces[i]))]);
            Edge[] walls = [.. strips.Where(static s => s.ThroughWall()).SelectMany(static s => s.Chart.Edges)];
            if (strips.Count == 0 || FirstOut(strips, static s => s.Asked, slack: true) is not { } found)
            {
                (Face Wall, bool Tells)[] openings = [.. strips.SelectMany(static s => s.Openings())];
                return walls.Length + openings.Length == 0 ? null : new FaceRoom(null, walls, strips.Max(static s => s.Asked), openings.Length == 0 ? null : openings);
            }
            FaceStrip strip = found.Strip;
            double asked = strip.Asked;

            // What is made shorter: every chamfer asked for by the same lengths or angle as this one, by the length its caller gave
            Func<FaceStrip, double, double> shorter = AllOneLength(specs) ? static (_, length) => length
                : (s, length) => !Alike(specs[s.Spec], specs[strip.Spec]) ? s.Asked
                    : strip.PerDistance != 0 ? length / asked * s.Asked
                    : s.OnReference == strip.OnReference || IsSymmetric(specs[strip.Spec]) ? length : s.Asked;
            List<FaceStrip> held = AllOneLength(specs) ? strips : [.. strips.Where(s => s == strip || s == found.Opposite || shorter(s, 0) != s.Asked)]; // its other length may be too much for its own face
            double limit = Most(held, asked, shorter);

            // Given by an angle, what the caller sets is the distance on the reference face
            limit = strip.PerDistance != 0 ? limit / strip.PerDistance : limit;
            var narrow = new Narrow(strip.Chart.EdgeAt((found.From + found.To) / 2), strip.Face, strip.Spec, asked, limit, strip.Chart.OnEdge(found.From), strip.Chart.OnEdge(found.To),
                                    found.Opposite?.Chart.Edge, FaceSaid(neighbours, strip.Face), found.Walled, strip.PerDistance, strip.OnReference, found.Opposite is null && strips.Any(s => RunsOutBeside(s, found)), strip.Tolerance,
                                    strip.Chart.Closed && found.To - found.From >= strip.Chart.Length - strip.Tolerance, found.Walled && strip.PerDistance == 0 && IsPocketDepth(neighbours, strip, limit),
                                    found.Opposite is null && strip.LeavesOver(found.From, found.To) is { } over ? OverSaid(neighbours, strip.Face, over) : null, strip.Concave);
            return new FaceRoom(narrow, walls, strips.Max(static s => s.Asked));
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return null; // nothing is known of the faces then, and the chamfer goes on as it did
        }
    }

    // The edge a contact leaves its face over, with the face beyond it
    private static string OverSaid(Neighbours neighbours, Face face, Edge over)
    {
        Face beyond = neighbours.Faces(over).FirstOrDefault(f => !f.IsSame(face));
        bool named = !beyond.IsDefault && (neighbours.Normal(beyond) is not null || new FaceSurfaceAdaptor(beyond).GetType() is SurfaceKind.Cylinder or SurfaceKind.Cone);
        return $"{Edges([over])}{(named ? $", beside {FaceSaid(neighbours, beyond)}" : "")}";
    }

    // Whether the size is how deep a pocket's flat floor lies under the flat face its rim is in: the edge is in the rim, inside that face, and the wall beside it stands on the floor
    private static bool IsPocketDepth(Neighbours neighbours, FaceStrip wall, double size)
    {
        Edge edge = wall.Chart.Edge;
        if (neighbours.Faces(edge).FirstOrDefault(f => !f.IsSame(wall.Face)) is not { IsDefault: false } top || neighbours.Normal(top) is not { } up || BrepTools.OuterWire(top).AllEdges().Any(e => e.IsSame(edge)))
        {
            return false;
        }
        Vector3D normal = new(up);
        Point3D on = Tool.Pnt(edge.AllVertices()[0]);
        return neighbours.Edges(wall.Face).SelectMany(neighbours.Faces).Any(f => !f.IsSame(top) && neighbours.Normal(f) is { } floor && new Vector3D(floor).Dot(normal) >= 1 - 1e-9
            && Math.Abs(new Vector3D(Tool.Pnt(f.AllVertices()[0]), on).Dot(normal) - size) <= Tolerance);
    }

    // Whether the face on the edge's other side has run out as well somewhere along the stretch where this one has
    private static bool RunsOutBeside(FaceStrip other, RunsOut found)
    {
        FaceChart own = found.Strip.Chart;
        if (other == found.Strip || other.Face.IsSame(found.Strip.Face) || !other.Chart.Edge.IsSame(own.Edge) || other.Out(other.Asked - other.Tolerance) is not { } stretch)
        {
            return false;
        }
        const int places = 48;
        return Enumerable.Range(0, places).Any(k => other.Chart.At(own.OnEdge(found.From + ((found.To - found.From) * (k + 0.5) / places))).Place is var place && place > stretch.From && place < stretch.To);
    }

    private static bool IsSymmetric(EdgeChamfer spec) => spec.Angle is null && (spec.SecondDistance ?? spec.Distance) == spec.Distance;

    // Whether two chamfers are asked for by the same lengths, or length and angle
    private static bool Alike(EdgeChamfer one, EdgeChamfer other) =>
        one.Distance == other.Distance && one.Angle == other.Angle && (one.SecondDistance ?? one.Distance) == (other.SecondDistance ?? other.Distance);

    internal static bool AllOneLength(EdgeChamfer[] specs) => specs.All(s => IsSymmetric(s) && s.Distance == specs[0].Distance);

    /// <summary>The most one length on all these edges can be before a face beside one runs out, where that's less than a bound known already.</summary>
    internal static SizeBound? MostOnFaces(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, double? known)
    {
        if (known is not { } size)
        {
            Point3D[] points = [.. shape.AllVertices().Select(static v => Tool.Pnt(v))];
            size = points.Length == 0 ? 0 : 2 * points.Max(p => p.DistanceTo(points[0]));
        }
        return size > Tolerance && NarrowFaces(shape, [.. specs.Select(s => s with { Distance = size })], referenceFaces, ChamferOptions.Default) is { Narrow: { } narrow }
            && narrow.Limit > Tolerance ? new SizeBound(narrow.Limit, Math.Max(Tolerance, Tool.Tolerance(narrow.Face))) : null;
    }

    /// <summary>The chamfers with the one that a face is too narrow for, and those of the same lengths, made as long as fits; null where nothing does.</summary>
    internal static EdgeChamfer[]? AtLimit(EdgeChamfer[] specs, Narrow narrow)
    {
        if (narrow.Limit <= Tolerance)
        {
            return null;
        }
        if (AllOneLength(specs))
        {
            return [.. specs.Select(s => s with { Distance = narrow.Limit, SecondDistance = null })];
        }
        EdgeChamfer spec = specs[narrow.Spec];
        return [.. specs.Select(s => !Alike(s, spec) ? s
            : IsSymmetric(s) ? s with { Distance = narrow.Limit, SecondDistance = null }
            : s.Angle is not null || narrow.OnReference ? s with { Distance = narrow.Limit } : s with { SecondDistance = narrow.Limit })];
    }

    /// <summary>What a refusal says of a chamfer past a face's end: that the option builds it, or why nothing does.</summary>
    internal enum PastFace
    {
        IsAnOption, MeetsWhatStands, OpensSpace,
    }

    /// <summary>Whether a chamfer that went on past a face's end has cut into a closed space inside the part, or taken one whole.</summary>
    internal static bool OpensSpace(Shape part, Shape made) => made.AllShells().Length < part.AllShells().Length;

    /// <summary>What a refusal says of the most that fits: nothing, as less doesn't build either; the most the face takes; the most another thing leaves, which is less; or a bound,
    /// where whether it builds isn't known.</summary>
    internal enum MostSaid
    {
        None, OfFace, OfOther, Bound, BoundOfOther,
    }

    /// <summary>The radius of the tightest arc beside chamfers of one length, which they can't pass; null where there's none, or they aren't of one length or may pass it.</summary>
    internal static double? TightestArc(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options)
    {
        if (!AllOneLength(specs) || options.TightCorners != TightCorners.Refuse)
        {
            return null;
        }
        try
        {
            var chamfer = new MakeChamfer(shape);
            foreach (EdgeChamfer spec in specs)
            {
                chamfer.Add(1, spec.Edge);
            }
            IReadOnlyList<Bend> bends = Bends(shape, chamfer, specs, referenceFaces, options);
            return bends.Count == 0 ? null : Math.Round(bends.Min(static b => b.Radius), 9);
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return null; // the trial finds what the arc leaves then
        }
    }

    /// <summary>How far under the most that fits, as a share of it, it is tried.</summary>
    internal const double TrialHair = 1e-5;

    /// <summary>The refusal of a chamfer a face is too narrow for, with the most that fits. past: what is said of going on past the face's end.</summary>
    internal static Diagnostic FaceTooNarrow(Narrow narrow, MostSaid said, double most, PastFace past)
    {
        (double value, string own) = SizeSaid(narrow);
        Shape[] at = narrow.Opposite is { } other ? [narrow.Edge, other, narrow.Face] : [narrow.Edge, narrow.Face];
        Diagnostic refused = Diagnostic.Error(FilletDiagnostics.TooLarge,
            $"The chamfer with a length of {value:G6} is too large for {Edges([narrow.Edge])}: "
            + said switch
            {
                MostSaid.OfFace when narrow.PocketDepth => $"the most that fits is a little under {most:G12} (the pocket's depth), where it uses up a face beside the edge.",
                MostSaid.OfFace => $"the most that fits is {most:G12}, where it uses up a face beside the edge.",
                MostSaid.OfOther => $"a face beside the edge is too narrow for it. The most that fits is {most:G12}, for another reason.",
                MostSaid.Bound => $"no more than {most:G12} fits, where it uses up a face beside the edge, and that may not build.",
                MostSaid.BoundOfOther => $"a face beside the edge is too narrow for it. No more than {most:G12} fits, for another reason, and that may not build.",
                _ => "a face beside the edge is too narrow for it.",
            } + $"{own} {Where(narrow)} "
            + (said == MostSaid.None && narrow.Over is { } over ? $"There the chamfer leaves that face over {over}. " : "")
            + (said == MostSaid.None ? "Try a smaller length. " : "")
            + (past == PastFace.MeetsWhatStands ? $"{nameof(ChamferOptions)}.{nameof(ChamferOptions.NarrowFaces)} doesn't help here: an outside edge's chamfer isn't built past a concave edge." : past == PastFace.OpensSpace ? "Past it the chamfer would open a closed space inside the part, and isn't built."
                : $"{(narrow.Inside ? "This holds for an inside edge too. " : "")}{nameof(ChamferOptions)}.{nameof(ChamferOptions.NarrowFaces)} = {nameof(NarrowFaceChamfer.Continue)} builds it as if the face went on, where it can."))
            .WithShapes(at);
        return said == MostSaid.None ? refused : refused.WithValue(said is MostSaid.OfFace or MostSaid.OfOther ? DiagnosticValue.Limit : DiagnosticValue.Bound, most);
    }

    /// <summary>The most the faces beside these edges take, where a size said to fit them all is more than that; null where they have room for it, or the edges' lengths aren't one.</summary>
    internal static double? NarrowestBelow(Shape shape, EdgeChamfer[] specs, Face[] referenceFaces, ChamferOptions options, double size) =>
        AllOneLength(specs) && size < specs[0].Distance && NarrowFaces(shape, [.. specs.Select(s => s with { Distance = size, SecondDistance = null })], referenceFaces, options)?.Narrow is { } narrow && narrow.Limit > Tolerance
            ? narrow.Limit : null;

    /// <summary>What a warning or a refusal says of where a face runs out.</summary>
    internal static string Where(Narrow narrow) => narrow.Opposite is { } other
        ? $"On {narrow.What}, it meets the chamfer of {Edges([other])} from {LocalFrame.Said(narrow.From, Tidy)} to {LocalFrame.Said(narrow.To, Tidy)} along {Edges([narrow.Edge])}."
        : narrow.AllRound ? $"Along {Edges([narrow.Edge])}, {narrow.What} runs out all the way round{(narrow.Walled ? ", against what stands there" : "")}."
        : $"Along {Edges([narrow.Edge])}, {narrow.What} runs out from {LocalFrame.Said(narrow.From, Tidy)} to {LocalFrame.Said(narrow.To, Tidy)}{(narrow.Walled ? ", against what stands there" : "")}.";


    /// <summary>The refusal of a chamfer over an opening through the side at an end of its edge that took whole a face the edge ends at, as the end of a bar left between openings in
    /// both faces beside the edge; null where it didn't. As decision 3609, but whatever way the end leans.</summary>
    internal static Diagnostic? TakesEnd(Shape shape, EdgeChamfer[] specs, ShapeWithHistory<Shape> made)
    {
        var neighbours = new Neighbours(shape);
        Face[] beside = [.. specs.SelectMany(s => neighbours.Faces(s.Edge))];
        foreach (Edge edge in specs.Select(static s => s.Edge))
        {
            if (edge.AllVertices().SelectMany(v => neighbours.Faces(v)).Any(f => !beside.Any(b => b.IsSame(f)) && made.History.IsRemoved(f)))
            {
                return Diagnostic.Error(FilletDiagnostics.TooLarge,
                    $"The chamfer with a length of {specs.First(s => s.Edge.IsSame(edge)).Distance:G6} is too large for {Edges([edge])}: beside an opening through the side there, it would take the whole of a "
                    + "face the edge ends at, and leave nothing of the part's end.").WithShapes(edge);
            }
        }
        return null;
    }

    /// <summary>The chamfer built, with the warnings that a face beside it is too narrow, or where it runs out added to the warning it has, and that it
    /// opens a wall.</summary>
    /// <param name="made">The chamfer built.</param>
    /// <param name="room">What the faces beside the edges asked for have room for.</param>
    /// <param name="inTurn">Whether it was built in steps, whose own warnings of a narrow face name the step's edges and limit: said once, of those asked for (decision 95105).</param>
    internal static Result<ShapeWithHistory<Shape>> Warned(Result<ShapeWithHistory<Shape>> made, FaceRoom room, bool inTurn = false)
    {
        if (made.IsFailure)
        {
            return made;
        }
        List<Diagnostic> said = [.. made.Diagnostics];
        if (room.Narrow is { } narrow)
        {
            if (inTurn)
            {
                said.RemoveAll(static d => d.Code == FilletDiagnostics.PastFaceEnd && !IsPastBoth(d));
            }
            int at = said.FindIndex(static d => d.Code == FilletDiagnostics.PastFaceEnd);
            (double value, string own) = SizeSaid(narrow);
            bool saysBoth = at >= 0 && IsPastBoth(said[at]);
            Diagnostic warning = at >= 0 && own.Length == 0 && (saysBoth || !narrow.Both) ? said[at]
                : saysBoth || narrow.Both ? PastBothWarning([narrow.Edge], value, "chamfer", "length", narrow.Limit, sampled: false)
                : PastFaceEndWarning([narrow.Edge], value, "chamfer", "length", narrow.Limit);
            warning = warning with { Message = $"{warning.Message}{own} {Where(narrow)}" };
            if (at >= 0)
            {
                said[at] = warning;
            }
            else
            {
                said.Add(warning);
            }
        }
        if (room.Walls.Length > 0 && !said.Any(static d => d.Code == FilletDiagnostics.ThroughWall))
        {
            said.Add(ThroughWallWarning(room.Walls, room.Length, "chamfer", "length"));
        }
        return Result<ShapeWithHistory<Shape>>.Success(made.Value, [.. said]);
    }

    // The length asked, in the terms the limit is given in: for a chamfer by an angle its distance, on its reference face. Where it's the other face that runs out, that face's
    // own length and the most it can be are said too
    private static (double Value, string Own) SizeSaid(Narrow narrow) => narrow.PerDistance == 0 || Math.Abs(narrow.PerDistance - 1) <= 1e-12 ? (narrow.Length, "")
        : (narrow.Length / narrow.PerDistance, $" The angle makes that {narrow.Length:G6} on the face that runs out, where the most is {narrow.Limit * narrow.PerDistance:G12}.");

    private static string FaceSaid(Neighbours neighbours, Face face)
    {
        if (neighbours.Normal(face) is { } direction)
        {
            return $"the flat face facing ({Tidy(direction.X)}, {Tidy(direction.Y)}, {Tidy(direction.Z)})";
        }
        var surface = new FaceSurfaceAdaptor(face);
        return surface.GetType() == SurfaceKind.Cylinder ? $"the round face of radius {Tidy(surface.Cylinder().Radius)}" : "the conical face";
    }

    // Whether another edge runs on smoothly from one of these, so that the chamfer follows it: only then are the chains worth finding
    private static bool RunOn(Neighbours neighbours, EdgeChamfer[] specs)
    {
        foreach (EdgeChamfer spec in specs)
        {
            foreach (Vertex vertex in spec.Edge.AllVertices())
            {
                Vector3D? own = null;
                foreach (Edge other in neighbours.Edges(vertex))
                {
                    if (other.IsSame(spec.Edge) || Tool.Degenerated(other))
                    {
                        continue;
                    }
                    own ??= Leaving(spec.Edge, vertex);
                    if (own.Value.Dot(Leaving(other, vertex)) < -WellApart)
                    {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    // The edges asked, and after them those the chamfer runs on to, each with its chain's spec and the face its first length is on
    private static (Edge Edge, int Spec, Face On)[] AlongChains(Shape shape, Neighbours neighbours, EdgeChamfer[] specs, Face[] referenceFaces)
    {
        var maker = new MakeChamfer(shape);
        foreach (EdgeChamfer spec in specs)
        {
            maker.Add(1, spec.Edge);
        }
        List<(Edge Edge, int Spec, Face On)> all = [.. specs.Select((s, i) => (s.Edge, i, referenceFaces[i]))];
        for (int contour = 1; contour <= maker.ContourCount; contour++)
        {
            Edge[] chain = [.. Enumerable.Range(1, maker.NbEdges(contour)).Select(k => maker.Edge(contour, k))];
            (int Spec, Face On)[] sides = SidesAlong(shape, chain, specs, referenceFaces);
            for (int k = 0; k < chain.Length; k++)
            {
                // Where the side can't be told, which length is on which face isn't known
                if (!specs.Any(s => s.Edge.IsSame(chain[k])) && (IsSymmetric(specs[sides[k].Spec]) || neighbours.Faces(chain[k]).Any(f => f.IsSame(sides[k].On))))
                {
                    all.Add((chain[k], sides[k].Spec, sides[k].On));
                }
            }
        }
        return [.. all];
    }

    // The strips the chamfers take of their faces: one for each edge and each face beside it that can be read
    private static List<FaceStrip> Strips(Neighbours neighbours, EdgeChamfer[] specs, (Edge Edge, int Spec, Face On)[] asked)
    {
        var outlines = new Dictionary<Shape, List<FaceEdge>>(ShapeHasher.Instance);
        var sides = new List<ChamferSide>();
        foreach ((Edge edge, int i, Face on) in asked)
        {
            Cancellation.ThrowIfRequested();
            IReadOnlyList<Face> beside = neighbours.Faces(edge);
            if (beside.Count != 2 || Tool.Degenerated(edge))
            {
                continue;
            }
            bool concave = IsConcave(neighbours, edge);
            foreach (Face face in beside)
            {
                bool reference = face.IsSame(on);
                double length = reference ? specs[i].Distance : specs[i].SecondDistance ?? specs[i].Distance, perDistance = 0;
                if (specs[i].Angle?.Radians is { } angle)
                {
                    perDistance = 1;
                    if (!reference)
                    {
                        // The section's triangle, by the sines (3104)
                        if ((Read(neighbours, edge) ?? ReadRim(neighbours, edge) ?? ReadRim(neighbours, edge, arc: true)) is not { } corner || corner.Angle + angle >= Math.PI - 1e-9)
                        {
                            continue;
                        }
                        perDistance = Math.Sin(angle) / Math.Sin(corner.Angle + angle);
                        length *= perDistance;
                    }
                }
                sides.Add(new ChamferSide(i, reference, concave, edge, face, length, perDistance, neighbours.Normal(beside[0].IsSame(face) ? beside[1] : beside[0])));
            }
        }
        var strips = new List<FaceStrip>();
        var grounds = new List<HashSet<Shape>>();
        while (sides.Count > 0)
        {
            ChamferSide side = sides[0];
            sides.RemoveAt(0);

            // Chamfered edges of one face that go on along one line or circle are judged as one, as they'd be if nothing parted them. So are those of flat faces in one plane that
            // a seam parts, over all of these faces. But an inside edge's faces that only meet at a corner of it, as a bar's top on the two sides of a boss as wide as the bar, are two, and
            // each ends there at the bar's side
            var run = new EdgeRun(side.Edge);
            var ground = new HashSet<Shape>(ShapeHasher.Instance) { side.Face };
            while (sides.FindIndex(s => side.GoesOnAs(s, neighbours) && (!side.Concave || ground.Any(f => f.IsSame(s.Face) || Meet(ShapeCasts.Face(f), s.Face))) && run.Add(s.Edge)) is >= 0 and var at)
            {
                ground.Add(sides[at].Face);
                sides.RemoveAt(at);
            }
            if (FaceChart.Of(neighbours, side.Face, run) is { } chart)
            {
                List<FaceEdge> bounds = ground.Count == 1 ? Outline(side.Face)
                    : [.. ground.SelectMany(f => Outline(ShapeCasts.Face(f))).GroupBy(static b => (Shape)b.Edge, ShapeHasher.Instance).Where(static g => g.Count() == 1).Select(static g => g.First())];
                strips.Add(new FaceStrip(side.Spec, side.OnReference, side.Concave, side.Face, chart, side.Length, side.PerDistance, bounds, side.Other));
                foreach (HashSet<Shape> known in grounds.Where(g => g.Overlaps(ground)).ToArray())
                {
                    ground.UnionWith(known);
                    grounds.Remove(known);
                }
                grounds.Add(ground);
            }
        }
        foreach (FaceStrip strip in strips)
        {
            strip.Ground = grounds.FindIndex(g => g.Contains(strip.Face));
        }

        // And those that go on smoothly one from another, as round a plate's rounded corner, are one run, which a hole in the face is counted against
        for (int i = 0; i < strips.Count; i++)
        {
            strips[i].Run = i;
        }
        for (int i = 0; i < strips.Count; i++)
        {
            for (int j = i + 1; j < strips.Count; j++)
            {
                if (strips[i].Run != strips[j].Run && strips[i].GoesOnSmoothly(strips[j]))
                {
                    int gone = strips[j].Run;
                    foreach (FaceStrip strip in strips.Where(s => s.Run == gone))
                    {
                        strip.Run = strips[i].Run;
                    }
                }
            }
        }
        foreach (FaceStrip strip in strips)
        {
            strip.InRun = strips.Exists(s => s != strip && s.Run == strip.Run);
        }
        return strips;

        bool Meet(Face one, Face other) => Outline(one).Any(b => Outline(other).Any(c => c.Edge.IsSame(b.Edge)));

        List<FaceEdge> Outline(Face face)
        {
            if (!outlines.TryGetValue(face, out List<FaceEdge>? bounds))
            {
                outlines[face] = bounds = [.. neighbours.Edges(face).Where(e => !Tool.Degenerated(e) && !Tool.IsClosed(e, face)).Select(e => new FaceEdge(neighbours, face, e))];
            }
            return bounds;
        }
    }

    // One chamfer beside one of its faces. Other: the normal of the face across the edge, where it's flat
    private sealed record ChamferSide(int Spec, bool OnReference, bool Concave, Edge Edge, Face Face, double Length, double PerDistance, Direction3D? Other)
    {
        public bool GoesOnAs(ChamferSide next, Neighbours neighbours) => Concave == next.Concave
            && (Face.IsSame(next.Face) || (neighbours.Normal(Face) is { } here && neighbours.Normal(next.Face) is { } there && new Vector3D(here).Dot(new Vector3D(there)) > 1 - 1e-12))
            && Math.Abs(Length - next.Length) <= 1e-12 * Length && Math.Abs(PerDistance - next.PerDistance) <= 1e-12
            && (Other is { } one ? next.Other is { } two && new Vector3D(one).Dot(new Vector3D(two)) > 1 - 1e-12 : next.Other is null);
    }

    // Edges end to end along one line or circle, with where each starts from the first one's start, along it
    private sealed class EdgeRun
    {
        private readonly EdgeCurveAdaptor _curve;
        private Vertex _start, _end;

        public EdgeRun(Edge edge)
        {
            _curve = new EdgeCurveAdaptor(edge);
            (_start, _end, After) = Ends(edge, reversed: false);
            Pieces.Add((edge, 0));
        }

        public List<(Edge Edge, double From)> Pieces { get; } = [];

        // The run goes from here to there, from the first edge's start
        public double Before { get; private set; }

        public double After { get; private set; }

        public Vertex[] AtEnds => [_start, _end];

        // Takes an edge in at one of the ends, if it goes on from there
        public bool Add(Edge edge)
        {
            var next = new EdgeCurveAdaptor(edge);
            if (_start.IsSame(_end) || next.GetType() != _curve.GetType() || !(_curve.GetType() == CurveKind.Line ? OnLine(edge) : _curve.GetType() == CurveKind.Circle && SameCircle(next)))
            {
                return false;
            }
            bool reversed = _curve.GetType() == CurveKind.Line ? new Vector3D(next.Line().Direction).Dot(new Vector3D(_curve.Line().Direction)) < 0
                : new Vector3D(next.Circle().Axis.Direction).Dot(new Vector3D(_curve.Circle().Axis.Direction)) < 0;
            (Vertex start, Vertex end, double length) = Ends(edge, reversed);
            if (start.IsSame(_end))
            {
                Pieces.Add((edge, After));
                (_end, After) = (end, After + length);
                return true;
            }
            if (end.IsSame(_start))
            {
                (_start, Before) = (start, Before - length);
                Pieces.Add((edge, Before));
                return true;
            }
            return false;
        }

        private bool OnLine(Edge edge)
        {
            Line3D line = _curve.Line();
            return edge.AllVertices().All(v => line.DistanceTo(Tool.Pnt(v)) <= 10 * Math.Max(Tolerance, Tool.Tolerance(v)));
        }

        private bool SameCircle(EdgeCurveAdaptor next)
        {
            Circle3D one = _curve.Circle(), two = next.Circle();
            return one.Origin.DistanceTo(two.Origin) <= 10 * Tolerance && Math.Abs(one.Radius - two.Radius) <= 10 * Tolerance
                   && new Vector3D(one.Axis.Direction).Cross(new Vector3D(two.Axis.Direction)).Magnitude <= 1e-9;
        }

        private static (Vertex Start, Vertex End, double Length) Ends(Edge edge, bool reversed)
        {
            var curve = new EdgeCurveAdaptor(edge);
            Point3D from = curve.Value(curve.FirstParameter()), to = curve.Value(curve.LastParameter());
            Vertex[] ends = [.. edge.AllVertices()];
            Vertex start = ends.MinBy(v => Tool.Pnt(v).DistanceTo(from)), end = ends.MinBy(v => Tool.Pnt(v).DistanceTo(to));
            double length = curve.GetType() == CurveKind.Circle ? (curve.LastParameter() - curve.FirstParameter()) * curve.Circle().Radius : from.DistanceTo(to);
            return reversed ? (end, start, length) : (start, end, length);
        }
    }

    // How long the contact beside an edge is, and how much of it is off the face, from where to where
    private readonly record struct OffFace(double Contact, double Off, double From, double To, bool Walled);

    // One place where a face is too narrow
    private readonly record struct RunsOut(FaceStrip Strip, double From, double To, FaceStrip? Opposite, bool Walled);

    // The first strip that hasn't room at these lengths. slack: a length within the tolerance of the most that fits is taken as fitting
    private static RunsOut? FirstOut(List<FaceStrip> strips, Func<FaceStrip, double> lengthOf, bool slack)
    {
        RunsOut? first = null;
        var counts = new List<(FaceStrip Strip, OffFace Count)>();
        foreach (FaceStrip strip in strips)
        {
            if (strip.Out(lengthOf(strip) - (slack ? strip.Tolerance : 0), out OffFace count) is { } stretch)
            {
                // One against a wall is refused whatever is asked, so it's said before another; for the most that fits either will do
                first = first is null || stretch.Walled ? new RunsOut(strip, stretch.From, stretch.To, null, stretch.Walled) : first;
                if (stretch.Walled || !slack)
                {
                    return first;
                }
            }
            if (strip.InRun)
            {
                counts.Add((strip, count));
            }
        }

        // A hole, over the whole run
        foreach (IGrouping<int, (FaceStrip Strip, OffFace Count)> run in counts.GroupBy(static c => c.Strip.Run))
        {
            if (first is null && run.Sum(static c => c.Count.Off) > (run.Sum(static c => c.Count.Contact) / 2) + Tolerance)
            {
                (FaceStrip most, OffFace count) = run.MaxBy(static c => c.Count.Off);
                first = new RunsOut(most, count.From, count.To, null, count.Walled);
            }
        }
        if (first is not null)
        {
            return first;
        }
        foreach (IGrouping<int, FaceStrip> on in strips.GroupBy(static s => s.Ground))
        {
            FaceStrip[] own = [.. on];
            double Length(FaceStrip strip) => lengthOf(strip) - (slack ? strip.Tolerance : 0);
            for (int i = 0; i < own.Length; i++)
            {
                for (int j = 0; j < own.Length; j++)
                {
                    if (i != j && own[i].Meets(own[j], own, Length) is { } stretch)
                    {
                        return new RunsOut(own[i], stretch.From, stretch.To, own[j], false);
                    }
                }
            }
        }
        return null;
    }

    // The largest length up to the one asked, joined to the sizes below it, at which all have room: by steps and the depths of the faces' corners, and
    // then the first step it fails in, halved
    private static double Most(List<FaceStrip> strips, double asked, Func<FaceStrip, double, double> at)
    {
        bool Fits(double length) => FirstOut(strips, s => at(s, length), slack: false) is null;
        double[] depths = [.. strips.SelectMany(static s => s.Depths()).Where(d => d > Tolerance && d < asked).Order()];
        double[] steps = [.. Enumerable.Range(1, LimitSteps).Select(k => asked * k / LimitSteps).Concat(depths).Order()];
        double below = 0, above = asked;
        foreach (double step in steps)
        {
            Cancellation.ThrowIfRequested();
            if (!Fits(step * (1 - 1e-12)))
            {
                above = step;
                break;
            }
            below = step * (1 - 1e-12);
        }
        for (int k = 0; k < 60 && above - below > 1e-12 * asked; k++)
        {
            double middle = (above + below) / 2;
            (below, above) = Fits(middle) ? (middle, above) : (below, middle);
        }

        // A corner's depth, where it's one, without the last bits of the halving. Where the face narrows to a corner the halving goes past its depth by what a stretch
        // too short to be seen falls away: 2e-7 on a face 200 wide and 1000 long
        double nearest = depths.Concat(depths.Select(static d => d / 2)).Append(double.PositiveInfinity).MinBy(d => Math.Abs(d - below));
        return below <= 1e-6 ? below : Math.Round(Math.Abs(nearest - below) <= Tolerance || (nearest < below && below - nearest <= 1e-8 * asked) ? nearest : below, 10);
    }

    // An edge of a face, with what's over it, asked once
    private sealed class FaceEdge(Neighbours neighbours, Face face, Edge edge)
    {
        private Over? _over;

        public Edge Edge { get; } = edge;

        public EdgeCurveAdaptor Curve { get; } = new(edge);

        public Vertex[] Ends { get; } = [.. edge.AllVertices()];

        // A ball that holds the edge: its circle's, or on its line
        public (Point3D Centre, double Radius) Ball { get; } = BallOf(new EdgeCurveAdaptor(edge));

        public static (Point3D Centre, double Radius) BallOf(EdgeCurveAdaptor curve)
        {
            if (curve.GetType() == CurveKind.Circle)
            {
                return (curve.Circle().Origin, curve.Circle().Radius);
            }
            Point3D from = curve.Value(curve.FirstParameter()), to = curve.Value(curve.LastParameter());
            return curve.GetType() == CurveKind.Line ? (from.Translated(new Vector3D(from, to) * 0.5), from.DistanceTo(to) / 2) : (from, double.PositiveInfinity);
        }

        public Over Turn => _over ??= Ask();

        /// <summary>The faces across the edge.</summary>
        public IEnumerable<Face> Beyond() => neighbours.Faces(Edge).Where(f => !f.IsSame(face));

        /// <summary>Whether over this edge there's an opening's flat wall, back to back with a face of this normal.</summary>
        public bool Backs(in Direction3D normal, bool open)
        {
            Face[] beyond = [.. neighbours.Faces(Edge).Where(f => !f.IsSame(face))];
            return Turn == Over.Convex && neighbours.Normal(beyond[0]) is { } wall && new Vector3D(wall).Dot(new Vector3D(normal)) < Facing
                   && (open || !BrepTools.OuterWire(face).AllEdges().Any(e => e.IsSame(Edge)));
        }

        private Over Ask()
        {
            Face[] beyond = [.. neighbours.Faces(Edge).Where(f => !f.IsSame(face))];
            if (beyond.Length != 1 || NormalAt(face) is not { } here || NormalAt(beyond[0]) is not { } next)
            {
                return Over.Unknown;
            }

            // A face it carries on to smoothly, or in its own plane, isn't its end (1899)
            if (here.Dot(next) > WellApart && (here.Dot(next) > 1 - 1e-12 || Kerf.Engine.Fillets.ChFi3d.IsTangentFaces(Edge, face, beyond[0])))
            {
                return Over.Smooth;
            }
            Curve.D1((Curve.FirstParameter() + Curve.LastParameter()) / 2, out _, out Vector3D tangent);

            // The face is to the left of its oriented edge, seen from outside, so out of it is to the right
            Vector3D outward = tangent.Cross(here) * (neighbours.Oriented(face, Edge).Orientation == Orientation.Reversed ? -1 : 1);
            return next.Dot(outward) > 0 ? Over.Convex : Over.Concave;
        }

        // A face's outward unit normal at the middle of the edge
        private Vector3D? NormalAt(Face of)
        {
            if (neighbours.Normal(of) is { } flat)
            {
                return new Vector3D(flat);
            }
            if (Tool.CurveOnSurface(Edge, of, out double first, out double last) is not { } curve)
            {
                return null;
            }
            Point2D uv = curve.Value((first + last) / 2);
            new FaceSurfaceAdaptor(of).D1(uv.X, uv.Y, out _, out Vector3D du, out Vector3D dv);
            Vector3D normal = du.Cross(dv);
            return normal.Magnitude <= 1e-12 ? null : normal * ((of.Orientation == Orientation.Reversed ? -1 : 1) / normal.Magnitude);
        }
    }

    private enum Over
    {
        Unknown, Smooth, Convex, Concave,
    }

    // A face as it lies from an edge: places along the edge, from its start, and depths into the face from it, both as lengths on it
    private abstract class FaceChart(EdgeRun run, double length)
    {
        /// <summary>The chamfered edge, or the first of the pieces it's in.</summary>
        public Edge Edge => run.Pieces[0].Edge;

        public IEnumerable<Edge> Edges => run.Pieces.Select(static p => p.Edge);

        /// <summary>The vertices it starts and ends at.</summary>
        public Vertex[] Ends { get; } = run.AtEnds;

        public bool Holds(Edge edge) => run.Pieces.Exists(p => p.Edge.IsSame(edge));

        /// <summary>The places where one piece ends and the next starts.</summary>
        public double[] Joins { get; } = [.. run.Pieces.Select(p => p.From - run.Before).Where(static from => from > 0).Order()];

        /// <summary>The piece at a place along it.</summary>
        public Edge EdgeAt(double place) => run.Pieces.Where(p => p.From - run.Before <= place).DefaultIfEmpty(run.Pieces[0]).MaxBy(static p => p.From).Edge;

        public double Length { get; } = length;

        // The edge is a whole circle, with no ends
        public virtual bool Closed => false;

        // How far apart along the edge a point's places are, where the way round the axis comes back to it
        public virtual double Period => double.PositiveInfinity;

        /// <summary>A point's place, the nearest of them to another place.</summary>
        public double Nearest(double place, double to) => double.IsInfinity(Period) ? place : place + (Period * Math.Round((to - place) / Period));

        // No further into the face is there anything: a disc's centre, or the far side of a cylinder. Within it depths are lengths a chamfer may have
        public virtual double Deepest => double.PositiveInfinity;

        // The depth of a contact at a length from the edge, and back
        public virtual double DepthOf(double length) => length;

        public virtual double LengthOf(double depth) => depth;

        public abstract (double Place, double Depth) At(in Point3D point);

        public abstract Point3D OnEdge(double place);

        public abstract Point3D Point(double place, double depth);

        // The way into the face, at a place
        public abstract Vector3D Way(double place);

        // Straight lines stay straight
        public virtual bool IsFlat => false;

        /// <summary>Whether the edge is straight, beside a flat face.</summary>
        public virtual bool IsStraight => false;

        public static FaceChart? Of(Neighbours neighbours, Face face, EdgeRun run)
        {
            Edge edge = run.Pieces[0].Edge;
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), last = curve.LastParameter();
            Orientation held = neighbours.Oriented(face, edge).Orientation;
            if (curve.GetType() == CurveKind.Line)
            {
                Point3D start = curve.Value(first);
                Vector3D along = new(start, curve.Value(last));
                along *= 1 / along.Magnitude;
                start = start.Translated(along * run.Before);
                double length = run.After - run.Before;
                if (neighbours.Normal(face) is { } normal)
                {
                    return new Straight(run, length, start, along, new Vector3D(normal).Cross(along) * (held == Orientation.Reversed ? -1 : 1));
                }
                var surface = new FaceSurfaceAdaptor(face);
                if (surface.GetType() != SurfaceKind.Cylinder || new Vector3D(surface.Cylinder().CoordinateSystem.ZDirection).Cross(along).Magnitude > 1e-9)
                {
                    return null;
                }
                var axis = new Line3D(surface.Cylinder().Axis);
                Vector3D radial = new(axis.Origin, start);
                radial -= along * radial.Dot(along);
                double radius = radial.Magnitude;
                radial *= 1 / radius;

                // Du x Dv faces away from the axis on a direct surface
                bool outside = surface.Cylinder().CoordinateSystem.IsRightHanded == (face.Orientation != Orientation.Reversed);
                return new Unrolled(run, length, start, along, radial, (radial * (outside ? 1 : -1)).Cross(along) * (held == Orientation.Reversed ? -1 : 1), radius);
            }
            if (curve.GetType() != CurveKind.Circle)
            {
                return null;
            }
            Circle3D circle = curve.Circle();
            Point3D at = curve.Value(first).Rotated(circle.Axis, Angle.FromRadians(run.Before / circle.Radius));
            Direction3D tangent = new(new Vector3D(circle.Axis.Direction).Cross(new Vector3D(circle.Origin, at)));
            if (RimNormal(neighbours, face, circle, at) is not { } normal1)
            {
                return null;
            }
            Vector3D way = new Vector3D(normal1).Cross(new Vector3D(tangent)) * (held == Orientation.Reversed ? -1 : 1);
            return new Ringed(run, circle, at, (run.After - run.Before) / circle.Radius, way, neighbours.Normal(face) is not null);
        }

        private sealed class Straight(EdgeRun run, double length, Point3D start, Vector3D along, Vector3D way) : FaceChart(run, length)
        {
            public override bool IsFlat => true;

            public override bool IsStraight => true;

            public override (double Place, double Depth) At(in Point3D point)
            {
                Vector3D from = new(start, point);
                return (from.Dot(along), from.Dot(way));
            }

            public override Point3D OnEdge(double place) => start.Translated(along * place);

            public override Point3D Point(double place, double depth) => start.Translated((along * place) + (way * depth));

            public override Vector3D Way(double place) => way;
        }

        // Beside an edge along a cylinder, unrolled
        private sealed class Unrolled(EdgeRun run, double length, Point3D start, Vector3D along, Vector3D radial, Vector3D way, double radius) : FaceChart(run, length)
        {
            public override double Deepest => 2 * radius;

            public override double DepthOf(double length) => 2 * radius * Math.Asin(Math.Min(1, length / (2 * radius))); // a chamfer's length is a chord (3199)

            public override double LengthOf(double depth) => 2 * radius * Math.Sin(Math.Min(depth / (2 * radius), Math.PI / 2));

            public override (double Place, double Depth) At(in Point3D point)
            {
                Vector3D from = new(start.Translated(radial * -radius), point);
                double angle = Math.Atan2(from.Dot(way), from.Dot(radial));
                return (from.Dot(along), radius * (angle < -Math.PI / 2 ? angle + (2 * Math.PI) : angle));
            }

            public override Point3D OnEdge(double place) => start.Translated(along * place);

            public override Point3D Point(double place, double depth) =>
                start.Translated((along * place) + (radial * (radius * (Math.Cos(depth / radius) - 1))) + (way * (radius * Math.Sin(depth / radius))));

            public override Vector3D Way(double place) => way;
        }

        // Beside a circle or a part of one, on a surface turned about its axis: a plane, a cylinder or a cone
        private sealed class Ringed(EdgeRun run, Circle3D circle, Point3D start, double turn, Vector3D way, bool flat) : FaceChart(run, turn * circle.Radius)
        {
            private readonly Vector3D _axis = new(circle.Axis.Direction), _radial = new Vector3D(circle.Origin, start) * (1 / circle.Radius);

            public override bool Closed => turn >= (2 * Math.PI) - 1e-9;

            public override double Period => 2 * Math.PI * circle.Radius;

            private double Outward => way.Dot(_radial);

            public override double Deepest => Outward < -1e-9 ? circle.Radius / -Outward : double.PositiveInfinity;

            public override (double Place, double Depth) At(in Point3D point)
            {
                Vector3D from = new(circle.Origin, point);
                double height = from.Dot(_axis);
                Vector3D across = from - (_axis * height);

                // Of its places, the nearest to the middle of the edge
                double angle = Math.Atan2(_radial.Cross(across).Dot(_axis), _radial.Dot(across));
                return (Nearest(angle * circle.Radius, Length / 2), flat ? (across.Magnitude - circle.Radius) * Outward : height / way.Dot(_axis));
            }

            public override Point3D OnEdge(double place) => start.Rotated(circle.Axis, Angle.FromRadians(place / circle.Radius));

            public override Point3D Point(double place, double depth) => start.Translated(way * depth).Rotated(circle.Axis, Angle.FromRadians(place / circle.Radius));

            public override Vector3D Way(double place)
            {
                Point3D on = OnEdge(place);
                return new Vector3D(on, Point(place, 1));
            }
        }
    }

    // What one chamfer takes of one face
    private sealed class FaceStrip
    {
        private const int Samples = 48;
        private const double SmoothWays = 1 - 5e-5; // within a hundredth of a radian

        private readonly List<FaceEdge> _bounds;
        private readonly bool[] _atStart, _atEnd;

        // The edges of openings through the side at an end: each goes in from the side's own line and comes back onto it further on
        private readonly bool[] _open;
        private readonly double _startReach = double.PositiveInfinity, _endReach = double.PositiveInfinity;
        private readonly (double Place, double Depth)[]?[] _paths;
        private readonly (double Low, double High, double Left, double Right)[] _spans;
        private readonly bool[] _clear;
        private readonly bool _concave;
        private bool[]? _holes;
        private readonly Direction3D? _other;
        private readonly (Point3D Centre, double Radius) _ball;

        // Spec: which chamfer. OnReference: on the face its first length is on. concave: its edge is, and the chamfer adds there. PerDistance: for one by an angle, this length for each unit of its distance; otherwise nought. Other: the normal of the
        // other face beside the edge, where it's flat
        public FaceStrip(int spec, bool onReference, bool concave, Face face, FaceChart chart, double asked, double perDistance, List<FaceEdge> bounds, Direction3D? other)
        {
            _other = other;
            _ball = new EdgeCurveAdaptor(chart.Edge) is var own && own.GetType() == CurveKind.Line ? (chart.OnEdge(chart.Length / 2), chart.Length / 2) : FaceEdge.BallOf(own);
            (Spec, OnReference, _concave, Face, Chart, Asked, PerDistance, _bounds) = (spec, onReference, concave, face, chart, asked, perDistance, bounds);
            double tolerance = Math.Max(FilletLimits.Tolerance, Tool.Tolerance(face));
            (_atStart, _atEnd, _clear) = (new bool[bounds.Count], new bool[bounds.Count], new bool[bounds.Count]);
            _open = new bool[bounds.Count];
            (_paths, _spans) = (new (double, double)[]?[bounds.Count], new (double, double, double, double)[bounds.Count]);
            foreach (Edge edge in chart.Edges)
            {
                tolerance = Math.Max(Math.Max(tolerance, Tool.Tolerance(edge)), edge.AllVertices().Max(static v => Tool.Tolerance(v)));
            }
            Tolerance = tolerance;
            double depth = chart.DepthOf(asked);
            for (int b = 0; b < bounds.Count; b++)
            {
                _clear[b] = chart.Holds(bounds[b].Edge) || Clear(b, depth);
            }
            if (chart.Closed || _clear.All(static c => c))
            {
                return;
            }

            // The edges that bound the face at the ends of this one, each with those that carry it on along the same line or circle
            foreach (Vertex vertex in chart.Ends)
            {
                bool start = chart.OnEdge(0).DistanceTo(Tool.Pnt(vertex)) <= chart.OnEdge(chart.Length).DistanceTo(Tool.Pnt(vertex));
                bool[] at = start ? _atStart : _atEnd;
                double reach = 0;
                for (int b = 0; b < bounds.Count; b++)
                {
                    if (!at[b] && !chart.Holds(bounds[b].Edge) && bounds[b].Ends.Any(v => v.IsSame(vertex)))
                    {
                        CarryOn(b, at);
                        while (Opening(at, b, start) is { } opening)
                        {
                            foreach (int o in opening.Rim)
                            {
                                _open[o] = true;
                            }
                            CarryOn(opening.On, at);
                        }
                    }
                }
                Reach();

                // Taken whole: the next edge round, where it turns away enough
                while (reach < depth && Next(at, start, depth) is { } next)
                {
                    CarryOn(next, at);
                    Reach();
                }
                (_startReach, _endReach) = start ? (reach, _endReach) : (_startReach, reach);

                void Reach()
                {
                    for (int b = 0; b < _bounds.Count; b++)
                    {
                        if (at[b])
                        {
                            Path(b);
                            reach = Math.Max(reach, _spans[b].High);
                        }
                    }
                }
            }
        }

        // The next opening through the side at one end, the side being the edges marked, all on the line of one of them: from the side's last corner the face's outline goes into the
        // face, towards the middle of the chamfered edge, and comes back onto the same line. That tells it from a face that ends there or narrows, whose outline doesn't come back
        private (int[] Rim, int On)? Opening(bool[] own, int side, bool start)
        {
            if (Path(side) is not [var p, var q] || p.Depth == q.Depth)
            {
                return null;
            }
            double Side(double depth) => p.Place + ((depth - p.Depth) * (q.Place - p.Place) / (q.Depth - p.Depth));
            foreach (Vertex corner in Enumerable.Range(0, own.Length).Where(b => own[b]).SelectMany(b => _bounds[b].Ends).Where(v => !Chart.Ends.Any(w => w.IsSame(v))).ToArray())
            {
                var rim = new List<int>();
                Vertex at = corner;
                while (true)
                {
                    int[] next = [.. Enumerable.Range(0, _bounds.Count).Where(b => !own[b] && !rim.Contains(b) && _bounds[b].Ends.Any(v => v.IsSame(at)))];
                    if (next is not [int on] || Chart.Holds(_bounds[on].Edge) || _bounds[on].Ends.Length != 2)
                    {
                        break;
                    }
                    if (rim.Count > 0 && SameCarrier(_bounds[on], _bounds[side]))
                    {
                        // Into the face all the way, and nothing standing there that the contact comes to: not a lug that stands out from the side, nor one on the face, flush
                        // with the side. The foot of a boss further in, which the opening cuts into, is no matter of the chamfer's
                        bool inwards = rim.All(b => (_bounds[b].Turn != Over.Concave || Shallowest(b) >= Chart.DepthOf(Asked) - Tolerance) && Path(b).All(m => (Side(m.Depth) - m.Place) * (start ? -1 : 1) >= -10 * Tolerance));
                        return inwards ? ([.. rim], on) : null;
                    }
                    rim.Add(on);
                    at = _bounds[on].Ends[_bounds[on].Ends[0].IsSame(at) ? 1 : 0];
                }
            }
            return null;
        }

        // How near an edge of the face comes to the chamfered edge: between the points of its path as well
        private double Shallowest(int bound)
        {
            (double Place, double Depth)[] path = Path(bound);
            int least = Enumerable.Range(0, path.Length).MinBy(k => path[k].Depth);
            if (path.Length == 2)
            {
                return path[least].Depth;
            }
            EdgeCurveAdaptor curve = _bounds[bound].Curve;
            double first = curve.FirstParameter(), step = (curve.LastParameter() - first) / (path.Length - 1);
            double low = first + (Math.Max(least - 1, 0) * step), high = first + (Math.Min(least + 1, path.Length - 1) * step);
            double Depth(double at) => Chart.At(curve.Value(at)).Depth;
            for (int n = 0; n < 60; n++)
            {
                double third = (high - low) / 3;
                (low, high) = Depth(low + third) < Depth(high - third) ? (low, high - third) : (low + third, high);
            }
            return Math.Min(path[least].Depth, Depth((low + high) / 2));
        }

        // Whether a place of the contact is past the line of the side at an end, in an opening through that side: there is nothing of the edge's own there
        private bool PastSide(double place, double depth)
        {
            foreach ((bool[] own, bool start) in new[] { (_atStart, true), (_atEnd, false) })
            {
                for (int b = 0; b < own.Length; b++)
                {
                    if (own[b] && Path(b) is [var p, var q] && p.Depth != q.Depth
                        && (p.Place + ((depth - p.Depth) * (q.Place - p.Place) / (q.Depth - p.Depth)) - place) * (start ? -1 : 1) < 0)
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        // The edge of the face next to those at one end of the chamfered edge, if it turns away from it by enough on its way in
        private int? Next(bool[] own, bool start, double depth)
        {
            for (int b = 0; b < _bounds.Count; b++)
            {
                if (own[b] || Chart.Holds(_bounds[b].Edge) || _bounds[b].Ends.Length != 2)
                {
                    continue;
                }
                foreach (Vertex shared in _bounds[b].Ends)
                {
                    if (!Enumerable.Range(0, own.Length).Any(k => own[k] && _bounds[k].Ends.Any(v => v.IsSame(shared))) || Chart.Ends.Any(v => v.IsSame(shared)))
                    {
                        continue;
                    }
                    (double Place, double Depth)[] path = Path(b);
                    (double place, double deep) = Chart.At(Tool.Pnt(shared));
                    double Off((double Place, double Depth) end) => Math.Abs(Chart.Nearest(end.Place, place) - place) + Math.Abs(end.Depth - deep);
                    bool forward = Off(path[0]) <= Off(path[^1]);
                    ((double Place, double Depth) from, (double Place, double Depth) to) = forward ? (path[0], path[1]) : (path[^1], path[^2]);
                    double along = (to.Place - from.Place) * (start ? 1 : -1), into = to.Depth - from.Depth;
                    if (into > 0 && (Math.Atan2(into, along) >= LeastTurnAway || (new EdgeCurveAdaptor(Chart.Edge).GetType() == CurveKind.Line && Enumerable.Range(0, own.Length).Any(k => own[k] && RunsOn(k, b, shared)) && TurnsAway(b, shared, start, depth, []))))
                    {
                        return b;
                    }
                }
            }
            return null;
        }

        private bool RunsOn(int one, int two, Vertex shared) => _bounds[one].Ends.Any(v => v.IsSame(shared)) && _bounds[two].Ends.Any(v => v.IsSame(shared))
            && Leaving(_bounds[one].Edge, shared).Dot(Leaving(_bounds[two].Edge, shared)) < -SmoothWays;

        // Whether an edge that runs on smoothly from an end's own, by less than enough at first, rounds off a corner: it turns away from the chamfered edge all the way till that is
        // enough, itself or with those it runs on into. Not beside an arc, which turns away from a straight side by its own bend. If it turns back again, only where the contact came to it before that; the same where it comes round and down
        private bool TurnsAway(int bound, Vertex from, bool start, double depth, HashSet<int> seen)
        {
            const double slack = 1e-3;
            if (!seen.Add(bound))
            {
                return false;
            }
            (double Place, double Depth)[] path = Path(bound);
            (double place, double deep) = Chart.At(Tool.Pnt(from));
            double Off((double Place, double Depth) end) => Math.Abs(Chart.Nearest(end.Place, place) - place) + Math.Abs(end.Depth - deep);
            if (Off(path[0]) > Off(path[^1]))
            {
                path = [.. path.Reverse()];
            }
            double way = double.NaN, first = 0, most = 0, deepest = double.NegativeInfinity;
            bool away = false;
            for (int k = 0; k + 1 < path.Length; k++)
            {
                double along = (path[k + 1].Place - path[k].Place) * (start ? 1 : -1), into = path[k + 1].Depth - path[k].Depth;
                if (along == 0 && into == 0)
                {
                    continue;
                }
                double here = Math.Atan2(into, along);
                way = double.IsNaN(way) ? first = most = here : way + Math.IEEERemainder(here - way, 2 * Math.PI);
                if (away ? way < LeastTurnAway : way < most - slack)
                {
                    return away && deepest >= depth;
                }
                (most, deepest, away) = (Math.Max(most, way), Math.Max(deepest, path[k + 1].Depth), away || way >= LeastTurnAway);
            }
            if (away)
            {
                return way <= Math.PI || deepest >= depth;
            }
            return way > first + slack && _bounds[bound].Ends.Where(v => !v.IsSame(from)).ToArray() is [var far]
                && Enumerable.Range(0, _bounds.Count).Any(b => b != bound && !Chart.Holds(_bounds[b].Edge) && _bounds[b].Ends.Length == 2 && RunsOn(bound, b, far) && TurnsAway(b, far, start, depth, seen));
        }

        public int Spec { get; }

        /// <summary>Whether it's on the face the chamfer's first length is measured on.</summary>
        public bool OnReference { get; }

        public Face Face { get; }

        /// <summary>Which of the grounds it's on: its face, with those in its plane that a seam under a chamfered edge parts from it.</summary>
        public int Ground { get; set; }

        /// <summary>The smooth run of edges it's in, and whether there are others in it.</summary>
        public int Run { get; set; }

        public bool InRun { get; set; }

        /// <summary>Whether the other's edge goes on smoothly from this one's, beside the same face: at the end they share, the ways into the face are the same.</summary>
        public bool GoesOnSmoothly(FaceStrip other)
        {
            if (other.Ground != Ground || other._concave != _concave || Chart.Closed || other.Chart.Closed)
            {
                return false;
            }
            foreach (Vertex shared in Chart.Ends.Where(v => other.Chart.Ends.Any(w => w.IsSame(v))))
            {
                Point3D at = Tool.Pnt(shared);
                Vector3D WayAt(FaceChart chart) => chart.Way(chart.OnEdge(0).DistanceTo(at) <= chart.OnEdge(chart.Length).DistanceTo(at) ? 0 : chart.Length);
                Vector3D one = WayAt(Chart), two = WayAt(other.Chart);
                if (one.Dot(two) > SmoothWays * one.Magnitude * two.Magnitude)
                {
                    return true;
                }
            }
            return false;
        }

        public FaceChart Chart { get; }

        public bool Concave => _concave;

        public double Asked { get; }

        public double PerDistance { get; }

        public double Tolerance { get; }

        // Marks an edge, and those that carry it on along its own line or circle
        private void CarryOn(int bound, bool[] own)
        {
            own[bound] = true;
            for (bool more = true; more;)
            {
                more = false;
                for (int b = 0; b < _bounds.Count; b++)
                {
                    if (!own[b] && !Chart.Holds(_bounds[b].Edge) && SameCarrier(_bounds[b], _bounds[bound])
                        && Enumerable.Range(0, _bounds.Count).Any(k => own[k] && _bounds[k].Ends.Any(v => _bounds[b].Ends.Any(w => w.IsSame(v)))))
                    {
                        own[b] = more = true;
                    }
                }
            }
        }

        private static bool SameCarrier(FaceEdge one, FaceEdge two)
        {
            if (one.Curve.GetType() != two.Curve.GetType())
            {
                return false;
            }
            if (one.Curve.GetType() == CurveKind.Line)
            {
                Line3D line = two.Curve.Line();
                return one.Ends.All(v => line.DistanceTo(Tool.Pnt(v)) <= 10 * Math.Max(FilletLimits.Tolerance, Tool.Tolerance(v)));
            }
            return one.Curve.GetType() == CurveKind.Circle && one.Curve.Circle() is var a && two.Curve.Circle() is var b
                   && a.Origin.DistanceTo(b.Origin) <= 10 * FilletLimits.Tolerance && Math.Abs(a.Radius - b.Radius) <= 10 * FilletLimits.Tolerance;
        }

        // Whether an edge of the face keeps out of the strip: all of it deeper than the contact, or behind the edge, or beyond one of its ends
        private bool Clear(int bound, double depth)
        {
            double low, high, left, right;
            FaceEdge own = _bounds[bound];

            // What is in the strip is no further from the edge than the contact, so most of a face with many holes needs no more than this
            if (own.Ball.Centre.DistanceTo(_ball.Centre) > own.Ball.Radius + _ball.Radius + depth)
            {
                return true;
            }
            if (Chart.IsFlat && own.Curve.GetType() == CurveKind.Circle)
            {
                Circle3D circle = own.Curve.Circle();
                (double place, double deep) = Chart.At(circle.Origin);
                (low, high, left, right) = (deep - circle.Radius, deep + circle.Radius, place - circle.Radius, place + circle.Radius);
                if (low > depth || left > Chart.Length || right < 0 || high < 0)
                {
                    return true;
                }
            }
            Path(bound);
            (low, high, left, right) = _spans[bound];
            double near = Tolerance;

            // Its places from the first turn that ends past the edge's start
            double on = double.IsInfinity(Chart.Period) ? 0 : Chart.Period * (Math.Floor((near - right) / Chart.Period) + 1);
            return low > depth || high <= near || (!Chart.Closed && (left + on >= Chart.Length - near || right + on <= near));
        }

        // An edge of the face in the chart: its ends where it's straight there, and otherwise points along it, their places running on round the axis with no jump
        private (double Place, double Depth)[] Path(int bound)
        {
            if (_paths[bound] is { } known)
            {
                return known;
            }
            EdgeCurveAdaptor curve = _bounds[bound].Curve;
            double first = curve.FirstParameter(), last = curve.LastParameter();
            int count = Chart.IsFlat && curve.GetType() == CurveKind.Line ? 1 : Samples;
            var path = new (double, double)[count + 1];
            for (int k = 0; k <= count; k++)
            {
                (double place, double depth) = Chart.At(curve.Value(first + ((last - first) * k / count)));
                path[k] = (k == 0 ? place : Chart.Nearest(place, path[k - 1].Item1), depth);
            }
            _spans[bound] = (path.Min(static p => p.Item2), path.Max(static p => p.Item2), path.Min(static p => p.Item1), path.Max(static p => p.Item1));
            return _paths[bound] = path;
        }

        // Where an edge of the face crosses a line of one depth, as places, or one of one place, as depths
        private IEnumerable<double> Crossings(int bound, double at, bool depth)
        {
            Path(bound);
            (double Low, double High, double Left, double Right) span = _spans[bound];
            if (depth || double.IsInfinity(Chart.Period))
            {
                return Crossed(bound, at, depth);
            }

            // At every turn of the place that the edge comes to
            int first = (int)Math.Ceiling((span.Left - at) / Chart.Period), last = (int)Math.Floor((span.Right - at) / Chart.Period);
            return Enumerable.Range(first, Math.Max(0, last - first + 1)).SelectMany(turn => Crossed(bound, at + (turn * Chart.Period), depth));
        }

        private IEnumerable<double> Crossed(int bound, double at, bool depth)
        {
            (double Place, double Depth)[] path = Path(bound);
            (double Low, double High, double Left, double Right) span = _spans[bound];
            if (depth ? at < span.Low || at > span.High : at < span.Left || at > span.Right)
            {
                yield break;
            }
            EdgeCurveAdaptor curve = _bounds[bound].Curve;
            double first = curve.FirstParameter(), step = (curve.LastParameter() - first) / (path.Length - 1);
            for (int k = 0; k + 1 < path.Length; k++)
            {
                (double Place, double Depth) p = path[k], q = path[k + 1];
                double a = (depth ? p.Depth : p.Place) - at, b = (depth ? q.Depth : q.Place) - at;
                if (a < 0 == b < 0)
                {
                    continue; // the same side
                }
                if (path.Length == 2)
                {
                    double share = a / (a - b);
                    yield return depth ? p.Place + (share * (q.Place - p.Place)) : p.Depth + (share * (q.Depth - p.Depth));
                    continue;
                }
                double low = first + (k * step), high = low + step;
                (double Place, double Depth) middle = p;
                for (int n = 0; n < 45; n++)
                {
                    double half = (low + high) / 2;
                    middle = Chart.At(curve.Value(half));
                    middle.Place = Chart.Nearest(middle.Place, p.Place);
                    (low, high) = (depth ? middle.Depth : middle.Place) - at < 0 == a < 0 ? (half, high) : (low, half);
                }
                yield return depth ? Chart.Nearest(middle.Place, Chart.Length / 2) : middle.Depth;
            }
        }

        /// <summary>The walls of the openings through the side at an end of the edge that the chamfer reaches, its contact over the opening or past it, and whether each is a flat one
        /// that the chamfer cuts.</summary>
        public IEnumerable<(Face Wall, bool Tells)> Openings() =>
            Enumerable.Range(0, _bounds.Count).Where(b => _open[b] && Path(b).Min(static p => p.Depth) < Chart.DepthOf(Asked - Tolerance))
                .SelectMany(b => _bounds[b].Beyond()).Select(f => (f, !_concave && new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane));

        /// <summary>The lengths at which a corner of the face is where the contact would be.</summary>
        public IEnumerable<double> Depths() =>
            Enumerable.Range(0, _bounds.Count).Where(b => !_clear[b]).SelectMany(b => new[] { Path(b)[0].Depth, Path(b)[^1].Depth }).Where(static d => d > 0).Select(Chart.LengthOf);

        /// <summary>Where along the edge the face runs out for this length, or null where it has room. This is the one place that says what does.</summary>
        public (double From, double To, bool Walled)? Out(double length) => Out(length, out _);

        // count: its share of its smooth run, over which a hole closed inside the face is judged
        public (double From, double To, bool Walled)? Out(double length, out OffFace count)
        {
            count = default;
            if (length <= 0)
            {
                return null;
            }
            if (length > Chart.Deepest)
            {
                // Past a disc's centre all of it is; on a part of a circle that's a tight corner's, with rules of its own (1985, TightCorners)
                return Chart.Closed ? (0, Chart.Length, false) : null;
            }
            double depth = Chart.DepthOf(length), whole = Chart.Length, scale = Scale(depth);
            count = new OffFace(whole * scale, 0, 0, 0, false);
            if (_clear.All(static c => c))
            {
                return null;
            }
            int[] near = [.. Enumerable.Range(0, _bounds.Count).Where(b => !_clear[b])];
            double[] places = [0, .. near.SelectMany(b => Crossings(b, depth, depth: true).Append(Path(b)[0].Place).Append(Chart.Nearest(Path(b)[^1].Place, Chart.Length / 2))).Concat(Chart.Joins).Where(p => p > 0 && p < whole).Order(), whole];
            var off = new List<(double From, double To, bool Walled, bool Hole)>();
            double ended = 0, start = double.NaN, end = 0;
            for (int k = 0; k + 1 < places.Length; k++)
            {
                double from = places[k], to = places[k + 1];
                if (to - from <= 1e-9 * Math.Max(1, whole))
                {
                    continue;
                }
                Contact contact = Between(near, (from + to) / 2, depth, out int exit);
                if (contact == Contact.Ended && (!_concave || Chart.IsStraight) && ((_atStart[exit] && Chart.Joins.Any(j => Math.Abs(j - from) <= 1e-9 * Math.Max(1, whole))) || (_atEnd[exit] && Chart.Joins.Any(j => Math.Abs(j - to) <= 1e-9 * Math.Max(1, whole)))))
                {
                    // The corner is acute, and the contact ends in it before the edge's last piece starts: with nothing of the contact beside that piece ChFi3d stops the chamfer
                    // short there, and says nothing, or fails along a straight concave edge. A concave arc's chamfer is built whole: the foot of a boss, whose seam parts it
                    contact = _bounds[exit].Turn == Over.Concave && !_concave ? Contact.Walled : Contact.Off;
                }
                switch (contact)
                {
                    case Contact.Ended:
                        ended += to - from;
                        break;
                    case Contact.Off or Contact.Walled:
                        // Over a concave edge something stands: that is no hole, nor an opening
                        bool hole = contact == Contact.Off && _bounds[exit].Turn != Over.Concave && (_open[exit] || InHole(exit));
                        off = off is [.., var last] && from - last.To <= 1e-8 * Math.Max(1, whole) ? [.. off[..^1], (last.From, to, last.Walled || contact == Contact.Walled, last.Hole && hole)]
                            : [.. off, (from, to, contact == Contact.Walled, hole)];
                        (start, end) = (double.IsNaN(start) ? from : start, to);
                        break;
                    default:
                        (start, end) = (double.IsNaN(start) ? from : start, to);
                        break;
                }
            }
            count = count with { Contact = (whole - ended) * scale };
            if (off.Count == 0)
            {
                return null;
            }

            // Off the face, and not back on it before the edge's end: but a hole closed inside the face, which the contact comes back out of past the end, is as one in the middle
            if (!Chart.Closed)
            {
                double hair = 1e-8 * Math.Max(1, whole);
                bool atStart = off[0].From - start <= hair && !off[0].Hole, atEnd = end - off[^1].To <= hair && !off[^1].Hole;
                if (atStart && !(atEnd && off[^1].Walled))
                {
                    return (off[0].From, off[0].To, off[0].Walled);
                }
                if (atEnd)
                {
                    return (off[^1].From, off[^1].To, off[^1].Walled);
                }
            }

            // Off it and back: for more than half of the contact between the edge's ends. In a smooth run of edges only what isn't over a hole closed inside the face counts here,
            // and all of it against the run: but a straight edge is judged by itself all the same, as a tray's thin wall, whose outer corners are rounded or not
            double gone = off.Sum(static s => s.To - s.From), counted = InRun && !Chart.IsStraight ? off.Where(static s => !s.Hole).Sum(static s => s.To - s.From) : gone;
            count = count with { Off = gone * scale, From = off[0].From, To = off[^1].To, Walled = off.Any(static s => s.Walled) };
            return counted > ((whole - ended) / 2) + Tolerance ? (off[0].From, off[^1].To, off.Any(static s => s.Walled)) : null;
        }

        /// <summary>The edge of the face the contact leaves it over, where it runs out from here to there: at the first end of that which isn't the chamfered edge's own.</summary>
        public Edge? LeavesOver(double from, double to)
        {
            double hair = 1e-6 * (to - from);
            if (Asked > Chart.Deepest || hair <= 0)
            {
                return null;
            }
            double place = from > hair ? from + hair : to < Chart.Length - hair ? to - hair : (from + to) / 2;
            Between([.. Enumerable.Range(0, _bounds.Count).Where(b => !_clear[b])], place, Chart.DepthOf(Asked), out int exit);
            return exit < 0 ? null : _bounds[exit].Edge;
        }

        // How long the contact is for each unit of the edge: beside an arc in a flat face it's shorter or longer
        private double Scale(double depth)
        {
            double half = 1e-4 * Chart.Length, middle = Chart.Length / 2;
            return Chart.Point(middle - half, depth).DistanceTo(Chart.Point(middle + half, depth)) / (2 * half);
        }

        // Whether an edge of a flat face is on the rim of a hole closed inside it: of a loop of its edges that isn't the outermost one, nor the chamfered edge's own
        private bool InHole(int bound)
        {
            if (!Chart.IsFlat && new FaceSurfaceAdaptor(Face).GetType() != SurfaceKind.Plane)
            {
                return false;
            }
            _holes ??= FindHoles();
            return _holes[bound];
        }

        private bool[] FindHoles()
        {
            int[] loop = [.. Enumerable.Range(0, _bounds.Count)];
            for (bool more = true; more;)
            {
                more = false;
                for (int a = 0; a < loop.Length; a++)
                {
                    for (int b = a + 1; b < loop.Length; b++)
                    {
                        if (loop[a] != loop[b] && _bounds[a].Ends.Any(v => _bounds[b].Ends.Any(w => w.IsSame(v))))
                        {
                            loop[a] = loop[b] = Math.Min(loop[a], loop[b]);
                            more = true;
                        }
                    }
                }
            }

            // The outermost loop goes furthest any one way
            Point3D from = Chart.OnEdge(0);
            Vector3D way = Chart.Way(0);
            double Furthest(FaceEdge edge)
            {
                double first = edge.Curve.FirstParameter(), last = edge.Curve.LastParameter();
                return Enumerable.Range(0, Samples + 1).Max(k => new Vector3D(from, edge.Curve.Value(first + ((last - first) * k / Samples))).Dot(way));
            }
            int outer = loop[Enumerable.Range(0, loop.Length).MaxBy(b => Furthest(_bounds[b]))];
            return [.. loop.Select((l, b) => l != outer && !Enumerable.Range(0, loop.Length).Any(k => loop[k] == l && Chart.Holds(_bounds[k].Edge)))];
        }

        /// <summary>Whether the contact lies over an opening in the face, past a flat wall of it that is back to back with the other face beside the edge: the
        /// chamfer goes through the wall between the two.</summary>
        public bool ThroughWall()
        {
            if (_other is not { } other || Asked > Chart.Deepest || !Enumerable.Range(0, _bounds.Count).Any(b => !_clear[b] && _bounds[b].Backs(other, _open[b])))
            {
                return false;
            }
            double depth = Chart.DepthOf(Asked - Tolerance);
            int[] near = [.. Enumerable.Range(0, _bounds.Count).Where(b => !_clear[b])];
            double[] places = [0, .. near.SelectMany(b => Crossings(b, depth, depth: true).Append(Path(b)[0].Place).Append(Chart.Nearest(Path(b)[^1].Place, Chart.Length / 2))).Where(p => p > 0 && p < Chart.Length).Order(), Chart.Length];
            return places.Zip(places.Skip(1)).Any(p => p.Second - p.First > Tolerance && Between(near, (p.First + p.Second) / 2, depth, out int exit) == Contact.Off && _bounds[exit].Backs(other, _open[exit]));
        }

        private enum Contact
        {
            On, Ended, Off, Walled,
        }

        // What the contact is at a place: on the face, past where an end's own edge brought it to its end, off the face, or past a concave edge of it
        private Contact Between(int[] near, double place, double depth, out int exit)
        {
            int crossed = 0;
            exit = -1;
            double deepest = 0;
            foreach (int b in near)
            {
                foreach (double at in Crossings(b, place, depth: false))
                {
                    if (at > 0 && at <= depth)
                    {
                        crossed++;
                        (deepest, exit) = at > deepest ? (at, b) : (deepest, exit);
                    }
                }
            }
            if (crossed % 2 == 0)
            {
                return Contact.On;
            }
            return (_atStart[exit] && _startReach >= depth) || (_atEnd[exit] && _endReach >= depth) || (_open[exit] && PastSide(place, depth)) ? Contact.Ended
                : _bounds[exit].Turn switch { Over.Convex => Contact.Off, Over.Concave => _concave ? Contact.Off : Contact.Walled, _ => Contact.On }; // over another kind of edge its own rules stand
        }

        // How far along the edge the straight edge of the face at one of its ends goes for each unit it goes into the face, as the chamfer goes to it: nought
        // where it isn't one that goes as deep as the chamfer
        private double Slant(double end, double depth)
        {
            for (int b = 0; b < _bounds.Count; b++)
            {
                if (Chart.Holds(_bounds[b].Edge) || Path(b) is not [var p, var q])
                {
                    continue;
                }
                (p, q) = p.Depth <= q.Depth ? (p, q) : (q, p);
                if (Math.Abs(p.Depth) <= Tolerance && Math.Abs(p.Place - end) <= Tolerance && q.Depth >= depth)
                {
                    return (q.Place - p.Place) / (q.Depth - p.Depth);
                }
            }
            return 0;
        }

        private bool Touches(FaceStrip other) => Chart.Ends.Any(v => other.Chart.Ends.Any(w => w.IsSame(v)));

        /// <summary>Where along the edge this contact lies in what a chamfer facing it takes of the same face, or null. The contact goes from one end of the edge to
        /// the other, or to where the chamfer of the next edge cuts it: a tab chamfered all round has room till the sides' contacts meet short of its end's.</summary>
        public (double From, double To)? Meets(FaceStrip other, FaceStrip[] all, Func<FaceStrip, double> lengthOf)
        {
            if (_concave != other._concave)
            {
                return null; // the one takes from the face what the other adds to: whether they overlap is asked of their shapes (88712)
            }
            double length = lengthOf(this), others = lengthOf(other);
            if (_ball.Centre.DistanceTo(other._ball.Centre) > _ball.Radius + other._ball.Radius + Chart.DepthOf(Math.Max(0, length)) + other.Chart.DepthOf(Math.Max(0, others)))
            {
                return null; // too far apart to meet
            }
            if (length <= 0 || others <= 0 || length > Chart.Deepest || others > other.Chart.Deepest || Touches(other))
            {
                return null;
            }
            double depth = Chart.DepthOf(length), theirs = other.Chart.DepthOf(others), whole = Chart.Length;
            FaceStrip[] next = [.. all.Where(s => s != this && Touches(s) && lengthOf(s) is > 0 and var l && l <= s.Chart.Deepest)];

            // Where the chamfer next to the other one takes the face as well, it's the corner of those two that this one comes to, and not the other from across the face
            FaceStrip[] third = [.. all.Where(s => s != this && s != other && !Touches(s) && other.Touches(s) && s._concave == _concave && lengthOf(s) is > 0 and var l && l <= s.Chart.Deepest)];
            bool Taken(FaceStrip by, in Point3D point) => by.Chart.At(point) is var (along, into) && along > 0 && along < by.Chart.Length && into > 0 && into < by.Chart.DepthOf(lengthOf(by));
            if (Chart.IsFlat && other.Chart.IsFlat)
            {
                if (Chart.Way(0).Dot(other.Chart.Way(0)) > Facing)
                {
                    return null;
                }
                (double Place, double Depth) p = other.Chart.At(Chart.Point(0, depth)), q = other.Chart.At(Chart.Point(whole, depth));
                double from = 0, to = 1;
                foreach (FaceStrip beside in next.Where(static s => s.Chart.IsFlat))
                {
                    double a = beside.Chart.At(Chart.Point(0, depth)).Depth - lengthOf(beside), b = beside.Chart.At(Chart.Point(whole, depth)).Depth - lengthOf(beside);
                    if (a < 0 != b < 0)
                    {
                        (from, to) = a < 0 ? (Math.Max(from, a / (a - b)), to) : (from, Math.Min(to, a / (a - b)));
                    }
                }
                double start = other.Slant(0, theirs), end = other.Slant(other.Chart.Length, theirs);
                foreach ((double a, double b) in new[] { (p.Place - (start * p.Depth), q.Place - (start * q.Depth)),
                                                         (other.Chart.Length + (end * p.Depth) - p.Place, other.Chart.Length + (end * q.Depth) - q.Place), (p.Depth, q.Depth), (theirs - p.Depth, theirs - q.Depth) })
                {
                    // Where this is above nought, between the two ends
                    if (Math.Abs(b - a) <= 1e-12 * Math.Max(1, whole))
                    {
                        (from, to) = a > 1e-12 ? (from, to) : (1, 0);
                        continue;
                    }
                    double at = -a / (b - a);
                    (from, to) = b > a ? (Math.Max(from, at), to) : (from, Math.Min(to, at));
                }
                return (to - from) * whole > Tolerance && !Enumerable.Range(0, Samples).All(k => Chart.Point((from + ((to - from) * (k + 0.5) / Samples)) * whole, depth) is var point && third.Any(s => Taken(s, point)))
                    ? (from * whole, to * whole) : null;
            }
            double first = double.NaN, last = 0, step = whole / (2 * Samples), closest = double.PositiveInfinity, closestAt = 0;
            for (int k = 0; k < 2 * Samples; k++)
            {
                double place = step * (k + 0.5), left = Left(place);
                if (left < -1e-12)
                {
                    (first, last) = (double.IsNaN(first) ? place : first, place);
                }
                (closest, closestAt) = left < closest ? (left, place) : (closest, closestAt);
            }
            if (!double.IsNaN(first) || closest > step)
            {
                return double.IsNaN(first) ? null : (first, last);
            }

            // They may cross between two of the places asked: where they come closest, by thirds
            double low = Math.Max(0, closestAt - step), high = Math.Min(whole, closestAt + step);
            for (int n = 0; n < 60; n++)
            {
                double one = low + ((high - low) / 3), two = high - ((high - low) / 3);
                (low, high) = Left(one) <= Left(two) ? (low, two) : (one, high);
            }
            return Left((low + high) / 2) < -1e-12 ? ((low + high) / 2, (low + high) / 2) : null;

            // How much of the face is left at a place between this contact and the other's: below nought, they've crossed
            double Left(double place)
            {
                Point3D point = Chart.Point(place, depth);
                (double there, double deep) = other.Chart.At(point);
                return there > 0 && there < other.Chart.Length && deep > 0 && Chart.Way(place).Dot(other.Chart.Way(there)) < Facing && !next.Any(s => Taken(s, point)) && !third.Any(s => Taken(s, point))
                    ? deep - theirs : double.PositiveInfinity;
            }
        }
    }
}
