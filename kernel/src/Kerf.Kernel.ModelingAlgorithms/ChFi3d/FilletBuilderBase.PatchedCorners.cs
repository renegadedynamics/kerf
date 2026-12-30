// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

#nullable disable warnings

using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Engine.Fillets.Builder_0;

namespace Kerf.Engine.Fillets;

/// <summary>A corner filled with a patch that isn't what the ball leaves there (Kerf, decisions 86505 and 87301).</summary>
/// <param name="Corner">The corner, a vertex of the shape filleted.</param>
/// <param name="SharpEdges">How many sharp edges meet there.</param>
/// <param name="Rounds">How many of them are rounded.</param>
/// <param name="Off">How far the balls that touch the patch are from resting on the faces round the corner: the most.</param>
/// <param name="Radius">The smallest radius there.</param>
/// <param name="Refused">Whether the fillet was refused for it.</param>
internal readonly record struct PatchedCorner(Vertex Corner, int SharpEdges, int Rounds, double Off, double Radius, bool Refused);

// Kerf (decision 86505): the corners of two rounds that were filled with a patch, checked against the ball. Not a port.
internal partial class FilletBuilderBase
{
    /// <summary>
    /// The furthest a patch at a corner of two rounds may be from where the rounds' own ball would leave it, as a share of the
    /// radius: right patches measured up to 0.033 of it, wrong ones from 0.075.
    /// </summary>
    private const double PatchOffBall = 0.05;

    /// <summary>
    /// The same at a corner of more than three edges, where the fillet is built and the corner warned of (decision 87301).
    /// </summary>
    private const double ManyEdgePatchOffBall = 0.01;

    /// <summary>
    /// The same where the corner should be the mitre: a patch never is one, and between faces that turn little it measures nearer than it is (decision 87309).
    /// </summary>
    private const double PatchForMitre = 1e-4;

    private readonly List<PatchedCorner> _patchesOff = [];

    // Corners where two rounds meet round an edge that turns the other way and the mitre OCCT wants there wasn't found (decision 87311)
    private readonly List<Vertex> _patchedPivots = [];

    /// <summary>The corners where two rounds meet round an edge that turns the other way, filled with a patch: the ball turns on that edge
    /// from one round to the other, and the patch has been checked against it (decision 87311).</summary>
    internal IReadOnlyList<Vertex> PatchedPivots => _patchedPivots;

    /// <summary>Each vertex that was given a surface of its own by the last <see cref="Compute"/>, with the edges blended there: those of every
    /// blend that ends at it or runs through it (decision 95101).</summary>
    internal IEnumerable<(Vertex At, List<Edge> Blended)> PatchedVertices()
    {
        for (int j = 1; j <= _vDataMap.Extent(); j++)
        {
            Vertex corner = _vDataMap.FindKey(j);
            if (_eviMap.ContainsKey(corner) && EdgesAt(corner).FindAll(e => Contains(e, out _) > 0) is { Count: > 1 } blended)
            {
                yield return (corner, blended);
            }
        }
    }

    /// <summary>Whether a sharp edge at a vertex isn't among these.</summary>
    internal bool LeavesSharp(Vertex corner, List<Edge> blended) =>
        EdgesAt(corner).Exists(e => !blended.Exists(b => b.IsSame(e)) && !IsSmooth(e, ChFi3d.SmoothAngle));

    /// <summary>Whether a concave edge at a vertex isn't among these.</summary>
    internal bool LeavesConcave(Vertex corner, List<Edge> blended) =>
        EdgesAt(corner).Exists(e => !blended.Exists(b => b.IsSame(e)) && Distinct<Face>(_efMap[e], static s => ShapeCasts.Face(s)) is [var one, var two]
                                    && ChFi3d.DefineConnectType(e, one, two, 1e-4, true) == TypeOfConcavity.Concave);

    private List<Edge> EdgesAt(Vertex corner) => Distinct<Edge>(_veMap[corner], static s => ShapeCasts.Edge(s));

    // Corners of three edges whose mitre wasn't found, filled with a patch that isn't kept unless the ball vouches for it (decision 95901)
    private readonly List<Vertex> _missedMitres = [];

    // A mitre that couldn't be found (decision 86502) mostly leaves a patch that stands off both rounds, but not always: where the third edge
    // hardly turns, as between two strips of a loft, patch and mitre are one but for what the ball can't tell; and round an edge that turns the
    // other way the ball turns on that edge, and the mitre isn't its skin (decision 87311). So a corner of three edges is filled and the patch
    // checked at the end, and refused with its reason where it is off. Others are refused here
    private protected bool RefuseMissedMitre(int index)
    {
        if (!_miterFailed)
        {
            return false;
        }
        Vertex corner = _vDataMap.FindKey(index);
        if (ChFi3d_NumberOfSharpEdges(corner, _veMap, _efMap) != 3)
        {
            return true;
        }
        _miterFailed = false;
        _missedMitres.Add(corner);
        if (!EdgesAlike(corner))
        {
            _patchedPivots.Add(corner);
        }
        return false;
    }

    /// <summary>Whether a corner that OCCT fills with a plate fails instead, which costs next to nothing (decision 87302).</summary>
    internal bool StopAtPlates { get; set; }

    /// <summary>The corners the last <see cref="Compute"/> filled with a patch that is off the ball.</summary>
    internal IReadOnlyList<PatchedCorner> PatchesOffTheBall => _patchesOff;

    // A patch where one round ends, or two meet, at a corner whose edges are all convex or all concave stands for the skin the
    // rolling ball leaves there, so a ball of a round's radius that touches it rests on two of the faces round the corner. Where a
    // patch isn't so, the corner is one that couldn't be built, and is refused as such. Where the edges differ the patch joins a
    // convex round to a concave one, or goes round an edge, and where three rounds or more meet it can be a blend between them:
    // those aren't checked. Where more than three edges meet OCCT blends the rounds too, and nearly every such patch is off the
    // ball: those fillets are built, and each such corner noted for a warning (decision 87301); but where two rounds meet and a mitre
    // was mended, without which the fillet wasn't built, it is refused (decision 86508)
    private void RefusePatchesOffTheBall()
    {
        bool mended = _miterMended;
        _miterMended = false;
        _patchesOff.Clear();
        for (int j = 1; j <= _vDataMap.Extent(); j++)
        {
            Vertex corner = _vDataMap.FindKey(j);
            bool missed = _missedMitres.Exists(m => m.IsSame(corner));
            if (!_eviMap.ContainsKey(corner))
            {
                if (missed)
                {
                    Refuse(corner, 3, _vDataMap[j].Extent(), double.PositiveInfinity, double.NaN); // filled with nothing of its own
                }
                continue;
            }
            int sharp = ChFi3d_NumberOfSharpEdges(corner, _veMap, _efMap);
            if (sharp > 3)
            {
                if (NoteManyEdgePatch(corner, _vDataMap[j], sharp) is { } off && mended && _vDataMap[j].Extent() == 2
                    && off.Off > PatchOffBall * off.Radius && EdgesAlike(corner))
                {
                    _patchesOff[^1] = off with { Refused = true };
                    _badvertices.Append(corner);
                    _hasresult = false;
                    _done = false;
                }
                continue;
            }
            if (sharp != 3 || _vDataMap[j].Extent() > 2 || !(EdgesAlike(corner) || _patchedPivots.Exists(p => p.IsSame(corner))))
            {
                continue;
            }
            List<double> radii = [];
            bool rounds = true;
            for (NCollection_List<Stripe>.Iterator it = new(_vDataMap[j]); it.More(); it.Next())
            {
                rounds &= AddRadiiNear(corner, it.Value(), radii);
            }
            if (!rounds)
            {
                if (missed)
                {
                    Refuse(corner, sharp, _vDataMap[j].Extent(), double.PositiveInfinity, double.NaN); // no ball to hold it to
                }
                continue;
            }
            List<Face> around = Distinct<Face>(_vfMap[corner], s => ShapeCasts.Face(s));
            if (!missed && _vDataMap[j].Extent() == 1 && !around.TrueForAll(static f => Tool.Surface(f) is ElementarySurface))
            {
                continue; // one round runs on past the faces' ends, where a free-form face says nothing of where the ball would rest
            }
            double worst = 0.0;
            bool asked = false;
            foreach (int surface in _eviMap[corner])
            {
                foreach (Shape made in _coup.NewFaces(surface))
                {
                    asked = true;
                    // The feet found by stepping from the corner, which costs next to nothing; the kernel's own distance has the last word
                    Face patch = ShapeCasts.Face(made);
                    if (missed || OffTheBall(patch, corner, around, radii, false) > PatchOffBall)
                    {
                        worst = Math.Max(worst, OffTheBall(patch, corner, around, radii, true, missed ? double.PositiveInfinity : 0.0));
                    }
                }
            }
            // Where one round alone ends and the solid is broken as well, the checks on the result find that and say more: a round past
            // the ends of both faces is proved and warned of there, or refused as too large
            if (missed && !asked)
            {
                worst = double.PositiveInfinity;
            }
            if (worst > PatchOffBall && (_vDataMap[j].Extent() == 2 || new Analyzer(_shapeResult).IsValid()))
            {
                Refuse(corner, sharp, _vDataMap[j].Extent(), worst * radii.Min(), radii.Min());
            }
            else if (missed && !_patchedPivots.Exists(p => p.IsSame(corner)))
            {
                // A patch in the mitre's place is said to be there however near it measures, as at a corner of more edges (decision 87309)
                _patchesOff.Add(new PatchedCorner(corner, sharp, _vDataMap[j].Extent(), worst * radii.Min(), radii.Min(), false));
            }
        }

        // Four edges or more, of which some are nearly smooth and not counted as sharp: what passed above is noted by the finer measure
        for (int j = 1; _done && j <= _vDataMap.Extent(); j++)
        {
            Vertex corner = _vDataMap.FindKey(j);
            if (_eviMap.ContainsKey(corner) && _vDataMap[j].Extent() <= 2
                && Distinct<Edge>(_veMap[corner], static s => ShapeCasts.Edge(s)).FindAll(e => Distinct<Face>(_efMap[e], static s => ShapeCasts.Face(s)).Count == 2) is { Count: > 3 } edges
                && ChFi3d_NumberOfSharpEdges(corner, _veMap, _efMap) <= 3 && EdgesAlike(corner))
            {
                NoteManyEdgePatch(corner, _vDataMap[j], edges.Count);
            }
        }
    }

    private void Refuse(Vertex corner, int sharp, int rounds, double off, double radius)
    {
        _patchesOff.Add(new PatchedCorner(corner, sharp, rounds, off, radius, true));
        _badvertices.Append(corner);
        _hasresult = false;
        _done = false;
    }

    // Where the part can't be put together round such a patch the engine throws, and says nothing: the corners do (decision 95901)
    private void RefuseMissedMitres()
    {
        _patchesOff.Clear();
        foreach (Vertex corner in _missedMitres)
        {
            Refuse(corner, 3, 2, double.PositiveInfinity, double.NaN);
        }
    }

    // The corners where a chain of rounds ends and nothing was made that closes it, though none said so: its end has no point there. Putting the
    // part together throws then, and says nothing: the corners do (decision 95904)
    private bool RefuseOpenEnds()
    {
        List<Vertex> open = [];
        for (int j = 1; j <= _vDataMap.Extent(); j++)
        {
            Vertex corner = _vDataMap.FindKey(j);
            for (NCollection_List<Stripe>.Iterator it = new(_vDataMap[j]); it.More(); it.Next())
            {
                Stripe stripe = it.Value();
                if ((stripe.Spine().FirstVertex().IsSame(corner) && (stripe.IndexFirstPointOnS1() == 0 || stripe.IndexFirstPointOnS2() == 0))
                    || (stripe.Spine().LastVertex().IsSame(corner) && (stripe.IndexLastPointOnS1() == 0 || stripe.IndexLastPointOnS2() == 0)))
                {
                    open.Add(corner);
                    break;
                }
            }
        }
        if (open.Count == 0)
        {
            return false;
        }
        _patchesOff.Clear();
        open.ForEach(corner => _badvertices.Append(corner));
        _hasresult = false;
        _done = false;
        return true;
    }

    // A patch at a corner of more than three edges, measured: noted where it's off the ball by more than a hundredth of the radius
    // (decision 87301). Every surface made for a corner is asked, so that what was built exactly passes
    private PatchedCorner? NoteManyEdgePatch(Vertex corner, NCollection_List<Stripe> stripes, int sharp)
    {
        List<double> radii = [];
        List<(Face One, Face Two, List<double> Radii)> rests = [];
        List<Edge> rounded = [];
        foreach (Stripe stripe in stripes)
        {
            List<double> own = [];
            if (stripe.Spine() is not FilSpine spine || !AddRadiiNear(corner, stripe, own))
            {
                return null; // a chamfer, or a law that isn't known
            }
            // A closed round can start and end here, and is in the list twice
            foreach (int k in new[] { 1, spine.EdgeCount })
            {
                Edge edge = spine.Edges(k);
                if (Distinct<Vertex>(VerticesOf(edge), static s => ShapeCasts.Vertex(s)).Exists(v => v.IsSame(corner)) && !rounded.Exists(e => e.IsSame(edge)))
                {
                    rounded.Add(edge);
                    if (Distinct<Face>(_efMap[edge], static s => ShapeCasts.Face(s)) is [var one, var two])
                    {
                        rests.Add((one, two, own));
                    }
                }
            }
            radii.AddRange(own);
        }
        List<Face> around = Distinct<Face>(_vfMap[corner], static s => ShapeCasts.Face(s));

        // The ball of each round rests on the two faces beside its own edge. Where every edge is rounded by one radius a ball may also roll
        // from one round to the next, on two faces that don't meet in an edge, but not on the two beside an edge left sharp. Otherwise the
        // corner should be the mitre, which a patch never is, so that one in its place is said to be there however near it measures: between
        // faces that turn little, a patch 0.05 of the radius off measured under 0.01 (decision 87309)
        bool ball = rounded.Count >= sharp && radii.Max() - radii.Min() < Tolerances.Linear;
        double passed = ball || rounded.Count < 2 ? ManyEdgePatchOffBall : PatchForMitre;
        if (rounded.Count > 2 && ball)
        {
            List<Edge> sharps = Distinct<Edge>(_veMap[corner], static s => ShapeCasts.Edge(s)).FindAll(e => !rounded.Exists(r => r.IsSame(e)));
            rests.Clear();
            for (int a = 0; a < around.Count; a++)
            {
                for (int b = a + 1; b < around.Count; b++)
                {
                    if (!sharps.Exists(e => Distinct<Face>(_efMap[e], static s => ShapeCasts.Face(s)) is [var one, var two]
                                            && ((one.IsSame(around[a]) && two.IsSame(around[b])) || (one.IsSame(around[b]) && two.IsSame(around[a])))))
                    {
                        rests.Add((around[a], around[b], radii));
                    }
                }
            }
        }
        if (rests.Count == 0)
        {
            return null;
        }
        double worst = 0.0, least = radii.Min();
        foreach (int surface in _eviMap[corner])
        {
            foreach (Shape made in _coup.NewFaces(surface))
            {
                worst = Math.Max(worst, OffTheRests(ShapeCasts.Face(made), corner, rests, ManyEdgePatchOffBall * least));
            }
        }
        if (!(worst > passed * least))
        {
            return null;
        }
        PatchedCorner noted = new(corner, sharp, rounded.Count, worst, least, false);
        _patchesOff.Add(noted);
        return noted;
    }

    private static NCollection_List<Shape> VerticesOf(Edge edge)
    {
        NCollection_List<Shape> vertices = new();
        for (Explorer explorer = new(edge, ShapeKind.Vertex); explorer.More(); explorer.Next())
        {
            vertices.Append(explorer.Current());
        }
        return vertices;
    }

    // How far the balls that touch the patch, at its middle and at quarters of the way from there to each edge's own quarters, are from
    // resting on two faces that a round there rolls on: the most, a length. The feet are found by stepping from the corner. On a curved
    // face they can be another branch's, or not be found, so where that says more than small the kernel's distance to the face itself is
    // asked too, and the nearer taken
    private static double OffTheRests(Face patch, Vertex corner, List<(Face One, Face Two, List<double> Radii)> rests, double small)
    {
        bool curved = rests.Exists(static r => Tool.Surface(r.One) is not PlaneSurface || Tool.Surface(r.Two) is not PlaneSurface);
        List<Point2D> edge = [];
        for (Explorer edges = new(patch, ShapeKind.Edge); edges.More(); edges.Next())
        {
            if (Tool.CurveOnSurface(ShapeCasts.Edge(edges.Current()), patch, out double first, out double last) is { } curve)
            {
                for (int k = 1; k <= 3; k++)
                {
                    edge.Add(curve.Value(first + (last - first) * k / 4));
                }
            }
        }
        if (edge.Count == 0)
        {
            return 0.0;
        }
        Point2D middle = new(edge.Average(p => p.X), edge.Average(p => p.Y));
        var surface = Tool.Surface(patch);
        int side = 0; // the balls' side of the patch, found at its middle
        double worst = Off(middle, 0.0);
        foreach (Point2D p in edge)
        {
            for (int k = 1; k <= 3; k++)
            {
                worst = Math.Max(worst, Off(new(middle.X + (p.X - middle.X) * k / 4, middle.Y + (p.Y - middle.Y) * k / 4), worst));
            }
        }
        return worst;

        double Off(Point2D uv, double worst)
        {
            surface.D1(uv.X, uv.Y, out Point3D p, out Vector3D du, out Vector3D dv);
            Vector3D normal = du.Cross(dv);
            if (normal.Magnitude < 1e-12)
            {
                return 0.0;
            }
            normal /= normal.Magnitude;
            double least = Least(false);
            return curved && least > Math.Max(small, worst) ? Math.Min(least, Least(true)) : least;

            double Least(bool exact)
            {
                double least = double.PositiveInfinity;
                int[] ways = side == 0 ? [-1, 1] : [side];
                foreach ((Face one, Face two, List<double> radii) in rests)
                {
                    foreach (double radius in radii.Distinct())
                    {
                        foreach (int way in ways)
                        {
                            Point3D centre = p + way * radius * normal;
                            double From(Face face) => Math.Abs((exact ? Distance(centre, face) : DistanceNear(centre, face, corner)) - radius);
                            double off = From(one);
                            off = off < least ? Math.Max(off, From(two)) : off;
                            if (off < least)
                            {
                                (least, side) = (off, way);
                            }
                        }
                    }
                }
                return least;
            }
        }
    }

    // The radii the ball of a round has near one of its ends: its own, or where it changes those of its law from the end to three
    // radii along; false where it isn't known
    private static bool AddRadiiNear(Vertex corner, Stripe stripe, List<double> radii)
    {
        if (stripe.Spine() is not FilSpine spine)
        {
            return false;
        }
        if (spine.IsConstant())
        {
            radii.Add(spine.Radius());
            return true;
        }
        bool first = spine.FirstVertex().IsSame(corner);
        double end = first ? spine.FirstParameter() : spine.LastParameter(), along = (first ? spine.LastParameter() : spine.FirstParameter()) - end;
        if (spine.ElSpine(end) is not { } part || spine.Law(part) is not { } law)
        {
            return false;
        }
        double reach = Math.CopySign(Math.Min(Math.Abs(along), 3 * law.Value(end)), along);
        for (int k = 0; k <= 8; k++)
        {
            radii.Add(law.Value(end + reach * k / 8));
        }
        return true;
    }

    /// <summary>
    /// The corners where contours end, before anything is built: how many sharp edges meet at each, and the contours' ends there, each with
    /// the edge it ends by, whether that is convex, concave or neither, and its radius, not a number where it changes (a contour that starts and
    /// ends at a corner is there twice). None at all where no corner of more than three edges has two contours ending there or more, unless <paramref name="all"/> are asked for.
    /// </summary>
    internal List<(Vertex Corner, int SharpEdges, List<(int Contour, Edge Edge, TypeOfConcavity Kind, double Radius)> Ends)> ContourCorners(bool all)
    {
        List<(Vertex Corner, int SharpEdges, List<(int Contour, Edge Edge, TypeOfConcavity Kind, double Radius)> Ends)> corners = [];
        int contour = 0;
        for (NCollection_List<Stripe>.Iterator it = new(_listStripe); it.More(); it.Next())
        {
            contour++;
            if (it.Value().Spine() is not { IsPeriodic: false } spine)
            {
                continue;
            }
            foreach ((Vertex vertex, Edge edge) in new[] { (spine.FirstVertex(), spine.Edges(1)), (spine.LastVertex(), spine.Edges(spine.EdgeCount)) })
            {
                int at = corners.FindIndex(c => c.Corner.IsSame(vertex));
                if (at < 0)
                {
                    at = corners.Count;
                    corners.Add((vertex, _veMap.Contains(vertex) ? ChFi3d_NumberOfSharpEdges(vertex, _veMap, _efMap) : 0, []));
                }
                corners[at].Ends.Add((contour, edge, TypeOfConcavity.Other, spine is FilSpine round && round.IsConstant() ? round.Radius() : double.NaN));
            }
        }
        if (!all && !corners.Exists(static c => c.SharpEdges > 3 && c.Ends.Count > 1))
        {
            return [];
        }
        foreach (var (_, _, ends) in corners)
        {
            for (int i = 0; i < ends.Count; i++)
            {
                if (Distinct<Face>(_efMap[ends[i].Edge], static s => ShapeCasts.Face(s)) is [var one, var two])
                {
                    ends[i] = ends[i] with { Kind = ChFi3d.DefineConnectType(ends[i].Edge, one, two, 1e-4, true) };
                }
            }
        }
        return corners;
    }

    // Whether the sharp edges at a corner are all convex, or all concave
    internal bool EdgesAlike(Vertex corner)
    {
        TypeOfConcavity? all = null;
        foreach (Edge edge in Distinct<Edge>(_veMap[corner], s => ShapeCasts.Edge(s)))
        {
            if (Tool.Degenerated(edge))
            {
                continue;
            }
            List<Face> faces = Distinct<Face>(_efMap[edge], s => ShapeCasts.Face(s));
            TypeOfConcavity kind = faces.Count == 2 ? ChFi3d.DefineConnectType(edge, faces[0], faces[1], 1e-4, true) : TypeOfConcavity.Tangential;
            if (kind is TypeOfConcavity.Tangential)
            {
                continue; // a seam, or a smooth edge
            }
            if (kind is not (TypeOfConcavity.Convex or TypeOfConcavity.Concave) || (all is not null && all != kind))
            {
                return false;
            }
            all = kind;
        }
        return all is not null;
    }

    private static List<T> Distinct<T>(NCollection_List<Shape> shapes, Func<Shape, T> cast) where T : struct
    {
        List<Shape> seen = [];
        List<T> distinct = [];
        for (NCollection_List<Shape>.Iterator it = new(shapes); it.More(); it.Next())
        {
            Shape shape = it.Value();
            if (!seen.Exists(s => s.IsSame(shape)))
            {
                seen.Add(shape);
                distinct.Add(cast(shape));
            }
        }
        return distinct;
    }

    // How far the balls that touch the patch at its middle, and half way from there to the middle of each edge, are from resting on
    // two of the faces: the most, as a share of the radius; unknown where the patch has no edge or no normal to measure by
    private static double OffTheBall(Face patch, Vertex corner, List<Face> around, List<double> radii, bool exact, double unknown = 0.0)
    {
        List<Point2D> edge = [];
        for (Explorer edges = new(patch, ShapeKind.Edge); edges.More(); edges.Next())
        {
            var curve = Tool.CurveOnSurface(ShapeCasts.Edge(edges.Current()), patch, out double first, out double last);
            if (curve is not null)
            {
                edge.Add(curve.Value((first + last) / 2));
            }
        }
        if (edge.Count == 0)
        {
            return unknown;
        }
        Point2D middle = new(edge.Average(p => p.X), edge.Average(p => p.Y));
        var surface = Tool.Surface(patch);
        int side = 0; // the balls' side of the patch, found at its middle
        double worst = Off(middle);
        foreach (Point2D p in edge)
        {
            worst = Math.Max(worst, Off(new((p.X + middle.X) / 2, (p.Y + middle.Y) / 2)));
        }
        return worst;

        double Off(Point2D uv)
        {
            surface.D1(uv.X, uv.Y, out Point3D p, out Vector3D du, out Vector3D dv);
            Vector3D normal = du.Cross(dv);
            if (normal.Magnitude < 1e-12)
            {
                return unknown;
            }
            normal /= normal.Magnitude;
            double least = double.PositiveInfinity;
            int[] ways = side == 0 ? [-1, 1] : [side];
            foreach (double radius in radii.Distinct())
            {
                foreach (int way in ways)
                {
                    double off = OffRest(p + way * radius * normal, radius);
                    if (off < least)
                    {
                        (least, side) = (off, way);
                    }
                }
            }
            return least;
        }

        // How far a ball is from resting on the second nearest of the faces, as a share of its radius
        double OffRest(Point3D centre, double radius)
        {
            double nearest = double.PositiveInfinity, second = double.PositiveInfinity;
            foreach (Face face in around)
            {
                double off = Math.Abs((exact ? Distance(centre, face) : DistanceNear(centre, face, corner)) - radius) / radius;
                (nearest, second) = off < nearest ? (off, nearest) : (nearest, Math.Min(second, off));
            }
            return second;
        }
    }

    private static double Distance(Point3D p, Face face)
    {
        var distance = new DistanceShapeShape(new MakeVertex(p).InternalVertex(), face);
        return distance.IsDone && distance.SolutionCount > 0 ? distance.Value() : double.PositiveInfinity;
    }

    // The distance to the face's surface, carried on past the face, at the foot reached from the corner; infinite where none is
    private static double DistanceNear(Point3D p, Face face, Vertex corner)
    {
        var surface = Tool.Surface(face);
        Point2D uv = Tool.Parameters(corner, face);
        double u = uv.X, v = uv.Y;
        for (int i = 0; i < 20; i++)
        {
            surface.D1(u, v, out Point3D foot, out Vector3D du, out Vector3D dv);
            Vector3D to = new(foot, p);
            double a = du.Dot(du), b = du.Dot(dv), c = dv.Dot(dv), det = a * c - b * b;
            if (!(det > 1e-12 * a * c))
            {
                break;
            }
            double alongU = to.Dot(du), alongV = to.Dot(dv);
            double stepU = (alongU * c - alongV * b) / det, stepV = (alongV * a - alongU * b) / det;
            if ((stepU * du + stepV * dv).Magnitude < 1e-4 * to.Magnitude)
            {
                return to.Magnitude;
            }
            u += stepU;
            v += stepV;
        }
        return double.PositiveInfinity;
    }
}
