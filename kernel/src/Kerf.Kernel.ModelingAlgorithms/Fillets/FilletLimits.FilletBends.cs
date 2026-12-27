// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// How large a fillet's radius can be where its edge bends in a plane beside it (decision 2974), as a chamfer's length can
/// (decision 1985). A rolling ball touches the plane at the edge stepped in square to itself by its contact there, the radius
/// times the corner's rate: along a convex circle of radius ρ, with the plane on the centre's side, that's the circle of
/// ρ − r·k, which closes to the centre at r·k = ρ; past it there is no ball that touches both faces along the edge, and the
/// fillet's surface would cross itself. Along an ellipse the stepped curve has a cusp past the tightest curvature, b²/a. OCCT
/// (8.0.1 and upstream's 3f3d32d9f3 alike) built valid solids there that were wrong by volume: upstream's trefoil slab, lobes of
/// radius 10, its top loop filleted 10 to 17.75, 68 to 1,360 mm³ low.
/// </summary>
internal static partial class FilletLimits
{
    /// <summary>One edge of a fillet's contour, on a plane where it bends with the face on its inside.</summary>
    /// <param name="Edge">The edge.</param>
    /// <param name="Radius">Its tightest radius of curvature in the plane.</param>
    /// <param name="ContactPerRadius">How far the ball's contact on the plane lies from the edge, for each unit of radius.</param>
    /// <param name="Tolerance">How closely the shape knows the edge: the largest of the face's, the edge's and its vertices'.</param>
    /// <param name="IsCircle">A circle, rather than an ellipse.</param>
    /// <param name="Contour">The contour of the fillet it lies on.</param>
    /// <param name="Judge">Beside a wall that is neither swept square to the plane nor revolved about its normal, where the ball
    /// touches it (decision 3132): the limit is where the ball cuts into it, not <c>Radius / ContactPerRadius</c>, which is then
    /// only the first guess at it, with the corner's rate at the tightest point.</param>
    public readonly record struct FilletBend(Edge Edge, double Radius, double ContactPerRadius, double Tolerance, bool IsCircle, int Contour, WallJudge? Judge = null)
    {
        /// <summary>The radius at which the contact closes to a point, or comes to a cusp.</summary>
        public double Limit => Judge?.Limit(Radius / ContactPerRadius) ?? Radius / ContactPerRadius;

        /// <summary>Whether a radius of <paramref name="radius"/> may reach this bend's limit: always for a bend of known limit;
        /// beside another wall, only where the ball comes within twice the margin of cutting into it, so that a radius far from its limit
        /// doesn't pay for finding it.</summary>
        public bool MayReach(double radius) => Judge is null || Judge.Reach(radius) >= 1 - 2 * WallJudge.Margin;

        /// <summary>The limit to nine places, never above it (beyond the last bits of its arithmetic): what's said fits, and
        /// what a radius within the band is taken as.</summary>
        public double Said => Math.Floor(Limit * 1e9 + 1e-3) / 1e9;

        /// <summary>The band about the limit, in units of radius.</summary>
        public double Band => Tolerance / ContactPerRadius;

        /// <summary>Past the limit by more than the band: proved not to fit.</summary>
        public bool Above(double radius) => radius > Limit + Band;
    }

    /// <summary>The bends in the contours <paramref name="fillet"/> has found, edges it carries on to along a tangent chain
    /// included: a convex circle or ellipse in a plane beside them, the other face beside it a cylinder or cone about the circle's
    /// axis, or a wall swept square to the plane. Empty where none, or where the shape can't be read.</summary>
    public static IReadOnlyList<FilletBend> FilletBends(Shape shape, MakeFillet fillet)
    {
        try
        {
            return FindFilletBends(shape, fillet);
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            // A shape this can't read has no limit it knows of: the algorithm's turn
            return [];
        }
    }

    private static List<FilletBend> FindFilletBends(Shape shape, MakeFillet fillet)
    {
        var bends = new List<FilletBend>();
        Neighbours? neighbours = null;
        for (int ic = 1; ic <= fillet.ContourCount; ic++)
        {
            int count = fillet.NbEdges(ic);
            for (int j = 1; j <= count; j++)
            {
                Edge edge = fillet.Edge(ic, j);
                // Only edges that bend can say anything, and a fillet of straight edges shouldn't pay for the map of faces
                if (new EdgeCurveAdaptor(edge).GetType() is not (CurveKind.Circle or CurveKind.Ellipse or CurveKind.BSplineCurve or CurveKind.BezierCurve))
                {
                    continue;
                }
                Cancellation.ThrowIfRequested();
                neighbours ??= new Neighbours(shape);
                IReadOnlyList<Face> faces = neighbours.Faces(edge);
                if (faces.Count != 2 || faces[0].IsSame(faces[1]))
                {
                    continue;
                }
                foreach ((Face plane, Face other) in new[] { (faces[0], faces[1]), (faces[1], faces[0]) })
                {
                    if (Bending(neighbours, edge, plane) is { } bend && ContactRate(neighbours, edge, plane, other, bend.IsCircle) is { } rate)
                    {
                        if (!bends.Any(b => b.Edge.IsSame(edge) && b.Radius == bend.Radius))
                        {
                            bends.Add(new FilletBend(edge, bend.Radius, rate, bend.Tolerance, bend.IsCircle, ic));
                        }
                    }
                    // Any other curve in a plane, or a circle or an ellipse beside another wall (decision 3130)
                    else if (neighbours.Normal(plane) is { } up)
                    {
                        bends.AddRange(CurveBend(neighbours, edge, plane, other, up, ic));
                    }
                }
            }
        }
        return bends;
    }

    // The ball's contact on the plane for each unit of radius, where the corner is the same all along the edge: in the section
    // through a circle's axis, a corner of two lines whose outward normals are θ apart, tan(θ/2); a wall swept square to the
    // plane, 1. Null for any other face beside it, where nothing is claimed
    private static double? ContactRate(Neighbours neighbours, Edge edge, Face plane, Face other, bool isCircle)
    {
        if (neighbours.Normal(plane) is not { } up)
        {
            return null;
        }
        var curve = new EdgeCurveAdaptor(edge);
        if (isCircle)
        {
            Circle3D circle = curve.Circle();
            Point3D at = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
            if (neighbours.Normal(other) is not null || RimNormal(neighbours, other, circle, at) is not { } side)
            {
                return null;
            }
            double theta = up.AngleRadiansTo(side);
            return theta < 1e-6 || theta > Math.PI - 1e-6 ? null : Math.Tan(theta / 2);
        }
        var surface = new FaceSurfaceAdaptor(other);
        return surface.GetType() == SurfaceKind.SurfaceOfExtrusion && Math.Abs(Math.Abs(surface.Direction().Dot(up)) - 1) <= 1e-9 ? 1.0 : null;
    }

    /// <summary>
    /// How a fillet stands against the bends of its contours, each contour judged by its own radius (decision 2974, review 1): the
    /// largest of its specs', at either end where it varies. Past a contour's tightest bend by more than its band, a refusal; within
    /// the band above it, a constant radius is taken as the limit (as a face's width's, decision 1898), as ChFi3d is right there
    /// and wrong at the band's edge; a radius that varies or differs along the contour isn't, and is refused past the limit.
    /// </summary>
    /// <returns>The refusal, or null and the specs to build (the same array where nothing is taken as a limit).</returns>
    public static Diagnostic? JudgeBends(IReadOnlyList<FilletBend> bends, MakeFillet fillet, EdgeFillet[] specs, IReadOnlyList<LawChain> chains, out EdgeFillet[] taken)
    {
        taken = specs;
        foreach (IGrouping<int, FilletBend> contour in bends.GroupBy(static b => b.Contour))
        {
            int[] own = [.. Enumerable.Range(0, specs.Length).Where(i => fillet.Contour(specs[i].Edge) == contour.Key)];
            if (own.Length == 0 || chains.Any(c => c.Chain is not null && c.Contour == contour.Key))
            {
                continue; // a radius law has been judged by its radius on each edge (ResolveLaws)
            }
            double radius = own.Max(i => specs[i].Largest);
            bool constant = own.All(i => !specs[i].Varies && specs[i].Radius == radius);
            // A bend beside a wall the ball is nowhere near cutting into can't be the one that limits this radius (decision 3132)
            FilletBend[] binding = [.. contour.Where(b => b.MayReach(radius))];
            if (binding.Length == 0)
            {
                continue;
            }
            FilletBend tightest = binding.MinBy(static b => b.Limit);
            EdgeFillet[] mine = [.. own.Select(i => specs[i])];
            if (tightest.Above(radius) || (!constant && radius > tightest.Said))
            {
                return BendError(tightest, binding, mine, radius);
            }
            if (radius > tightest.Said)
            {
                taken = taken == specs ? [.. specs] : taken;
                foreach (int i in own)
                {
                    taken[i] = specs[i] with { Radius = tightest.Said };
                }
            }
        }
        return null;
    }

    /// <summary>The error for a fillet past the tightest bend beside its contour, saying the most that fits, or, where a guard binds
    /// rather than a proof, the largest that Kerf can confirm.</summary>
    public static Diagnostic BendError(FilletBend tightest, IReadOnlyList<FilletBend> bends, EdgeFillet[] specs, double radius)
    {
        Edge[] named = [.. specs.Select(static s => s.Edge)];
        string them = named.Length == 1 ? "it" : "them";
        string least = Math.Round(tightest.Radius, 9).ToString("G12", CultureInfo.CurrentCulture);
        string what = tightest.IsCircle
            ? $"where its contact on a face beside {them} closes to the center of a convex arc of radius {least}"
            : tightest.Judge is null
            ? $"where its contact on a face beside {them} comes to a cusp at the tightest curvature of a convex curve, radius {least}"
            : tightest.Judge.Reason switch
            {
                WallReason.TurnsBack => $"where the ball's path along {them} turns back on itself, beside a convex curve whose tightest radius is {least}",
                WallReason.Closes => $"where its contact on the face beside {them} closes to the center of the rim of radius {least}",
                _ => $"where the ball cuts into a face beside {them} that curves more tightly than it, beside a convex curve whose tightest radius is {least}",
            };
        double limit = tightest.Said;
        string most = limit.ToString("G12", CultureInfo.CurrentCulture);
        string asked = radius.ToString("G6", CultureInfo.CurrentCulture);
        asked = asked == limit.ToString("G6", CultureInfo.CurrentCulture) ? radius.ToString("G15", CultureInfo.CurrentCulture) : asked;
        bool varies = specs.Any(static s => s.Varies) || specs.Any(s => s.Radius != specs[0].Radius);
        string size = varies ? $"reaching a radius of {asked}" : $"with a radius of {asked}";
        Shape[] shapes = [.. bends.Where(b => b.Above(radius) || radius > b.Said).Select(static b => b.Edge).DistinctBy(static e => e, ShapeHasher.Instance).Select(static e => (Shape)e)];
        // Where a guard binds, not a proof, the message says what Kerf can confirm, not what fits (decision 3134; the owner,
        // 7 December 2026): fillets past it can exist
        string message = tightest.Judge?.Reason switch
        {
            WallReason.Overhang =>
                $"The fillet {size} is larger than Kerf can confirm for {Edges(named)}: the largest it can confirm is {most}. Past it the ball's contact on the plane would lie beyond the edge's center of curvature (a convex curve whose tightest radius is {least}) beside a face that overhangs the plane or curves back under it, where Kerf can't confirm that the fillet is right.",
            WallReason.Unreached =>
                $"The fillet {size} is larger than Kerf can confirm for {Edges(named)}: the largest it can confirm is {most}. Past it no ball touches both the plane and the face beside {them} before that face ends at a sharp edge, or the face lets no larger ball in.",
            _ => $"The fillet {size} is too large for {Edges(named)}: the most that fits is {most}, {what}.",
        };
        return Diagnostic.Error(FilletDiagnostics.TooLarge, message)
                         .WithShapes(shapes)
                         .WithValue(DiagnosticValue.Limit, limit);
    }
}
