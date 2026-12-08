// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Booleans;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Fillets;

// The fillet's and the chamfer's result check by volume (decision 50001, placeholder): rounding or cutting an edge changes the
// solid only near the edge, between it and where the ball or the chamfer meets its faces. However a result was built, by ChFi3d
// or beside it, a volume that changed by more than every point within that reach of the edges together could hold is wrong,
// whatever the validity check says (the hollow sphere's floor rim, review 3 of lane splinebends: valid, and a fifth of the body).
internal static partial class FilletLimits
{
    // Volumes as Booleans measure them, a frozen shape's kept (BooleanVolumes.VolumeOf); the margin is theirs, of the larger
    // volume, for the integration on B-spline faces (decision 1861)
    private const double VolumeMargin = 1e-4;

    // Where the faces at an edge are this close to folding flat on one another, the reach is unbounded: no check
    private const double FoldedShut = 1e-3;

    /// <summary>The edges' reach for a fillet of these specs: how far from an edge its ball's contacts can be.</summary>
    internal static IEnumerable<(Edge Edge, double Reach)> FilletReaches(Shape solid, IEnumerable<FilletSpec> specs)
    {
        var neighbours = new Neighbours(solid);
        foreach (FilletSpec spec in specs)
        {
            double radius = Math.Max(spec.Radius, spec.EndRadius ?? 0.0);
            double sinHalf = HalfAngleSine(neighbours, spec.Edge, out _);

            // On planes the ball's centre is r / sin(α/2) from the edge, α the angle the faces make where the ball is, and its
            // contacts nearer; a radius more for curved faces, which move the contacts by less than the ball itself
            yield return (spec.Edge, sinHalf < FoldedShut ? double.PositiveInfinity : radius / sinHalf + radius);
        }
    }

    /// <summary>The edges' reach for a chamfer of these specs: how far from an edge its faces can meet the faces beside it.</summary>
    internal static IEnumerable<(Edge Edge, double Reach)> ChamferReaches(Shape solid, IEnumerable<ChamferSpec> specs, ChamferOptions options)
    {
        var neighbours = new Neighbours(solid);
        foreach (ChamferSpec spec in specs)
        {
            double sinHalf = HalfAngleSine(neighbours, spec.Edge, out double cosHalf);
            double reach;
            if (options.Mode != ChamferMode.Classic)
            {
                // A throat: the chamfer's plane that far from the edge, its legs throat / cos(α/2) along the faces
                reach = cosHalf < FoldedShut ? double.PositiveInfinity : spec.Distance / cosHalf;
            }
            else if (spec.Angle is { } angle)
            {
                // A length and an angle from the reference face: the other leg by the sine rule, in the triangle the faces make
                double opening = 2 * Math.Asin(Math.Min(1, sinHalf)), across = opening - angle;
                reach = across < FoldedShut ? double.PositiveInfinity : Math.Max(spec.Distance, spec.Distance * Math.Sin(angle) / Math.Sin(across));
            }
            else
            {
                reach = Math.Max(spec.Distance, spec.Distance2 ?? spec.Distance);
            }

            // On planes the chamfer's corners are that far from the edge, and the region it cuts within that of it; half as much
            // again for curved faces, whose contacts, that far along them, are nearer than that across
            yield return (spec.Edge, 1.5 * reach);
        }
    }

    /// <summary>
    /// A failure if <paramref name="made"/>'s volume differs from <paramref name="solid"/>'s by more than the points within each
    /// edge's reach of it can hold (a tube of that radius along it, and a ball's worth at its ends); null if not, or if there's no
    /// volume to compare: an open shell, an edge whose reach is unbounded, or a volume that couldn't be confirmed.
    /// </summary>
    internal static Diagnostic? VolumeChangeProblem(Shape solid, Shape made, IEnumerable<(Edge Edge, double Reach)> reaches, string what, string size)
    {
        if (solid.AllSolids().Length == 0 || made.AllSolids().Length == 0)
        {
            return null;
        }
        double most = 0;
        foreach ((Edge edge, double reach) in reaches)
        {
            if (!double.IsFinite(reach))
            {
                return null;
            }
            most += Math.PI * reach * reach * MeasureOperations.IntegrateLength(edge) + 4.0 / 3.0 * Math.PI * reach * reach * reach;
        }
        double before, after;
        try
        {
            before = BooleanVolumes.VolumeOf(solid);
            after = BooleanVolumes.VolumeOf(made);
        }
        catch (ArithmeticException)
        {
            return null; // not confirmed: nothing is proved either way (decision 2460)
        }
        double changed = Math.Abs(after - before);
        if (!double.IsFinite(changed) || changed <= most + VolumeMargin * Math.Max(Math.Abs(before), Math.Abs(after)))
        {
            return null;
        }
        return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
            $"{what} is wrong: its volume is {after:G6} where the shape's was {before:G6}, a change of {changed:G4}, and {size} on these edges can change it by at most {most:G4}."));
    }

    // The sine and the cosine of half the angle the faces of an edge make on the side the ball or the chamfer is on, each at its
    // least along the edge; 1 if the edge isn't between two faces
    private static double HalfAngleSine(Neighbours neighbours, Edge edge, out double cosHalf)
    {
        cosHalf = 1;
        IReadOnlyList<Face> faces = neighbours.Faces(edge);
        if (faces.Count != 2 || faces[0].IsSame(faces[1]) || Tool.Degenerated(edge))
        {
            return 1;
        }
        Tool.Range(edge, out double first, out double last);
        double sinHalf = 1;
        for (int i = 0; i <= 4; i++)
        {
            double t = first + (last - first) * (0.05 + 0.9 * i / 4);
            Vector3D n1 = OutwardAt(faces[0], edge, t), n2 = OutwardAt(faces[1], edge, t);
            if (n1.Magnitude <= 1e-12 || n2.Magnitude <= 1e-12)
            {
                continue;
            }
            // The outward normals: their angle is the faces' turn, π less the angle between the faces, on either side
            double dot = Math.Clamp(n1.Dot(n2) / (n1.Magnitude * n2.Magnitude), -1, 1);
            sinHalf = Math.Min(sinHalf, Math.Sqrt((1 + dot) / 2));
            cosHalf = Math.Min(cosHalf, Math.Sqrt((1 - dot) / 2));
        }
        return sinHalf;
    }
}
