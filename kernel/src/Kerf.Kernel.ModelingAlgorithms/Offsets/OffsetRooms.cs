// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Whether an offset inwards lost a room with the shells the engine threw away (decision 89303). It keeps the shells of the moved
/// faces that close, and drops any other without a word, taking it for one the offset swallows. Where a solid has several rooms and
/// one's faces were cut wrongly, that room is dropped so, and the solid comes out valid with the room filled in.
/// </summary>
/// <remarks>
/// The faces dropped lie where the rooms' walls would, so points of them are looked at: one at least the thickness from every
/// kept face, with a point just past it in the solid that the wall must leave empty and doesn't, is of a room that was lost. That
/// is proof. Nothing is asked where nothing was dropped, and a room too small for the points can still be missed.
/// </remarks>
internal static class OffsetRooms
{
    // Points a side of a dropped face's parameters
    private const int Across = 16;

    // Of the distance, how far past the wall the point asked about is
    private const double Past = 0.02;

    /// <summary>The error saying where a room was lost, or null.</summary>
    internal static Diagnostic? Lost(Shape input, IReadOnlyCollection<Face> openings, double distance, JoinKind join, IReadOnlyList<Face> dropped, Shape result, bool isWall, string what)
    {
        if (distance >= 0 || dropped.Count == 0 || result.IsDefault || input.AllSolids().Length == 0)
        {
            return null;
        }
        double wall = -distance, more = Math.Max(Past * wall, 100 * Tolerances.Linear);
        BoundingBox box = input.BoundsOrThrow(optimal: false);
        Face[] kept = [.. input.AllFaces().Where(f => !openings.Any(o => o.IsSame(f)))];
        var from = new FaceDistances(kept);
        OffsetWalls? walls = null;
        foreach (Face face in dropped)
        {
            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            if (!(double.IsFinite(u0) && double.IsFinite(u1) && double.IsFinite(v0) && double.IsFinite(v1)))
            {
                continue;
            }
            FaceSurfaceAdaptor surface = new(face, false);
            for (int k = 0; k < Across * Across; k++)
            {
                surface.D1(u0 + (u1 - u0) * (k % Across + 0.5) / Across, v0 + (v1 - v0) * (k / Across + 0.5) / Across, out Point3D on, out Vector3D du, out Vector3D dv);
                Vector3D normal = du.Cross(dv);
                if (!(normal.Magnitude > 1e-12) || !Holds(box, on) || !from.AllPast(on, wall - more / 4))
                {
                    continue;
                }
                normal *= 2 * more / normal.Magnitude;
                foreach (Point3D past in (ReadOnlySpan<Point3D>)[on + normal, on - normal])
                {
                    if (from.AllPast(past, wall + more) && KeptClassifiers.Decided(result, past, Tolerances.Linear) == (isWall ? Containment.In : Containment.Out)
                        && KeptClassifiers.Decided(input, past, Tolerances.Linear) == Containment.In
                        && (walls ??= new OffsetWalls(input, kept, openings, distance, join)).Beyond(past, more) is not null)
                    {
                        return Diagnostic.Error(OffsetDiagnostics.FaceLeftOut, FormattableString.Invariant(
                            $"{what} is wrong: a room in it, at {LocalFrame.Said(past, "G6")}, further than {wall:G6} from every face kept, was lost, so it would be filled in."));
                    }
                }
            }
        }
        return null;
    }

    private static bool Holds(in BoundingBox box, in Point3D p) =>
        p.X >= box.Minimum.X && p.X <= box.Maximum.X && p.Y >= box.Minimum.Y && p.Y <= box.Maximum.Y && p.Z >= box.Minimum.Z && p.Z <= box.Maximum.Z;
}
