// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Meshing;

/// <summary>
/// Kerf (lane MESHWARN, decision 54001): a closed solid's mesh against the solid, by volume. The mesher bounds how far the
/// mesh is from the surface (the deflection), not the volume it holds, and a deflection taken from the box's diagonal can be
/// coarse for a part's thin features: a ruled loft of ellipses 5 × 0.5 meshed 7.86% short with every point within 0.90 of
/// its deflection (decision 44001). So each closed solid's mesh volume is compared with the solid's, and a mesh short by
/// more than <see cref="Threshold"/> of it warns, <see cref="MeshDiagnostics.VolumeShort"/>.
/// </summary>
internal static class MeshVolumes
{
    /// <summary>
    /// The share of the solid's volume a mesh may fall short by before it warns (decision 54002): 5%. Measured, ordinary
    /// parts and the gallery's models lose at most 1.4% at every default Kerf has (the kernel's and the writers' 0.001 and
    /// 0.5 radians, the modelling layer's 0.1% of the diagonal and 0.2 radians, its exporters' 0.01 and 0.1 radians), and
    /// at most 4.4% (a sphere) where the angle alone governs the mesh, at any deflection; the review's thin loft loses
    /// 7.86% at a 1,500th of its diagonal and 12.8% at the modelling layer's default. A bound from the deflection alone,
    /// the area times it, can't be the threshold: that loft's loss is 0.14 of it.
    /// </summary>
    internal const double Threshold = 0.05;

    /// <summary>A closed solid's mesh, read while the meshes are on the faces: its place among the shape's solids, its
    /// signed volume and its area, and the sum of each face's area times the deflection it was meshed to.</summary>
    internal readonly record struct SolidMesh(int Index, double Volume, double Area, double AreaTimesDeflection);

    /// <summary>
    /// The closed solids of <paramref name="meshed"/> and their meshes' volumes, read from its faces' triangulations (in the
    /// mesher's working overlay, or on a meshed copy): each solid by its place among the distinct solids, which is
    /// <paramref name="meshed"/>'s and the input's alike, as the shape meshed is the input or a copy of the same structure.
    /// Only its forward and reversed faces count, as only they count in its volume (OCCT's <c>BRepGProp</c>): an internal or
    /// external face or shell bounds nothing. A solid is left out where those faces aren't closed (an edge, not degenerate,
    /// used by them an odd number of times: an open shell has no volume to compare), or where one of them holds no triangle
    /// (the mesher's <see cref="MeshDiagnostics.FacesNotMeshed"/> says that).
    /// </summary>
    /// <param name="meshed">The shape whose faces hold the triangulations.</param>
    /// <param name="deflection">The deflection asked, for a mesh of absolute deflection; null where it is relative, so
    /// each face's own is read from its triangulation.</param>
    internal static List<SolidMesh> Read(in Shape meshed, double? deflection)
    {
        var found = new List<SolidMesh>();
        var solids = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(meshed, ShapeKind.Solid, solids);
        int index = 0;
        foreach (Shape solid in solids)
        {
            if (Measured(solid, deflection) is { } read)
            {
                found.Add(read with { Index = index });
            }

            index++;
        }

        return found;
    }

    // A closed solid's mesh: volume, area and the sum of area times deflection; null where the solid isn't closed or a face
    // of it holds no triangle
    private static SolidMesh? Measured(in Shape solid, double? deflection)
    {
        // The faces that bound it: forward and reversed, as its volume counts them (MassPropertiesBuilder.VolumeProperties,
        // OCCT's BRepGProp); an internal or external face, or a whole such shell, is left out of both (review 1's F1: a box
        // with an internal sphere's shell read 27% short, or masked a shortfall as 27% over)
        var bounding = new List<Shape>();
        for (var faces = new Explorer(solid, ShapeKind.Face); faces.More(); faces.Next())
        {
            Shape face = faces.Current();
            if (face.Orientation is Orientation.Forward or Orientation.Reversed)
            {
                bounding.Add(face);
            }
        }

        // Closed: every edge that isn't degenerate used an even number of times by those faces (twice where it is
        // manifold; a seam twice by its one face)
        var uses = new Dictionary<Shape, int>(ShapeHasher.Instance);
        foreach (Shape face in bounding)
        {
            for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
            {
                Shape edge = edges.Current();
                if (!Tool.Degenerated(ShapeCasts.Edge(edge)))
                {
                    uses[edge] = uses.GetValueOrDefault(edge) + 1;
                }
            }
        }

        if (uses.Count == 0 || uses.Values.Any(n => (n & 1) != 0))
        {
            return null;
        }

        // Each face's triangles, wound as the mesher's readers wind them (outward: flipped for a reversed face, and again
        // by a mirroring location), about a point of the solid's own, so a part far from the origin loses no digits
        double volume = 0, area = 0, areaTimesDeflection = 0;
        bool hasOrigin = false;
        Point3D origin = default;
        foreach (Shape face in bounding)
        {
            if (Tool.Triangulation(ShapeCasts.Face(face), out Placement location) is not { TriangleCount: > 0 } tri)
            {
                return null;
            }

            Transform3D trsf = location.Transform;
            bool flip = (face.Orientation == Orientation.Reversed) != trsf.IsNegative;
            if (!hasOrigin)
            {
                origin = tri.Node(1).Transformed(trsf);
                hasOrigin = true;
            }

            double faceVolume = 0, faceArea = 0;
            for (int i = 1; i <= tri.TriangleCount; i++)
            {
                tri.Triangle(i).Get(out int a, out int b, out int c);
                Vector3D pa = tri.Node(a).Transformed(trsf) - origin, pb = tri.Node(b).Transformed(trsf) - origin,
                         pc = tri.Node(c).Transformed(trsf) - origin;
                faceVolume += pa.Dot(pb.Cross(pc));
                faceArea += (pb - pa).Cross(pc - pa).Magnitude;
            }

            volume += flip ? -faceVolume : faceVolume;
            area += faceArea / 2;
            double faceDeflection = deflection ?? tri.Deflection();
            areaTimesDeflection += faceArea / 2 * faceDeflection;
        }

        return new SolidMesh(0, volume / 6, area, areaTimesDeflection);
    }

    /// <summary>
    /// The warnings (<see cref="MeshDiagnostics.VolumeShort"/>) for the solids of <paramref name="input"/> whose meshes
    /// (<paramref name="meshes"/>, read by <see cref="Read"/>) hold less than the solid by more than <see cref="Threshold"/>
    /// of its volume, of the part named <paramref name="part"/> if given. The solid's volume is the one kept for it where it
    /// is (decision 7701), at its home placement, so a mirrored instance reads it too; where none is, it is measured coarsely
    /// (<see cref="Coarse"/>) and not kept, and again to the default, that figure kept, only where the coarse one's error could move the verdict
    /// (<see cref="SolidVolume"/>). A solid whose volume can't be measured, or has none, is passed over, as there is nothing
    /// to compare its mesh with.
    /// </summary>
    internal static ImmutableArray<Diagnostic> Warnings(in Shape input, List<SolidMesh> meshes, double deflection, bool relative, string? part,
                                                        CancellationToken cancellationToken)
    {
        if (meshes.Count == 0)
        {
            return [];
        }

        var solids = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(input, ShapeKind.Solid, solids);
        var warnings = ImmutableArray.CreateBuilder<Diagnostic>();
        foreach (SolidMesh mesh in meshes)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (mesh.Index >= solids.Count)
            {
                continue;
            }

            Shape solid = solids[mesh.Index];
            double meshVolume = Math.Abs(mesh.Volume);
            if (!double.IsFinite(meshVolume) || SolidVolume(solid, meshVolume) is not { } solidVolume)
            {
                continue;
            }

            double shortfall = (solidVolume - meshVolume) / solidVolume;
            if (shortfall > Threshold)
            {
                warnings.Add(Warning(solid, mesh, solids.Count, solidVolume, meshVolume, shortfall, deflection, relative, part));
            }
        }

        return warnings.ToImmutable();
    }

    /// <summary>
    /// The tolerances a volume not kept is measured to (review 1's F2): a relative 1e-2, not kept, and only where that can't
    /// decide, the default 1e-6, kept (decision 7701's table). The default alone, kept, cost up to 35 ms on an imported loft
    /// whatever the deflection, seven times a coarse mesh of it; 1e-2 costs about a sixth of that. A figure confirmed to a
    /// relative <c>t</c> moves the shortfall by at most about <c>t</c> of the volume, so a shortfall more than
    /// <see cref="Band"/> times <c>t</c> from the threshold is decided by it, whichever way the error goes. No step between:
    /// a 1e-3 figure, which the table can't hold, decided the imported loft at 4.3% short on every mesh at twice its cost;
    /// the default's, kept, is paid once.
    /// </summary>
    internal static readonly MassOptions[] Coarse = [new() { Tolerance = 1e-2 }, MassOptions.Default];

    // How many times a figure's tolerance a shortfall must be from the threshold to be decided by that figure: its error
    // moves the shortfall by at most about the tolerance (by (1 - shortfall) of it), so twice is room enough
    internal const double Band = 2;

    /// <summary>
    /// The solid's volume, unsigned, for the verdict on a mesh holding <paramref name="meshVolume"/>, or null where it can't
    /// be had. The figure kept for its <c>TShape</c> at home (no placement, forward: a volume's size doesn't change under a
    /// motion or a mirror, so a mirrored instance reads it as a moved one does, review 1's F7), read and nothing measured.
    /// Otherwise measured to <see cref="Coarse"/>'s tolerances in turn until one is far enough from the threshold to decide
    /// (<see cref="Band"/>), or the finest: the coarse figures not kept, the default's kept (decision 7701), so no solid
    /// pays for the fine measure twice. Each measure runs in a scope of its own that keeps its fits
    /// from the mesh's result (review 1's F3), and one whose integration kept a fit past its tolerance, or failed, gives
    /// nothing: the mesh's warnings are about the mesh.
    /// </summary>
    private static double? SolidVolume(in Shape solid, double meshVolume)
    {
        double scale = Math.Abs(solid.Placement.Transform.ScaleFactor);
        Shape home = scale == 1.0 ? solid.Located(new Placement()).Oriented(Orientation.Forward) : solid;
        if (KeptVolumes.TryKept(home, out double kept))
        {
            return Usable(Math.Abs(kept));
        }

        double? volume = null;
        foreach (MassOptions options in Coarse)
        {
            if (Measure(home, options, keep: options == MassOptions.Default) is not { } measured)
            {
                return null;
            }

            volume = measured;
            double shortfall = (measured - meshVolume) / measured;
            if (Math.Abs(shortfall - Threshold) > Band * options.Tolerance)
            {
                break;
            }
        }

        return volume;
    }

    // The unsigned volume to the options' tolerance, in a scope of its own; null where it failed, kept a fit past its
    // tolerance, or is none. Kept (decision 7701's table, KeptVolumes.OfCheck, which keeps no figure with a fit past its
    // tolerance) where asked: the default's figure, so a solid whose verdict needed it pays for it once, and every later
    // mesh of it, and its Booleans' checks, read it. The coarse figures aren't kept: the table holds the default's only
    private static double? Measure(in Shape shape, MassOptions options, bool keep)
    {
        using InexactFits.Scope fits = InexactFits.WatchIsolated();
        double volume;
        try
        {
            volume = keep ? KeptVolumes.OfCheck(shape) : MeasureOperations.IntegratedVolume(shape, options);
        }
        catch (Exception e) when (e is not OperationCanceledException && (ExpectedFailures.Is(e) || Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e)))
        {
            return null;
        }

        return fits.Recorded.Count > 0 ? null : Usable(Math.Abs(volume));
    }

    private static double? Usable(double volume) => volume > 0 && double.IsFinite(volume) ? volume : null;

    // The warning for one solid: the shortfall as a share and in volume, the deflection, whether a mesh within the
    // deflection could fall that short, and a finer deflection to try
    private static Diagnostic Warning(in Shape solid, SolidMesh mesh, int solidCount, double solidVolume, double meshVolume, double shortfall,
                                      double deflection, bool relative, string? part)
    {
        var culture = CultureInfo.InvariantCulture;
        string of = part is null ? "" : $" of {part}";
        string which = solidCount == 1 ? $"the solid{of}" : string.Create(culture, $"solid {mesh.Index}{of}");
        // A mesh within its deflection everywhere is short by at most about its area times the deflection (the gap between
        // it and the surface no thicker than the deflection anywhere): past that, the mesh is off its surface; within it,
        // the deflection is coarse for the solid's thickness (decision 54002)
        double bound = mesh.AreaTimesDeflection / solidVolume;
        string deflectionSaid = relative
            ? string.Create(culture, $"a relative deflection of {deflection:G4}")
            : string.Create(culture, $"a deflection of {deflection:G4}");
        string why = shortfall > bound
            ? string.Create(culture, $": more than a mesh within that deflection could lose (about {bound * 100:F1}%: its area times the deflection), so the mesh is off its surface somewhere")
            : string.Create(culture, $", which a mesh within that deflection may lose where the solid is thin against it (up to about {bound * 100:F1}%: its area times the deflection)");
        // A mesh within its deflection loses about in proportion to the deflection: half what would bring it to the threshold
        double finer = deflection * Threshold / shortfall / 2;
        string message = string.Create(culture,
            $"The mesh of {which} holds {shortfall * 100:F2}% less volume than the solid ({meshVolume:G4} against {solidVolume:G4}) at {deflectionSaid}{why}. Mesh it with a finer deflection, such as {finer:G2}, for a volume nearer the solid's.");
        return Diagnostic.Warning(MeshDiagnostics.VolumeShort, message).WithShapes([solid])
            .WithValue("shortfall", shortfall).WithValue("volume", solidVolume).WithValue("mesh-volume", meshVolume)
            .WithValue("deflection", deflection).WithValue("bound", bound).WithValue("solid", mesh.Index);
    }
}
