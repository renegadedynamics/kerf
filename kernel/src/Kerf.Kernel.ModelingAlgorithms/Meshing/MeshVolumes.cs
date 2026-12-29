// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Collections;
using Kerf.Engine.Foundation;
using Kerf.Engine.Measurement;
using Kerf.Engine.Meshing;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Meshing;

/// <summary>
/// Kerf (lane MESHWARN, decision 3095): a closed solid's mesh against the solid, by volume. The mesher bounds how far the
/// mesh is from the surface (the deflection), not the volume it holds, and a deflection taken from the box's diagonal can be
/// coarse for a part's thin features: a ruled loft of ellipses 5 × 0.5 meshed 7.86% short with every point within 0.90 of
/// its deflection (decision 3128). So each closed solid's mesh volume is compared with the solid's, and a mesh short by
/// more than <see cref="Threshold"/> of it warns, <see cref="MeshDiagnostics.VolumeShort"/>.
/// </summary>
internal static class MeshVolumes
{
    /// <summary>
    /// The share of the solid's volume a mesh may fall short by before it warns (decision 3096): 5%. Measured, ordinary
    /// parts and the gallery's models lose at most 1.4% at every default Kerf has (the kernel's and the writers' 0.001 and
    /// 0.5 radians, the modelling layer's 0.1% of the diagonal and 0.2 radians, its exporters' 0.01 and 0.1 radians), and
    /// at most 4.4% (a sphere) where the angle alone governs the mesh, at any deflection; the review's thin loft loses
    /// 7.86% at a 1,500th of its diagonal and 12.8% at the modelling layer's default. A bound from the deflection alone,
    /// the area times it, can't be the threshold: that loft's loss is 0.14 of it.
    /// </summary>
    internal const double Threshold = 0.05;

    /// <summary>A closed solid's mesh, read while the meshes are on the faces: its place among the shape's solids, its
    /// signed volume and its area, the sum of each face's area times the deflection it was meshed to, how many
    /// sides of its triangles have no other beside them (0 for a closed mesh: decision 84406), and that sum again with the deflection
    /// each face's edges raised its own to where they did (decision 88206).</summary>
    internal readonly record struct SolidMesh(int Index, double Volume, double Area, double AreaTimesDeflection, int OpenSides = 0, double AreaTimesRaised = 0);

    /// <summary>
    /// The closed solids of <paramref name="meshed"/> and their meshes' volumes, read from its faces' triangulations (in the
    /// mesher's working overlay, or on a meshed copy): each solid by its place among the distinct solids, which is
    /// <paramref name="meshed"/>'s and the input's alike, as the shape meshed is the input or a copy of the same structure.
    /// Only its forward and reversed faces count, as only they count in its volume (OCCT's <c>BRepGProp</c>): an internal or
    /// external face or shell bounds nothing, and nor does such an edge. A solid is left out where those faces aren't closed (an edge, not degenerate,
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
        // manifold; a seam twice by its one face). An edge inside a face, internal or external there, bounds nothing: one alone
        // counted as an open side, so its solid's mesh was never compared (decision 3736)
        var uses = new Dictionary<Shape, int>(ShapeHasher.Instance);
        foreach (Shape face in bounding)
        {
            for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
            {
                Shape edge = edges.Current();
                if (edge.Orientation is Orientation.Forward or Orientation.Reversed && !Tool.Degenerated(ShapeCasts.Edge(edge)))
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
        double volume = 0, area = 0, areaTimesDeflection = 0, areaTimesRaised = 0;
        // Zero where each side, by its two points, is there an even number of times: the mesh is then closed
        ulong sides = 0;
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
                ulong ha = Mixed.Of(pa), hb = Mixed.Of(pb), hc = Mixed.Of(pc);
                sides ^= (ha == hb ? 0 : Mixed.Of(ha + hb)) ^ (hb == hc ? 0 : Mixed.Of(hb + hc)) ^ (hc == ha ? 0 : Mixed.Of(hc + ha));
                faceArea += (pb - pa).Cross(pc - pa).Magnitude;
            }

            volume += flip ? -faceVolume : faceVolume;
            area += faceArea / 2;
            double faceDeflection = deflection ?? tri.Deflection();
            areaTimesDeflection += faceArea / 2 * faceDeflection;
            areaTimesRaised += faceArea / 2 * Math.Max(faceDeflection, tri.Deflection());
        }

        return new SolidMesh(0, volume / 6, area, areaTimesDeflection, sides == 0 ? 0 : OpenSides(bounding), areaTimesRaised);
    }

    // How many sides are there an odd number of times, by the points the faces share through the shape's topology, as the mesh
    // given and the files have them: two faces placed apart in the solid can give one point in different last digits
    private static int OpenSides(List<Shape> faces)
    {
        var points = new SharedPoints(null);
        var odd = new HashSet<(int, int)>();
        foreach (Shape shape in faces)
        {
            Face face = ShapeCasts.Face(shape);
            Triangulation tri = Tool.Triangulation(face, out Placement location)!;
            int[] ids = points.Of(face, tri, location);
            for (int i = 1; i <= tri.TriangleCount; i++)
            {
                tri.Triangle(i).Get(out int a, out int b, out int c);
                Toggle(ids[a], ids[b]);
                Toggle(ids[b], ids[c]);
                Toggle(ids[c], ids[a]);
            }
        }

        return odd.Count;

        void Toggle(int a, int b)
        {
            (int, int) side = a < b ? (a, b) : (b, a);
            if (a != b && !odd.Remove(side))
            {
                odd.Add(side);
            }
        }
    }

    /// <summary>
    /// The warning (<see cref="MeshDiagnostics.Open"/>) for a closed solid whose mesh is open: its faces, though all have
    /// triangles, leave a gap between them or a hole in one (decision 84406). A solid that is itself open was left out by <see cref="Read"/>.
    /// </summary>
    private static Diagnostic OpenWarning(in Shape solid, in SolidMesh mesh, int count, string? part)
    {
        string of = part is null ? "" : $" of {part}";
        string which = count == 1 ? $"the solid{of}" : string.Create(CultureInfo.InvariantCulture, $"solid {mesh.Index}{of}");
        return Diagnostic.Warning(MeshDiagnostics.Open, string.Create(CultureInfo.InvariantCulture,
                $"The mesh of {which} is open, though the solid is closed: {mesh.OpenSides} {(mesh.OpenSides == 1 ? "side" : "sides")} of its triangles {(mesh.OpenSides == 1 ? "has" : "have")} no other triangle beside. Another deflection may close it."))
            .WithShapes([solid]).WithValue("count", mesh.OpenSides).WithValue("solid", mesh.Index);
    }

    /// <summary>
    /// The warnings (<see cref="MeshDiagnostics.VolumeShort"/>) for the solids of <paramref name="input"/> whose meshes
    /// (<paramref name="meshes"/>, read by <see cref="Read"/>) hold less than the solid by more than <see cref="Threshold"/>
    /// of its volume, (<see cref="MeshDiagnostics.VolumeMismatch"/>) for those whose meshes hold more or less by more than a mesh so
    /// near its faces could (<see cref="Mismatch"/>), and (<see cref="MeshDiagnostics.Open"/>) for those whose meshes are open, of the part named <paramref name="part"/> if given. The solid's volume is the one kept for it where it
    /// is (decision 3020), at its home placement, so a mirrored instance reads it too; where none is, it is measured coarsely
    /// (<see cref="CoarseTolerance"/>) and not kept, and again to the default, that figure kept, only where the coarse one's error could move the verdict
    /// (<see cref="SolidVolume"/>). A solid whose volume can't be measured, or has none, is passed over, as there is nothing
    /// to compare its mesh with. <c>started</c> holds the coarse figures <see cref="StartCoarse"/> began measuring beside the
    /// mesher, by the solids' places; null to measure them here.
    /// </summary>
    internal static ImmutableArray<Diagnostic> Warnings(in Shape input, List<SolidMesh> meshes, double deflection, bool relative, string? part,
                                                        CancellationToken cancellationToken, CoarseMeasure? started = null)
    {
        if (meshes.Count == 0)
        {
            return [];
        }

        CoarseFigure?[]? coarse = started?.Figures;

        var solids = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(input, ShapeKind.Solid, solids);
        var warnings = ImmutableArray.CreateBuilder<Diagnostic>();
        foreach (SolidMesh mesh in meshes)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            if (mesh.Index >= solids.Count)
            {
                continue;
            }

            Shape solid = solids[mesh.Index];
            if (mesh.OpenSides > 0)
            {
                warnings.Add(OpenWarning(solid, mesh, solids.Count, part));
            }

            double meshVolume = Math.Abs(mesh.Volume);
            CoarseFigure? measured = coarse is not null && mesh.Index < coarse.Length ? coarse[mesh.Index] : null;
            if (!double.IsFinite(meshVolume) || SolidVolume(solid, meshVolume, measured) is not var (solidVolume, doubt))
            {
                continue;
            }

            double shortfall = (solidVolume - meshVolume) / solidVolume;
            if (shortfall > Threshold)
            {
                warnings.Add(Warning(solid, mesh, solids.Count, solidVolume, meshVolume, shortfall, deflection, relative, part));
            }
            else if (mesh.OpenSides == 0 && Mismatch(solid, mesh, solidVolume, doubt) is { } off)
            {
                warnings.Add(MismatchWarning(solid, mesh, solids.Count, off, deflection, relative, part));
            }
        }

        return warnings.ToImmutable();
    }

    // How much further a mesh's volume may be from its solid's than its area times its deflection: that is about the most a mesh
    // that near its faces can be off by, to first order; past half as much again it can't be
    private const double MismatchRoom = 1.5;

    /// <summary>
    /// The solid's volume where its mesh holds more or less than a mesh within its deflection could (decision 88206), or null:
    /// off by more than half as much again as the mesh's area times the deflection. The mesh is then off its faces somewhere, or the
    /// solid's volume isn't what its faces enclose (a face folded over, or lying in the solid). A coarse volume's doubt is allowed
    /// for, and one that says so is measured again, finely, before anything is said; so no solid whose mesh is right pays for that.
    /// </summary>
    private static double? Mismatch(in Shape solid, in SolidMesh mesh, double solidVolume, double doubt)
    {
        double meshVolume = Math.Abs(mesh.Volume), room = MismatchRoom * Math.Max(mesh.AreaTimesDeflection, mesh.AreaTimesRaised);
        if (!(Math.Abs(solidVolume - meshVolume) > room + Band * doubt + 1e-6 * solidVolume))
        {
            return null;
        }

        if (doubt > 0)
        {
            Shape home = Home(solid);
            if (Isolated(() => (KeptVolumes.OfCheck(home), 0.0), out bool failed) is not { } fine || failed)
            {
                return null;
            }

            solidVolume = fine.Volume;
        }

        return Math.Abs(solidVolume - meshVolume) > room + 1e-6 * solidVolume ? solidVolume : null;
    }

    private static Diagnostic MismatchWarning(in Shape solid, SolidMesh mesh, int solidCount, double solidVolume, double deflection, bool relative, string? part)
    {
        var culture = CultureInfo.InvariantCulture;
        double meshVolume = Math.Abs(mesh.Volume), bound = Math.Max(mesh.AreaTimesDeflection, mesh.AreaTimesRaised) / solidVolume;
        string of = part is null ? "" : $" of {part}";
        string which = solidCount == 1 ? $"the solid{of}" : string.Create(culture, $"solid {mesh.Index}{of}");
        return Diagnostic.Warning(MeshDiagnostics.VolumeMismatch, string.Create(culture,
                $"The mesh of {which} holds {meshVolume:G6}, where the solid's volume is {solidVolume:G6}: {Math.Abs(meshVolume - solidVolume) / solidVolume * 100:G3}% {(meshVolume > solidVolume ? "more" : "less")}, and a mesh within {(relative ? "a relative" : "a")} deflection of {deflection:G4} can be off by about {bound * 100:G3}%. Either the mesh is off the solid's faces somewhere, or the solid is wrong: its faces fold over or pass through each other."))
            .WithShapes([solid]).WithValue("volume", solidVolume).WithValue("mesh-volume", meshVolume)
            .WithValue("deflection", deflection).WithValue("bound", bound).WithValue("solid", mesh.Index);
    }

    /// <summary>
    /// The tolerance of the coarse figure (review 1's F2 and the re-review): each face integrated to a relative 1e-2 and
    /// confirmed by an integration ten times finer (<c>MassPropertiesBuilder.VolumeProperties</c> with <c>confirm</c>), the
    /// whole not settled further, as the verdict is judged on the faces' confirmed doubt, not on this tolerance. Looser
    /// tolerances cost more, not less: at 3e-2 and 1e-1 the faces' confirmations disagree and refine (24 to 32 ms on the
    /// review's imported loft, against 4.4 ms at 1e-2), and unconfirmed (no finer integration) the figure has no doubt to
    /// judge by.
    /// </summary>
    internal const double CoarseTolerance = 1e-2;

    // How many times its confirmed doubt a figure's shortfall must be from the threshold to be decided by it: the doubt is
    // each face's difference from the integration ten times finer that confirmed it, about its error, so twice is room
    internal const double Band = 2;

    // The least doubt a coarse figure is taken to have, as a share of the volume: a face confirmed exactly (a plane, or two
    // integrations to the bit) has a doubt of nought, and the band is never narrower than this
    internal const double DoubtFloor = 1e-4;

    /// <summary>
    /// The solid's volume, unsigned, with its doubt (0 for one kept or measured finely), for the verdict on a mesh holding <paramref name="meshVolume"/>, or null where it can't
    /// be had. The figure kept for its <c>TShape</c> at home (no placement, forward: a volume's size doesn't change under a
    /// motion or a mirror, so a mirrored instance reads it as a moved one does, review 1's F7), read and nothing measured.
    /// Otherwise a coarse figure (<see cref="CoarseTolerance"/>), not kept, decides where its shortfall is clear of the
    /// threshold by <see cref="Band"/> times its confirmed doubt (at least <see cref="DoubtFloor"/>): its error can't move
    /// the verdict then. Where it isn't clear, or the coarse figure can't be confirmed, the volume is measured to the default
    /// 1e-6 and kept (decision 3020's table, <c>KeptVolumes.OfCheck</c>), so no solid pays the fine measure twice. Each
    /// measure runs in a scope of its own that keeps its fits from the mesh's result (review 1's F3), and one whose
    /// integration kept a fit past its tolerance, or failed, gives nothing: the mesh's warnings are about the mesh.
    /// </summary>
    private static (double Volume, double Doubt)? SolidVolume(in Shape solid, double meshVolume, CoarseFigure? started)
    {
        Shape home = Home(solid);
        if (KeptVolumes.TryKept(home, out double kept))
        {
            return Usable(Math.Abs(kept)) is { } usable ? (usable, 0.0) : null;
        }

        bool failed;
        if ((started ?? Coarse(home)) is { Failed: false } coarse)
        {
            double shortfall = (coarse.Volume - meshVolume) / coarse.Volume;
            if (Math.Abs(shortfall - Threshold) > Band * Math.Max(coarse.Doubt / coarse.Volume, DoubtFloor))
            {
                return (coarse.Volume, Math.Max(coarse.Doubt, DoubtFloor * coarse.Volume));
            }
        }

        return Isolated(() => (KeptVolumes.OfCheck(home), 0.0), out failed) is { } fine && !failed ? (fine.Volume, 0.0) : null;
    }

    // A solid at home: no placement, forward, where its placement is rigid (a mirror's too); as placed where it scales
    private static Shape Home(in Shape solid) =>
        Math.Abs(solid.Placement.Transform.ScaleFactor) == 1.0 ? solid.Located(new Placement()).Oriented(Orientation.Forward) : solid;

    /// <summary>A coarse figure of a solid's volume (<see cref="CoarseTolerance"/>), unsigned, with its confirmed doubt;
    /// <see cref="Failed"/> where it couldn't be had (the fine, kept measure decides then).</summary>
    internal readonly record struct CoarseFigure(double Volume, double Doubt, bool Failed);

    private static CoarseFigure Coarse(Shape home) =>
        Isolated(() => CoarseVolume(home), out bool failed) is { } figure && !failed
            ? new CoarseFigure(figure.Volume, figure.Doubt, false)
            : new CoarseFigure(double.NaN, double.NaN, true);

    /// <summary>
    /// Begins measuring the coarse figures of <paramref name="input"/>'s solids whose volumes aren't kept, on another thread,
    /// beside the mesher (the re-review of review 1's F2: one confirmed coarse figure is two integrations, near a coarse mesh's
    /// own time, so measured after the mesh it nearly doubled it); null where the shape has no solid. Begun before the mesher
    /// opens its working overlay, so it reads the shapes as they are, which the mesher never writes; each figure in a scope of
    /// its own (review 1's F3). By the solids' places, as <see cref="Read"/> gives them; a kept solid's entry is null.
    /// </summary>
    internal static CoarseMeasure? StartCoarse(in Shape input, CancellationToken cancellationToken)
    {
        var solids = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(input, ShapeKind.Solid, solids);
        if (solids.Count == 0)
        {
            return null;
        }

        Shape[] homes = [.. solids.Select(s => Home(s))];
        // Its own token, linked to the caller's, so a mesh that ends without reading the figures (a failure, a refusal)
        // stops it at the next solid when the measure is disposed (the re-review's nit)
        var stop = CancellationTokenSource.CreateLinkedTokenSource(cancellationToken);
        CancellationToken token = stop.Token;
        Task<CoarseFigure?[]> task = Task.Run(() =>
        {
            var figures = new CoarseFigure?[homes.Length];
            for (int i = 0; i < homes.Length; i++)
            {
                Cancellation.ThrowIfRequested(token);
                figures[i] = KeptVolumes.TryKept(homes[i], out _) ? null : Coarse(homes[i]);
            }

            return figures;
        }, token);
        // A mesh that fails or is cancelled never waits for it: what it threw is observed here, not left to the finalizer
        _ = task.ContinueWith(static t => _ = t.Exception, CancellationToken.None, TaskContinuationOptions.OnlyOnFaulted, TaskScheduler.Default);
        return new CoarseMeasure(task, stop);
    }

    /// <summary>The coarse figures being measured beside the mesher (<see cref="StartCoarse"/>): disposed when the mesh is
    /// done with them, which stops the measure at its next solid where they weren't read.</summary>
    internal sealed class CoarseMeasure(Task<CoarseFigure?[]> task, CancellationTokenSource stop) : IDisposable
    {
        /// <summary>The figures, by the solids' places; waits for them.</summary>
        public CoarseFigure?[] Figures => task.GetAwaiter().GetResult();

        public void Dispose()
        {
            stop.Cancel();
            stop.Dispose();
        }
    }

    // The coarse figure: the faces integrated to CoarseTolerance, each confirmed, with the sum of their confirmed doubts; null
    // where a face couldn't be confirmed. A shape holding a mesh's faces is measured through the full measure, which counts
    // them in closed form (decision 2808)
    private static (double, double)? CoarseVolume(in Shape shape)
    {
        if (MeshParts.Of(shape) is { HasMesh: true })
        {
            return (MeasureOperations.IntegratedVolume(shape, new MassOptions { Tolerance = CoarseTolerance }), 0.0);
        }

        var props = new Properties();
        double error = MassPropertiesBuilder.VolumeProperties(shape, props, CoarseTolerance, massOnly: true, closeGaps: true, confirm: true);
        return error < Kerf.Engine.Foundation.Precision.Infinite() ? (props.Mass(), props.Doubt) : null;
    }

    // A measure in a scope of its own (review 1's F3): the unsigned volume and its doubt, or null where it is none; failed
    // where it threw an expected failure or kept a fit past its tolerance
    private static (double Volume, double Doubt)? Isolated(Func<(double, double)?> measure, out bool failed)
    {
        using InexactFits.Scope fits = InexactFits.WatchIsolated();
        (double, double)? result;
        try
        {
            result = measure();
        }
        catch (Exception e) when (e is not OperationCanceledException && (ExpectedFailures.Is(e) || Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e)))
        {
            failed = true;
            return null;
        }

        failed = fits.Recorded.Count > 0;
        return result is var (volume, doubt) && Usable(Math.Abs(volume)) is { } usable ? (usable, doubt) : null;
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
        // the deflection is coarse for the solid's thickness (decision 3096)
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
