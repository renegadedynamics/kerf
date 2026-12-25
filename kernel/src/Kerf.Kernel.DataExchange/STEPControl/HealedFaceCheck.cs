// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Exchange.Framework.Transfer;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Healing.Process;
using Kerf.Engine.Topology;
using Kerf.Topology;
using HealingMessages = System.Collections.Generic.Dictionary<Kerf.Topology.Shape, Kerf.Engine.NCollection_List<Kerf.Engine.Foundation.Msg>>;

namespace Kerf.Engine.Exchange.Step;

/// <summary>
/// Kerf (decisions 2307, 2313, 2314): the STEP reader's check of the faces it may have read wrongly. Checking every face
/// costs a fifth of a read; these are the faces where the reader or the healing already knows something happened: (c) the
/// faces the healing reported on (a message on the face or anything in it: a seam added, a wire reversed, an edge fixed)
/// and (d) the faces with a vertex the reader found off its edge's curve by more than the file's uncertainty
/// (<see cref="TransientProcess.OffCurveVertices"/>), and (e) the faces bounded by two edges or fewer, slivers (decision
/// 2427), and (f) the faces turned from a curve that goes on through the axis (decision 79101). Each such face of the
/// healed shape is checked as the public <c>Validate</c> checks it, every turned face for an edge said to be a point that
/// isn't one, and those that fail go to <see cref="TransientProcess.InvalidFaces"/>, which
/// <c>Step.Read</c> turns into its warning (<c>exchange.invalid-face</c>).
/// </summary>
internal static class HealedFaceCheck
{
    /// <summary>
    /// Checks the faces of <paramref name="healed"/> that came from faces of <paramref name="before"/> the healing
    /// (<paramref name="context"/>, null for none) reported on or that hold a vertex off its curve, and records those
    /// that are invalid in <paramref name="tp"/>. Returns <paramref name="healed"/> without the faces the healing left
    /// with no edge on a surface of infinite extent (decision 3135), each named as left out; else as it was. The entities
    /// of the faces left out are <paramref name="removed"/>, whose results the caller clears with
    /// <see cref="ClearResults"/> once the healing's results are merged into <paramref name="tp"/>.
    /// </summary>
    public static Shape Check(in Shape before, in Shape healed, ShapeContext? context, TransientProcess tp,
                              out List<Kerf.Engine.Foundation.Transient>? removed)
    {
        removed = null;
        if (before.IsDefault || healed.IsDefault)
        {
            return healed;
        }

        HealingMessages? said = context?.Messages()?.MapShape();
        if (said is { Count: 0 })
        {
            said = null;
        }
        HashSet<Shape> off = tp.OffCurveVertices;

        Dictionary<Shape, Shape>? map = context?.InternalMap();
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        var checkedFaces = new HashSet<Shape>(ShapeHasher.Instance);
        global::Kerf.Engine.Topology.ReShape? boundless = null;
        for (var faces = new Explorer(before, ShapeKind.Face); faces.More(); faces.Next())
        {
            Shape face = faces.Current();
            if (!seen.Add(face))
            {
                continue;
            }
            bool isSuspect = IsSuspect(face, said, off);
            if (!isSuspect && TurnedSurface(face) is null)
            {
                continue;
            }

            Shape result = face;
            if (map is not null && (map.TryGetValue(face, out Shape mapped) || map.TryGetValue(face.Located(new Placement()), out mapped)))
            {
                result = mapped;
            }
            if (result.IsDefault)
            {
                continue;
            }
            for (var pieces = new Explorer(result, ShapeKind.Face); pieces.More(); pieces.Next())
            {
                Shape piece = pieces.Current();
                if (!checkedFaces.Add(piece))
                {
                    continue;
                }
                if (!isSuspect)
                {
                    // any turned face: the healing can put such an edge in and say nothing
                    if (HasPoleEdgeOffAPole(piece))
                    {
                        tp.AddInvalidFace(piece, EntityOf(face, tp));
                    }
                    continue;
                }
                if (LostItsBoundary(face, piece) && EntityOf(face, tp) is { } entity)
                {
                    // Kerf (decision 3135): its surface's whole extent, as a face with no bound on it is, so left out the
                    // same way and named (a disc whose circle has a radius of 0, its one edge healed away as too small).
                    // One whose entity isn't known is kept and said invalid below, never left out unnamed
                    global::Kerf.Engine.Exchange.Step.EntityRefusals.Note(entity, "A face whose edges the healing removed, on a surface of infinite extent, is left out");
                    (boundless ??= new global::Kerf.Engine.Topology.ReShape()).Remove(piece);
                    (removed ??= []).Add(entity);
                }
                else if (LostItsBoundary(face, piece))
                {
                    tp.AddBoundlessFace(piece);
                }
                else if (!new Analyzer(piece, true).IsValid() || HasPoleEdgeOffAPole(piece))
                {
                    tp.AddInvalidFace(piece, EntityOf(face, tp));
                }
            }
        }

        return boundless is null ? healed : boundless.InternalApply(healed);
    }

    /// <summary>
    /// Kerf (decision 3644): records in <paramref name="tp"/> (<see cref="TransientProcess.OpenSolids"/>) each solid of
    /// <paramref name="before"/> the healing (<paramref name="context"/>, null for none) left as no solid or with fewer
    /// shells (a void's shell found open and moved out as a loose shell), and each solid
    /// of <paramref name="healed"/> whose shell isn't closed (an edge used by one face only), which <c>Step.Read</c>
    /// turns into its warning (<c>exchange.solid-not-closed</c>). A manifold_solid_brep whose shell the reader couldn't
    /// close was a shell in the model, the read succeeding and the shell valid (a shell needn't be closed), with nothing
    /// said: a sphere read with its seam as two edges, volume 0. One pass over each solid's edges. <paramref name="entity"/>,
    /// the entity being translated, names a solid not bound to one of its own.
    /// </summary>
    public static void CheckSolids(in Shape before, in Shape healed, ShapeContext? context, TransientProcess tp,
                                   Kerf.Engine.Foundation.Transient? entity = null)
    {
        if (before.IsDefault || healed.IsDefault)
        {
            return;
        }

        Dictionary<Shape, Shape>? map = context?.InternalMap();
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        int beforeCount = 0, lost = 0;
        for (var solids = new Explorer(before, ShapeKind.Solid); solids.More(); solids.Next())
        {
            Shape solid = solids.Current();
            // a solid with no face (each left out as unreadable, which the read names) is nothing to say open
            if (!seen.Add(solid) || !new Explorer(solid, ShapeKind.Face).More())
            {
                continue;
            }
            beforeCount++;
            Shape result = solid;
            if (map is not null && (map.TryGetValue(solid, out Shape mapped) || map.TryGetValue(solid.Located(new Placement()), out mapped)))
            {
                result = mapped;
            }
            // no solid left, or fewer shells in its solids than it had: a shell (a void's, say) the healing found open
            // and moved out of the solid as a loose shell, the solid then closed but without it (review 1)
            if (result.IsDefault || !new Explorer(result, ShapeKind.Solid).More() || ShellsInSolids(result) < ShellsInSolids(solid))
            {
                lost++;
                tp.AddOpenSolid(solid, EntityOf(solid, tp) ?? entity);
            }
        }

        seen.Clear();
        int healedCount = 0;
        for (var solids = new Explorer(healed, ShapeKind.Solid); solids.More(); solids.Next())
        {
            Shape solid = solids.Current();
            if (!seen.Add(solid) || !new Explorer(solid, ShapeKind.Face).More())
            {
                continue;
            }
            healedCount++;
            if (!IsClosed(solid))
            {
                tp.AddOpenSolid(solid, EntityOf(solid, tp) ?? entity);
            }
        }

        // solids gone that the healing's map doesn't name (merged or removed without a record): said, without their entities
        for (int missing = beforeCount - lost - healedCount; missing > 0; missing--)
        {
            tp.AddOpenSolid(new Shape(), entity);
        }
    }

    // The shells of the solids in the shape, each once
    private static int ShellsInSolids(in Shape shape)
    {
        var shells = new HashSet<Shape>(ShapeHasher.Instance);
        for (var solids = new Explorer(shape, ShapeKind.Solid); solids.More(); solids.Next())
        {
            for (var inner = new Explorer(solids.Current(), ShapeKind.Shell); inner.More(); inner.Next())
            {
                shells.Add(inner.Current());
            }
        }
        return shells.Count;
    }

    /// <summary>
    /// Whether every shell of <paramref name="solid"/> is closed: each edge (not degenerated, forward or reversed in its
    /// face) used twice or more by its faces, a seam counted twice in its one face (ShapeAnalysis_FreeBounds' free
    /// edges, counted without building their wires). A non-manifold edge (three faces or more) counts as used twice:
    /// it isn't said.
    /// </summary>
    private static bool IsClosed(in Shape solid)
    {
        for (var shells = new Explorer(solid, ShapeKind.Shell); shells.More(); shells.Next())
        {
            var uses = new Dictionary<Shape, int>(ShapeHasher.Instance);
            for (var edges = new Explorer(shells.Current(), ShapeKind.Edge); edges.More(); edges.Next())
            {
                Shape edge = edges.Current();
                if (edge.Orientation is Orientation.Internal or Orientation.External
                    || global::Kerf.Engine.Topology.Brep.Tool.Degenerated(ShapeCasts.Edge(edge)))
                {
                    continue;
                }
                uses[edge] = uses.GetValueOrDefault(edge) + 1;
            }
            foreach (int count in uses.Values)
            {
                if (count < 2)
                {
                    return false;
                }
            }
        }
        return true;
    }

    /// <summary>
    /// Kerf (decision 3135): whether the healing left a face that had edges with none, on a surface of infinite extent:
    /// its whole plane, of area 2E+100, which the check of validity passes (a circle of radius 0 bounding a disc, its
    /// one edge removed as too small). A face of finite extent so left (a sphere's) keeps its natural extent, as a face
    /// with no bound on it does.
    /// </summary>
    private static bool LostItsBoundary(in Shape before, in Shape piece)
    {
        if (!new Explorer(before, ShapeKind.Edge).More() || new Explorer(piece, ShapeKind.Edge).More()
            || global::Kerf.Engine.Topology.Brep.Tool.Surface(ShapeCasts.Face(piece)) is not { } surface)
        {
            return false;
        }
        surface.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        return Foundation.Precision.IsInfinite(u1) || Foundation.Precision.IsInfinite(u2)
            || Foundation.Precision.IsInfinite(v1) || Foundation.Precision.IsInfinite(v2);
    }

    /// <summary>
    /// Kerf (decision 3135, review 2's G1): gives the entities of faces left out (<see cref="Check"/>'s
    /// <c>removed</c>) no shape, after the healing's results were merged, which bind each to its healed face: a second
    /// reference to the entity (another representation's item, or the face again after its shell) found that face
    /// there and put the surface's whole extent back in the model.
    /// </summary>
    public static void ClearResults(TransientProcess tp, List<Kerf.Engine.Foundation.Transient>? removed)
    {
        foreach (Kerf.Engine.Foundation.Transient entity in removed ?? [])
        {
            if (tp.Find(entity) is BinderOfShape binder)
            {
                binder.SetResult(new Shape());
            }
        }
    }

    /// <summary>
    /// The file's entity <paramref name="face"/> was read from: the one bound to it in <paramref name="tp"/>, looked for
    /// before the healing's results replace the bindings (a face the healing split is bound to the pieces). Only for a
    /// face found invalid, so the walk over the bindings is rare. Null if none is.
    /// </summary>
    private static Kerf.Engine.Foundation.Transient? EntityOf(in Shape face, TransientProcess tp)
    {
        for (int item = 1; item <= tp.MappedCount; item++)
        {
            if (tp.MapItem(item) is ShapeBinder { HasResult: true } binder && binder.Result() is { IsDefault: false } bound
                && bound.TShape() == face.TShape())
            {
                return tp.Mapped(item);
            }
        }
        return null;
    }

    /// <summary>
    /// Whether the healing reported on <paramref name="face"/> or anything in it, it has a vertex off its curve, or it is
    /// bounded by two edges or fewer (decision 2427): a sliver between two coincident curves, of no area, whose validity
    /// its pcurves' last bits decide, as <c>bug30790.step</c>'s 150 have it.
    /// </summary>
    private static bool IsSuspect(in Shape face, HealingMessages? said,
                                  HashSet<Shape> off)
    {
        if (HasTwoEdgesOrFewer(face) || HasPoleInsideMeridian(face))
        {
            return true;
        }
        if (said is not null && said.ContainsKey(face))
        {
            return true;
        }
        if (said is not null)
        {
            for (var parts = new Explorer(face, ShapeKind.Wire); parts.More(); parts.Next())
            {
                if (said.ContainsKey(parts.Current()))
                {
                    return true;
                }
            }
            for (var parts = new Explorer(face, ShapeKind.Edge); parts.More(); parts.Next())
            {
                if (said.ContainsKey(parts.Current()))
                {
                    return true;
                }
            }
        }
        for (var parts = new Explorer(face, ShapeKind.Vertex); parts.More(); parts.Next())
        {
            if ((said is not null && said.ContainsKey(parts.Current())) || off.Contains(parts.Current()))
            {
                return true;
            }
        }
        return false;
    }

    // Kerf (decision 79101): whether the face is on a surface turned from a curve that goes on through the axis, inside its
    // range: the healing works at such a pole, and says nothing where it fails
    private static bool HasPoleInsideMeridian(in Shape face)
    {
        if (TurnedSurface(face) is not { } turned)
        {
            return false;
        }

        turned.ParameterBounds(out _, out _, out double low, out double high);
        double atEnd = Foundation.Precision.PConfusion();
        return global::Kerf.Engine.Healing.Analysis.RevolutionPoles.Find(turned, low, high).Exists(v => v - low > atEnd && high - v > atEnd);
    }

    // Kerf (decision 79101): whether an edge of a turned face said to be a point, as one at a pole is, goes round the surface
    // where that is wide: put in where a boundary's pieces don't meet. The check of validity passes it. A vertex made wide
    // enough to hold the whole rim doesn't excuse it, so a tenth of the face's size is too wide whatever the tolerance
    private static bool HasPoleEdgeOffAPole(in Shape face)
    {
        if (TurnedSurface(face) is not { } turned)
        {
            return false;
        }

        for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (!global::Kerf.Engine.Topology.Brep.Tool.Degenerated(edge)
                || global::Kerf.Engine.Topology.Brep.Tool.CurveOnSurface(edge, ShapeCasts.Face(face), out double first, out double last) is not { } curve)
            {
                continue;
            }

            Kerf.Geometry.Point2D from = curve.Value(first), to = curve.Value(last);
            double across = 0.0;
            for (int i = 1; i <= 4; i++)
            {
                across = Math.Max(across, turned.Value(from.X, from.Y).DistanceTo(
                    turned.Value(from.X + 0.25 * i * (to.X - from.X), from.Y + 0.25 * i * (to.Y - from.Y))));
            }
            double tolerance = 0.0;
            for (var ends = new Explorer(edge, ShapeKind.Vertex); ends.More(); ends.Next())
            {
                tolerance = Math.Max(tolerance, global::Kerf.Engine.Topology.Brep.Tool.Tolerance(ShapeCasts.Vertex(ends.Current())));
            }
            if (across <= 10.0 * Foundation.Precision.Confusion())
            {
                continue;
            }
            if (across > 10.0 * tolerance || across > 0.1 * SizeFrom(turned.Value(from.X, from.Y), face))
            {
                return true;
            }
        }
        return false;
    }

    // How far the face's edges go from the point
    private static double SizeFrom(Kerf.Geometry.Point3D point, in Shape face)
    {
        double size = 0.0;
        for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
        {
            if (global::Kerf.Engine.Topology.Brep.Tool.Curve(ShapeCasts.Edge(edges.Current()), out double first, out double last) is not { } curve)
            {
                continue;
            }
            for (int i = 0; i <= 4; i++)
            {
                size = Math.Max(size, curve.Value(first + 0.25 * i * (last - first)).DistanceTo(point));
            }
        }
        return size;
    }

    // The surface of revolution the face is on, whole; null for another, and as OCCT's healing works
    private static Kerf.Geometry.RevolutionSurface? TurnedSurface(in Shape face)
    {
        Kerf.Geometry.Surface? surface = global::Kerf.Engine.Topology.Brep.Tool.Surface(ShapeCasts.Face(face));
        while (surface is Kerf.Geometry.TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }
        return global::Kerf.Engine.Healing.Analysis.NativeHealingAtPoles.IsNative ? null : surface as Kerf.Geometry.RevolutionSurface;
    }

    private static bool HasTwoEdgesOrFewer(in Shape face)
    {
        int count = 0;
        for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
        {
            if (++count > 2)
            {
                return false;
            }
        }
        return true;
    }
}
