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
/// 2427). Each such face of the healed shape is checked as the public
/// <c>Validate</c> checks it, and those that fail go to <see cref="TransientProcess.InvalidFaces"/>, which
/// <c>Step.Read</c> turns into its warning (<c>exchange.invalid-face</c>).
/// </summary>
internal static class HealedFaceCheck
{
    /// <summary>
    /// Checks the faces of <paramref name="healed"/> that came from faces of <paramref name="before"/> the healing
    /// (<paramref name="context"/>, null for none) reported on or that hold a vertex off its curve, and records those
    /// that are invalid in <paramref name="tp"/>. Returns <paramref name="healed"/> without the faces the healing left
    /// with no edge on a surface of infinite extent (decision 8001), each named as left out; else as it was. The entities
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
            if (!seen.Add(face) || !IsSuspect(face, said, off))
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
                if (LostItsBoundary(face, piece) && EntityOf(face, tp) is { } entity)
                {
                    // Kerf (decision 8001): its surface's whole extent, as a face with no bound on it is, so left out the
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
                else if (!new Analyzer(piece, true).IsValid())
                {
                    tp.AddInvalidFace(piece, EntityOf(face, tp));
                }
            }
        }

        return boundless is null ? healed : boundless.InternalApply(healed);
    }

    /// <summary>
    /// Kerf (decision 8001): whether the healing left a face that had edges with none, on a surface of infinite extent:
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
    /// Kerf (decision 8001, review 2's G1): gives the entities of faces left out (<see cref="Check"/>'s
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
        if (HasTwoEdgesOrFewer(face))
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
