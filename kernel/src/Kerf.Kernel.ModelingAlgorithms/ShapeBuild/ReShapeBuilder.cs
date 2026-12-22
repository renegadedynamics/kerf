// Port of: src/ModelingAlgorithms/TKShHealing/ShapeBuild/ShapeBuild_ReShape.hxx
// Port of: src/ModelingAlgorithms/TKShHealing/ShapeBuild/ShapeBuild_ReShape.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Healing.Extend;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Topology;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Healing.Build;

/// <summary>
/// Shape Healing's reshaper: records requests to replace or remove shapes (each shape's last request is kept) and
/// applies them to any shape holding some of them, rebuilding their parents. The healing algorithms (ShapeFix,
/// ShapeUpgrade, sewing) share one as their context, and callers read the replacements back from it.
/// </summary>
/// <remarks>
/// <para>
/// A working object, as <see cref="ReShape"/> (decision 358): the public <see cref="Apply(in Shape,
/// ShapeKind, int)"/> and the inherited <c>Apply</c>, <c>Value</c>, <c>Status</c> and <c>History</c> freeze the
/// shapes they return; ported code uses the internal forms (<see cref="InternalApply(in Shape, ShapeKind,
/// int)"/> and the inherited <c>InternalApply</c>, <c>InternalValue</c>, ...).
/// </para>
/// <para>
/// Apply only writes into the shapes it builds (EmptyCopied parents, ranges copied onto a rebuilt edge, the Closed
/// flag of rebuilt wires and shells): it works on frozen shapes. A healing algorithm runs on the caller's shape in a
/// working overlay (units 10H1 and 10H4) and records its replacements of the caller's sub-shapes here; the overlay's
/// <c>Finish</c> brings the replacements up to date and records the sub-shapes changed in place, so <c>Value</c>,
/// <c>Apply</c> and <c>History</c> answer for the shapes the caller holds.
/// </para>
/// </remarks>
internal class ReShapeBuilder : ReShape
{
    /// <summary>
    /// Whether an edge it rebuilds keeps its ranges and flags if some curve of it isn't periodic, where OCCT shifts the
    /// periodic ones and clears the flags (#1340; decision 1830). Unify asks for it.
    /// </summary>
    internal bool KeepCurvesTogether { get; init; }

    /// <summary>An empty reshaper.</summary>
    public ReShapeBuilder()
    {
    }

    /// <summary>
    /// Applies the requests to a shape, down to the type <paramref name="until"/> (not implemented below faces).
    /// <paramref name="buildmode"/> tells what a solid or shell becomes when one of its sub-shapes changed: 0, a
    /// compound if anything was replaced or removed; 1, a compound if anything was removed (replacements ignored); 2,
    /// both ignored: the result has the type of the starting shape. Frozen.
    /// </summary>
    public Shape Apply(in Shape shape, ShapeKind until, int buildmode) =>
        Published(InternalApply(shape, until, buildmode));

    /// <summary>The application with a build mode, as <see cref="Apply(in Shape, ShapeKind, int)"/>, unfrozen (ported code).</summary>
    internal virtual Shape InternalApply(in Shape shape, ShapeKind until, int buildmode)
    {
        if (shape.IsDefault)
        {
            return shape;
        }
        Shape newsh;
        if (InternalStatus(shape, out newsh, false) != 0)
        {
            return newsh;
        }

        ShapeKind st = shape.Type;
        if (st == until)
        {
            return newsh; // critere d arret
        }

        int modif = 0;
        if (st == ShapeKind.Compound || st == ShapeKind.CompositeSolid)
        {
            BrepBuilder b = new();
            Compound c = new();
            b.MakeCompound(ref c);
            for (var it = new Iterator(shape); it.More(); it.Next())
            {
                Shape sh = it.Value();
                int stat = InternalStatus(sh, out newsh, false);
                if (stat != 0)
                {
                    modif = 1;
                }
                if (stat >= 0)
                {
                    b.Add(c, newsh);
                }
            }
            if (modif == 0)
            {
                return shape;
            }
            return c;
        }

        if (st == ShapeKind.Solid)
        {
            BrepBuilder b = new();
            Compound c = new();
            b.MakeCompound(ref c);
            Solid s = new();
            b.MakeSolid(ref s);
            for (var it = new Iterator(shape); it.More(); it.Next())
            {
                Shape sh = it.Value();
                newsh = InternalApply(sh, until, buildmode);
                if (newsh.IsDefault)
                {
                    modif = -1;
                }
                else if (newsh.Type != ShapeKind.Shell)
                {
                    int nbsub = 0;
                    for (var exh = new Explorer(newsh, ShapeKind.Shell); exh.More(); exh.Next())
                    {
                        Shape onesh = exh.Current();
                        b.Add(s, onesh);
                        nbsub++;
                    }
                    if (nbsub == 0)
                    {
                        modif = -1;
                    }
                    b.Add(c, newsh); // c est tout
                }
                else
                {
                    if (modif == 0 && !sh.IsSameAndOriented(newsh))
                    {
                        modif = 1;
                    }
                    b.Add(c, newsh);
                    b.Add(s, newsh);
                }
            }

            if ((modif < 0 && buildmode < 2) || (modif == 0 && buildmode < 1))
            {
                return c;
            }
            else
            {
                return s;
            }
        }

        if (st == ShapeKind.Shell)
        {
            BrepBuilder b = new();
            Compound c = new();
            b.MakeCompound(ref c);
            Shell s = new();
            b.MakeShell(ref s);
            for (var it = new Iterator(shape); it.More(); it.Next())
            {
                Shape sh = it.Value();
                newsh = InternalApply(sh, until, buildmode);
                if (newsh.IsDefault)
                {
                    modif = -1;
                }
                else if (newsh.Type != ShapeKind.Face)
                {
                    int nbsub = 0;
                    for (var exf = new Explorer(newsh, ShapeKind.Face); exf.More(); exf.Next())
                    {
                        Shape onesh = exf.Current();
                        b.Add(s, onesh);
                        nbsub++;
                    }
                    if (nbsub == 0)
                    {
                        modif = -1;
                    }
                    b.Add(c, newsh); // c est tout
                }
                else
                {
                    if (modif == 0 && !sh.IsSameAndOriented(newsh))
                    {
                        modif = 1;
                    }
                    b.Add(c, newsh);
                    b.Add(s, newsh);
                }
            }
            if ((modif < 0 && buildmode < 2) || (modif == 0 && buildmode < 1))
            {
                return c;
            }
            else
            {
                s.Closed(Tool.IsClosed(s));
                return s;
            }
        }
        // OCCT prints "BRepTools_ReShape::Apply NOT YET IMPLEMENTED" to the console here; the port doesn't (decision 493).
        return shape;
    }

    /// <summary>
    /// Applies the requests, as <see cref="ReShape.InternalApply"/>: a sub-shape can be replaced by a shape
    /// of its type or by a container of shapes of its type; other types are ignored (status FAIL1). Unlike
    /// BRepTools_ReShape's, sub-shapes of the type <paramref name="until"/> and below aren't explored.
    /// </summary>
    internal override Shape InternalApply(in Shape shape, ShapeKind until = ShapeKind.Shape)
    {
        // With no requests the walk below changes nothing, and ends with this status
        if (HasNoRequests)
        {
            _status = global::Kerf.Engine.Healing.Extend.ShapeExtend.EncodeStatus(ExtendStatus.OK);
            return shape;
        }

        var inFlight = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        return ApplyImplCore(shape, until, inFlight);
    }

    // Recursive worker for Apply with a DFS in-flight set keyed by TShape (by reference). Prevents unbounded descent
    // when a replacement is a compound that transitively contains the original shape as a sub-shape (cyclic
    // containment, distinct from cycles in the replacement map itself).
    private Shape ApplyImplCore(in Shape shape, ShapeKind until, HashSet<TShape> inFlight)
    {
        _status = global::Kerf.Engine.Healing.Extend.ShapeExtend.EncodeStatus(ExtendStatus.OK);
        if (shape.IsDefault)
        {
            return shape;
        }

        // Apply direct replacement
        Shape newShape = InternalValue(shape);

        // If shape removed, return NULL
        if (newShape.IsDefault)
        {
            _status = global::Kerf.Engine.Healing.Extend.ShapeExtend.EncodeStatus(ExtendStatus.DONE2);
            return newShape;
        }

        // DFS cycle guard: if theShape is already being processed further up the call
        // stack, its replacement must be a compound that transitively contains it.
        // Return the direct replacement without descending to break the cycle.
        if (inFlight.Contains(shape.TShape()!))
        {
            return newShape;
        }

        // If shape was replaced, apply modifications to the result recursively.
        bool consLoc = ModeConsiderLocation();
        if ((consLoc && !newShape.SharesGeometryWith(shape)) || (!consLoc && !newShape.IsSame(shape)))
        {
            inFlight.Add(shape.TShape()!);
            Shape res = ApplyImplCore(newShape, until, inFlight);
            inFlight.Remove(shape.TShape()!);
            _status |= global::Kerf.Engine.Healing.Extend.ShapeExtend.EncodeStatus(ExtendStatus.DONE1);
            return res;
        }

        ShapeKind st = shape.Type;
        if (st >= until)
        {
            return newShape; // stop criterion
        }
        if (st == ShapeKind.Vertex || st == ShapeKind.Shape)
        {
            return shape;
        }

        // The copy waits for the first sub-shape that changes: usually none does, and then the shape itself is the answer.
        // Applying to the sub-shapes writes nothing into this shape, so a later copy is the same copy
        BrepBuilder? builder = null;
        Shape result = new();
        Orientation orient = shape.Orientation;
        bool modif = false;
        int locStatus = _status;
        int unchanged = 0;

        // Apply recorded modifications to subshapes
        inFlight.Add(shape.TShape()!);
        for (var it = new Iterator(shape, false); it.More(); it.Next())
        {
            Shape sh = it.Value();
            newShape = ApplyImplCore(sh, until, inFlight);
            if (newShape != sh)
            {
                if (global::Kerf.Engine.Healing.Extend.ShapeExtend.DecodeStatus(_status, ExtendStatus.DONE4))
                {
                    locStatus |= global::Kerf.Engine.Healing.Extend.ShapeExtend.EncodeStatus(ExtendStatus.DONE4);
                }
                if (!modif)
                {
                    modif = true;
                    builder = new BrepBuilder();
                    result = shape.EmptyCopied();
                    result.Orient(Forward); // protect against INTERNAL or EXTERNAL shapes
                    var before = new Iterator(shape, false);
                    for (int i = 0; i < unchanged; i++, before.Next())
                    {
                        builder.Add(result, before.Value());
                    }
                }
            }
            else if (!modif)
            {
                unchanged++;
                locStatus |= global::Kerf.Engine.Healing.Extend.ShapeExtend.EncodeStatus(ExtendStatus.DONE3);
                continue;
            }
            if (newShape.IsDefault)
            {
                locStatus |= global::Kerf.Engine.Healing.Extend.ShapeExtend.EncodeStatus(ExtendStatus.DONE4);
                continue;
            }
            locStatus |= global::Kerf.Engine.Healing.Extend.ShapeExtend.EncodeStatus(ExtendStatus.DONE3);
            if (st == ShapeKind.Compound || newShape.Type == sh.Type)
            {
                // Fix for SAMTECH bug OCC322 about absence internal vertices after sewing
                builder!.Add(result, newShape);
                continue;
            }
            int nbItems = 0;
            for (var subIt = new Iterator(newShape); subIt.More(); subIt.Next(), nbItems++)
            {
                Shape subSh = subIt.Value();
                if (subSh.Type == sh.Type)
                {
                    builder!.Add(result, subSh);
                }
                else
                {
                    locStatus |= global::Kerf.Engine.Healing.Extend.ShapeExtend.EncodeStatus(ExtendStatus.FAIL1);
                }
            }
            if (nbItems == 0)
            {
                locStatus |= global::Kerf.Engine.Healing.Extend.ShapeExtend.EncodeStatus(ExtendStatus.FAIL1);
            }
        }
        inFlight.Remove(shape.TShape()!);
        if (!modif)
        {
            return shape;
        }

        // Restore range on edge broken by EmptyCopied()
        if (st == ShapeKind.Edge)
        {
            BuildEdgeBuilder sbe = new();
            sbe.CopyRanges(ShapeCasts.Edge(result), ShapeCasts.Edge(shape), keepCurvesTogether: KeepCurvesTogether);
        }
        else if (st == ShapeKind.Wire || st == ShapeKind.Shell)
        {
            result.Closed(Tool.IsClosed(result));
        }
        result.Orient(orient);
        _status = locStatus;

        ReplaceCore(shape, result, result.IsDefault ? TReplacementKind.TReplacementKind_Remove : TReplacementKind.TReplacementKind_Modify);

        return result;
    }

    /// <summary>
    /// The status of the last Apply: OK (nothing replaced or removed), DONE1 (the starting shape replaced), DONE2 (it
    /// was removed), DONE3 (sub-shapes replaced), DONE4 (sub-shapes removed), FAIL1 (replacements of a bad type not
    /// done).
    /// </summary>
    public virtual bool Status(ExtendStatus status) => global::Kerf.Engine.Healing.Extend.ShapeExtend.DecodeStatus(_status, status);

    // Freezes the graph of a shape handed to a caller (docs/phase3-design.md, section 4.2).
    private static Shape Published(in Shape shape)
    {
        shape.TShape()?.FreezeGraph();
        return shape;
    }
}
