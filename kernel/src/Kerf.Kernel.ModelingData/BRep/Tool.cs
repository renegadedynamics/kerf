// Port of: src/ModelingData/TKBRep/BRep/BRep_Tool.hxx
// Port of: src/ModelingData/TKBRep/BRep/BRep_Tool.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1993-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Projection;
using Kerf.Engine.Meshing;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Geometry.Continuity;
using static Kerf.Engine.Meshing.MeshPurpose;
using static Kerf.Topology.Orientation;
using System.Runtime.CompilerServices;
using System.Diagnostics.CodeAnalysis;

namespace Kerf.Engine.Topology.Brep;

/// <summary>
/// Reads the geometry of BRep shapes: the surface of a face, the curves of an edge, the point of a vertex, their
/// tolerances, parameters and polygons.
/// </summary>
/// <remarks>
/// The geometry returned is the shapes' own, frozen, except where a method says it returns a transformed copy. Outputs
/// are <c>out</c> parameters. <see cref="SetUVPoints(in Edge, Surface?, in Placement, in Point2D, in Point2D)"/>
/// changes an edge and is internal.
/// </remarks>
internal static class Tool
{
    // Checks trim range against the effective basis curve.
    private static bool IsValidTrimRange(Curve3D curve, double first, double last)
    {
        double trimFirst = Min(first, last);
        double trimLast = Max(first, last);
        if (!(trimFirst < trimLast))
        {
            return false;
        }

        // Unwrap nested trims.
        Curve3D basisCurve = curve;
        for (TrimmedCurve3D? trim = basisCurve as TrimmedCurve3D; trim is not null;
             trim = basisCurve as TrimmedCurve3D)
        {
            basisCurve = trim.BasisCurve;
        }

        return basisCurve.IsPeriodic
               || (basisCurve.FirstParameter - trimFirst <= global::Kerf.Engine.Foundation.Precision.PConfusion()
                   && trimLast - basisCurve.LastParameter <= global::Kerf.Engine.Foundation.Precision.PConfusion());
    }

    /// <summary>The surface of the face, with in <paramref name="l"/> the location for it.</summary>
    public static Surface? Surface(in Face f, out Placement l)
    {
        BrepTFace tf = (BrepTFace)f.TShape()!;
        l = f.Placement * tf.Location();
        return tf.Surface();
    }

    /// <summary>The surface of the face, placed: a transformed copy if the face has a location.</summary>
    public static Surface? Surface(in Face f)
    {
        BrepTFace tf = (BrepTFace)f.TShape()!;
        Surface? s = tf.Surface();

        if (s is null)
        {
            return s;
        }

        Placement l = f.Placement * tf.Location();
        if (!l.IsIdentity)
        {
            Geometry3D copy = s.Transformed(l.Transform);
            return (Surface)copy;
        }

        return s;
    }

    /// <summary>
    /// The face's triangulation for the purpose (the active one for NONE), with in <paramref name="location"/> the
    /// location for it; null if there is none.
    /// </summary>
    public static Triangulation? Triangulation(in Face face,
                                                    out Placement location,
                                                    MeshPurpose meshPurpose = MeshPurpose_NONE)
    {
        location = face.Placement;
        BrepTFace tFace = (BrepTFace)face.TShape()!;
        return tFace.Triangulation(meshPurpose);
    }

    /// <summary>The face's triangulations, with in <paramref name="location"/> the location for them.</summary>
    /// <remarks>Internal: the list is the face's own. Callers use <see cref="BrepTFace.TriangulationList"/>.</remarks>
    internal static NCollection_List<Triangulation> Triangulations(in Face face,
                                                                       out Placement location)
    {
        location = face.Placement;
        BrepTFace tFace = (BrepTFace)face.TShape()!;
        return tFace.Triangulations();
    }

    /// <summary>The tolerance of the face, at least Precision::Confusion().</summary>
    public static double Tolerance(in Face f)
    {
        BrepTFace tf = (BrepTFace)f.TShape()!;
        double p = tf.Tolerance();
        double pMin = global::Kerf.Engine.Foundation.Precision.Confusion();
        if (p > pMin)
        {
            return p;
        }
        else
        {
            return pMin;
        }
    }

    /// <summary>The NaturalRestriction flag of the face.</summary>
    public static bool NaturalRestriction(in Face f)
    {
        BrepTFace tf = (BrepTFace)f.TShape()!;
        return tf.NaturalRestriction();
    }

    /// <summary>
    /// The 3D curve of the edge, or null; in <paramref name="l"/> the location for it, in <paramref name="first"/> and
    /// <paramref name="last"/> its range.
    /// </summary>
    public static Curve3D? Curve(in Edge e, out Placement l, out double first, out double last)
    {
        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsCurve3D)
            {
                Curve3DRepresentation gc = (Curve3DRepresentation)cr;
                l = e.Placement * gc.Location();
                gc.Range(out first, out last);
                return gc.Curve3D();
            }

            itcr.Next();
        }

        l = new Placement();
        first = last = 0.0;
        return null;
    }

    /// <summary>
    /// The 3D curve of the edge, placed (a transformed copy if the edge has a location), or null; its range in
    /// <paramref name="first"/> and <paramref name="last"/>.
    /// </summary>
    public static Curve3D? Curve(in Edge e, out double first, out double last)
    {
        Curve3D? c = Curve(e, out Placement l, out first, out last);
        if (c is not null)
        {
            if (!l.IsIdentity)
            {
                Geometry3D copy = c.Transformed(l.Transform);
                return (Curve3D)copy;
            }
        }

        return c;
    }

    /// <summary>True if the face has a surface.</summary>
    public static bool IsGeometric(in Face f)
    {
        BrepTFace tf = (BrepTFace)f.TShape()!;
        Surface? s = tf.Surface();
        return s is not null;
    }

    /// <summary>True if the edge has a 3D curve or a curve on a surface.</summary>
    public static bool IsGeometric(in Edge e)
    {
        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsCurve3D)
            {
                Curve3DRepresentation? gc = cr as Curve3DRepresentation;
                if (gc is not null && gc.Curve3D() is not null)
                {
                    return true;
                }
            }
            else if (cr.IsCurveOnSurface())
            {
                return true;
            }

            itcr.Next();
        }

        return false;
    }

    /// <summary>The 3D polygon of the edge, or null; in <paramref name="l"/> the location for it.</summary>
    public static Polygon3D? Polygon3D(in Edge e, out Placement l)
    {
        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsPolygon3D)
            {
                Polygon3DRepresentation gc = (Polygon3DRepresentation)cr;
                l = e.Placement * gc.Location();
                return gc.Polygon3D();
            }

            itcr.Next();
        }

        l = new Placement();
        return null;
    }

    /// <summary>
    /// The curve of the edge in the parametric space of the face, or null; its range in <paramref name="first"/> and
    /// <paramref name="last"/>. For a plane without a stored pcurve, the projection of the 3D curve.
    /// </summary>
    public static Curve2D? CurveOnSurface(in Edge e, in Face f, out double first, out double last)
        => CurveOnSurface(e, f, out first, out last, out _);

    /// <summary>
    /// The curve of the edge in the parametric space of the face, or null; its range in <paramref name="first"/> and
    /// <paramref name="last"/>, and whether it is stored on the edge (false for a computed projection on a plane).
    /// </summary>
    public static Curve2D? CurveOnSurface(in Edge e,
                                               in Face f,
                                               out double first,
                                               out double last,
                                               out bool isStored)
    {
        Surface? s = Tool.Surface(f, out Placement l);
        Edge localEdge = e;
        if (f.Orientation == Reversed)
        {
            localEdge.Reverse();
        }

        return CurveOnSurface(localEdge, s, l, out first, out last, out isStored);
    }

    /// <summary>
    /// <see cref="CurveOnSurface(in Edge, in Face, out double, out double)"/> for a caller that only reads the curve and
    /// keeps it no longer than the call: on a plane without a stored pcurve, the projection kept for the thread is given
    /// itself, not a copy of it (frozen, so the caller can't change it). Kerf (unit 15D): a face's wires checked against
    /// each other ask for every edge's curve once for each edge of the other wire, and a face's UV bounds for each edge's,
    /// and on a plane with engraved text each was a copy of a Bézier, a tenth of the bytes of its Booleans.
    /// </summary>
    internal static Curve2D? CurveOnSurfaceToRead(in Edge e, in Face f, out double first, out double last)
    {
        Surface? s = Tool.Surface(f, out Placement l);
        Edge localEdge = e;
        if (f.Orientation == Reversed)
        {
            localEdge.Reverse();
        }

        return CurveOnSurface(localEdge, s, l, out first, out last, out _, toRead: true);
    }

    /// <summary>
    /// The curve of the edge in the parametric space of the surface, or null; its range in <paramref name="first"/>
    /// and <paramref name="last"/>. For a plane without a stored pcurve, the projection of the 3D curve.
    /// </summary>
    public static Curve2D? CurveOnSurface(in Edge e,
                                               Surface? s,
                                               in Placement l,
                                               out double first,
                                               out double last)
        => CurveOnSurface(e, s, l, out first, out last, out _);

    /// <summary>
    /// The curve of the edge in the parametric space of the surface, or null; its range in <paramref name="first"/>
    /// and <paramref name="last"/>, and whether it is stored on the edge (false for a computed projection on a plane).
    /// </summary>
    public static Curve2D? CurveOnSurface(in Edge e,
                                               Surface? s,
                                               in Placement l,
                                               out double first,
                                               out double last,
                                               out bool isStored)
        => CurveOnSurface(e, s, l, out first, out last, out isStored, toRead: false);

    private static Curve2D? CurveOnSurface(in Edge e, Surface? s, in Placement l, out double first, out double last,
                                           out bool isStored, bool toRead)
    {
        bool eisreversed = (e.Orientation == Reversed);
        isStored = true;

        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());
        if (itcr.More())
        {
            Placement loc = l.LeftDivided(e.Placement);
            while (itcr.More())
            {
                CurveRepresentation cr = itcr.Value();
                if (cr.IsCurveOnSurface(s, loc))
                {
                    GCurve gc = (GCurve)cr;
                    gc.Range(out first, out last);
                    if (gc.IsCurveOnClosedSurface && eisreversed)
                    {
                        return gc.PCurve2();
                    }
                    else
                    {
                        return gc.PCurve();
                    }
                }

                itcr.Next();
            }
        }

        // Curve is not found. Try projection on plane
        isStored = false;
        return CurveOnPlane(e, s, l, out first, out last, toRead);
    }

    /// <summary>
    /// For a plane, the projection of the edge's 3D curve on it, as a curve in its parametric space; its range in
    /// <paramref name="first"/> and <paramref name="last"/>. Null for other surfaces or an edge without a 3D curve.
    /// </summary>
    public static Curve2D? CurveOnPlane(in Edge e,
                                             Surface? s,
                                             in Placement L,
                                             out double first,
                                             out double last)
        => CurveOnPlane(e, s, L, out first, out last, toRead: false);

    private static Curve2D? CurveOnPlane(in Edge e, Surface? s, in Placement L, out double first, out double last, bool toRead)
    {
        first = last = 0.0;

        // Check if the surface is planar
        PlaneSurface? gp;
        TrimmedSurface? grts = s as TrimmedSurface;
        if (grts is not null)
        {
            gp = grts.BasisSurface as PlaneSurface;
        }
        else
        {
            gp = s as PlaneSurface;
        }

        if (gp is null)
        {
            // not a plane
            return null;
        }

        // Check existence of 3d curve in edge
        Curve3D? c3D = Tool.Curve(e, out Placement curveLocation, out double f, out double l);
        if (c3D is null)
        {
            // no 3d curve
            return null;
        }

        curveLocation = curveLocation.LeftDivided(L);
        first = f;
        last = l;

        // The same question again: asked repeatedly of each edge of a plane, as most edges read from a STEP file have no curve
        // on their plane
        bool canKeep = c3D.IsFrozen && gp.IsFrozen;
        if (canKeep && PlaneCurves.TryGet(c3D, gp, curveLocation, f, l, out Curve2D? kept))
        {
            if (toRead)
            {
                return kept;
            }

            // A new object each time, as a caller may store it on an edge, and a shape's writers count curves by identity
            var copy = (Curve2D)kept.Copy();
            copy.Freeze();
            return copy;
        }

        Curve3D sourceCurve = c3D;
        double sourceFirst = f;
        double sourceLast = l;

        // Transform curve and update parameters in account of scale factor
        if (!curveLocation.IsIdentity)
        {
            Transform3D trsf = curveLocation.Transform;
            c3D = (Curve3D)c3D.Transformed(trsf);
            f = c3D.TransformedParameter(f, trsf);
            l = c3D.TransformedParameter(l, trsf);
        }

        if (!IsValidTrimRange(c3D, f, l))
        {
            return null;
        }

        // A placement that scales a line or a parabola changes its parameter (t becomes s·t on the placed copy): the projection
        // of the copy is then read at the edge's own parameter, as every caller reads it, by a curve whose t is the copy's s·t
        // (Kerf, lane KMU; OCCT returns the copy's projection with the edge's range, so the curve on the plane ran twice as
        // fast as the edge under a placement scaled by 0.5, 1.26e-3 off a 1.26e-3 edge in bug26330's thrusections)
        // (only under a placement that scales, as Edge.Located reads one: a rigid one's scale factor can differ from 1 in its
        // last bits, and the copy's parameter is then OCCT's own: offset/wire_closed_inside_0_005/I2's arcs)
        if ((f != sourceFirst || l != sourceLast) && Math.Abs(Math.Abs(curveLocation.Transform.ScaleFactor) - 1.0) > Placement.ScalePrec())
        {
            Curve2D onCopy = CurveOnPlaneOfCopy(c3D, f, l, gp);
            Curve2D reparametrized = ReparametrizedOnPlane(onCopy, f, l, sourceFirst, sourceLast);
            if (canKeep)
            {
                reparametrized.Freeze();
                PlaneCurves.Add(sourceCurve, gp, curveLocation, sourceFirst, sourceLast, reparametrized);
            }
            return reparametrized;
        }

        // A line in the plane, nearly every edge asking this (unit 11B): the same arithmetic as the projection below, in
        // the same order, without its dozen objects. A line that isn't in the plane is left to the projection, which makes
        // it a B-spline; so is a reversed range, for which the trimmed curve reverses the line.
        if (f < l && c3D is LineCurve3D lineCurve
            && global::Kerf.Engine.Geometry.Projection.ProjectOnPlane.TryProjectLineKeepingParameters(gp.CoordinateSystem, gp.CoordinateSystem.ZDirection, lineCurve.Line, out Line3D lineOnPlane))
        {
            var lineCurve2D = new LineCurve2D(global::Kerf.Engine.Geometry.Projection.PlaneProjector.ProjectLine(gp.Plane, lineOnPlane));
            lineCurve2D.Freeze();
            if (canKeep)
            {
                PlaneCurves.Add(sourceCurve, gp, curveLocation, sourceFirst, sourceLast, lineCurve2D);
            }
            return lineCurve2D;
        }

        Curve2D projected = CurveOnPlaneByProjection(c3D, f, l, gp);
        if (canKeep)
        {
            projected.Freeze();
            PlaneCurves.Add(sourceCurve, gp, curveLocation, sourceFirst, sourceLast, projected);
        }
        return projected;
    }

    // The latest curves on planes, for each thread. The answer is a pure function of the key, as the curve and the plane are
    // frozen. A fixed table, so a thread keeps at most 1,024 curves: 256 sets of four, the latest used first, as a direct
    // table of 64 lost most of the curves of a part of a few hundred edges to collisions (unit 15F)
    private static class PlaneCurves
    {
        private const int Sets = 256;
        private const int Ways = 4;

        private struct Entry
        {
            public Curve3D? Curve;
            public PlaneSurface? Plane;
            public Placement Location;
            public double First;
            public double Last;
            public Curve2D? Result;
        }

        [ThreadStatic]
        private static Entry[]? t_entries;

        private static int Set(Curve3D curve, PlaneSurface plane, double first)
            => ((RuntimeHelpers.GetHashCode(curve) ^ (31 * RuntimeHelpers.GetHashCode(plane)) ^ first.GetHashCode()) & (Sets - 1)) * Ways;

        public static bool TryGet(Curve3D curve, PlaneSurface plane, in Placement location, double first, double last,
                                  [NotNullWhen(true)] out Curve2D? result)
        {
            Entry[]? entries = t_entries;
            if (entries is not null)
            {
                int set = Set(curve, plane, first);
                for (int way = 0; way < Ways; way++)
                {
                    ref Entry entry = ref entries[set + way];
                    if (ReferenceEquals(entry.Curve, curve) && ReferenceEquals(entry.Plane, plane) && entry.First == first
                        && entry.Last == last && entry.Location.IsEqual(location))
                    {
                        result = entry.Result!;
                        if (way > 0)
                        {
                            Entry hit = entry;
                            Array.Copy(entries, set, entries, set + 1, way);
                            entries[set] = hit;
                        }
                        return true;
                    }
                }
            }

            result = null;
            return false;
        }

        public static void Add(Curve3D curve, PlaneSurface plane, in Placement location, double first, double last, Curve2D result)
        {
            Entry[] entries = t_entries ??= new Entry[Sets * Ways];
            int set = Set(curve, plane, first);
            Array.Copy(entries, set, entries, set + 1, Ways - 1);
            entries[set] = new Entry
            {
                Curve = curve, Plane = plane, Location = location, First = first, Last = last, Result = result,
            };
        }
    }

    // The projection on the plane of a placed copy of an edge's curve, over the copy's range [f, l]
    private static Curve2D CurveOnPlaneOfCopy(Curve3D c3D, double f, double l, PlaneSurface gp)
        => f < l && c3D is LineCurve3D lineCurve
           && global::Kerf.Engine.Geometry.Projection.ProjectOnPlane.TryProjectLineKeepingParameters(gp.CoordinateSystem, gp.CoordinateSystem.ZDirection, lineCurve.Line, out Line3D lineOnPlane)
            ? new LineCurve2D(global::Kerf.Engine.Geometry.Projection.PlaneProjector.ProjectLine(gp.Plane, lineOnPlane))
            : CurveOnPlaneByProjection(c3D, f, l, gp);

    // onCopy over [copyFirst, copyLast] read over [first, last] instead, the parameter mapped linearly (the placed copy's
    // parameter is the edge's times the placement's scale): exactly, a line as a two-pole B-spline, any other curve as its
    // B-spline with the knots mapped
    private static Curve2D ReparametrizedOnPlane(Curve2D onCopy, double copyFirst, double copyLast, double first, double last)
    {
        if (onCopy is LineCurve2D line)
        {
            var poles = new NCollection_Array1<Point2D>(1, 2);
            poles.SetValue(1, line.Evaluate(copyFirst));
            poles.SetValue(2, line.Evaluate(copyLast));
            var knots = new NCollection_Array1<double>(1, 2);
            knots.SetValue(1, first);
            knots.SetValue(2, last);
            var multiplicities = new NCollection_Array1<int>(1, 2);
            multiplicities.SetValue(1, 2);
            multiplicities.SetValue(2, 2);
            return new BSplineCurve2D(poles, knots, multiplicities, 1);
        }

        BSplineCurve2D spline = global::Kerf.Engine.Geometry.Conversion.Geom2dConvert2D.CurveToBSplineCurve(new TrimmedCurve2D(onCopy, copyFirst, copyLast));
        var mapped = new NCollection_Array1<double>(1, spline.Knots.Count);
        for (int i = 0; i < spline.Knots.Count; i++)
        {
            mapped.SetValue(i + 1, spline.Knots[i]);
        }

        global::Kerf.Engine.Geometry.Splines.BSplCLib.Reparametrize(first, last, mapped);
        return spline.WithKnots(mapped);
    }

    // OCCT's route, for any curve on a plane; f and l have been checked by IsValidTrimRange
    internal static Curve2D CurveOnPlaneByProjection(Curve3D c3D, double f, double l, PlaneSurface gp)
    {
        var trimmedCurve = new TrimmedCurve3D(c3D, f, l, true, false);

        // Perform projection
        Curve3D? projOnPlane = global::Kerf.Engine.Geometry.Projection.GeomProjLib.ProjectOnPlane(trimmedCurve, gp, gp.CoordinateSystem.ZDirection, true);

        var hs = new SurfaceAdaptor(gp);
        var hc = new CurveAdaptor(projOnPlane!);

        var proj = new ProjectedCurve(hs, hc);
        Curve2D pc = global::Kerf.Engine.Geometry.Adaptors.Geom2dAdaptor.MakeCurve(proj);

        if (pc is TrimmedCurve2D tc)
        {
            pc = tc.BasisCurve;
        }

        return pc;
    }

    /// <summary>The first curve on a surface of the edge, with its surface, location and range; nulls if none.</summary>
    public static void CurveOnSurface(in Edge e,
                                      out Curve2D? c,
                                      out Surface? s,
                                      out Placement l,
                                      out double first,
                                      out double last)
    {
        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsCurveOnSurface())
            {
                GCurve gc = (GCurve)cr;
                c = gc.PCurve();
                s = gc.Surface();
                l = e.Placement * gc.Location();
                gc.Range(out first, out last);
                return;
            }

            itcr.Next();
        }

        c = null;
        s = null;
        l = new Placement();
        first = last = 0.0;
    }

    /// <summary>
    /// The <paramref name="index"/>-th curve on a surface of the edge (from 1; a seam counts twice), with its surface,
    /// location and range; nulls if none. The outputs are left unchanged if Index is less than 1.
    /// </summary>
    public static void CurveOnSurface(in Edge e,
                                      ref Curve2D? c,
                                      ref Surface? s,
                                      ref Placement l,
                                      ref double first,
                                      ref double last,
                                      int index)
    {
        if (index < 1)
        {
            return;
        }

        int i = 0;
        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());
        for (; itcr.More(); itcr.Next())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsCurveOnSurface())
            {
                GCurve gc = (GCurve)cr;
                ++i;
                // Compare index taking into account the fact that for the curves on
                // closed surfaces there are two PCurves
                if (i == index)
                {
                    c = gc.PCurve();
                }
                else if (gc.IsCurveOnClosedSurface && (++i == index))
                {
                    c = gc.PCurve2();
                }
                else
                {
                    continue;
                }

                s = gc.Surface();
                l = e.Placement * gc.Location();
                gc.Range(out first, out last);
                return;
            }
        }

        c = null;
        s = null;
        l = new Placement();
        first = last = 0.0;
    }

    /// <summary>The polygon of the edge in the parametric space of the face, or null.</summary>
    public static Polygon2D? PolygonOnSurface(in Edge e, in Face f)
    {
        Surface? s = Tool.Surface(f, out Placement l);
        Edge localEdge = e;
        if (f.Orientation == Reversed)
        {
            localEdge.Reverse();
        }

        return PolygonOnSurface(localEdge, s, l);
    }

    /// <summary>The polygon of the edge in the parametric space of the surface, or null.</summary>
    public static Polygon2D? PolygonOnSurface(in Edge e, Surface? s, in Placement L)
    {
        Placement l = L.LeftDivided(e.Placement);
        bool eisreversed = (e.Orientation == Reversed);

        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsPolygonOnSurface(s, l))
            {
                if (cr.IsPolygonOnClosedSurface && eisreversed)
                {
                    return cr.Polygon2();
                }
                else
                {
                    return cr.Polygon();
                }
            }

            itcr.Next();
        }

        return null;
    }

    /// <summary>The first polygon on a surface of the edge, with its surface and location; nulls if none.</summary>
    public static void PolygonOnSurface(in Edge e,
                                        out Polygon2D? p,
                                        out Surface? s,
                                        out Placement l)
    {
        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsPolygonOnSurface())
            {
                PolygonOnSurface ps = (PolygonOnSurface)cr;
                p = ps.Polygon();
                s = ps.Surface();
                l = e.Placement * ps.Location();
                return;
            }

            itcr.Next();
        }

        l = new Placement();
        p = null;
        s = null;
    }

    /// <summary>The <paramref name="index"/>-th polygon on a surface of the edge (from 1), with its surface and location; nulls if none.</summary>
    public static void PolygonOnSurface(in Edge e,
                                        out Polygon2D? p,
                                        out Surface? s,
                                        out Placement l,
                                        int index)
    {
        int i = 0;

        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsPolygonOnSurface())
            {
                PolygonOnSurface ps = (PolygonOnSurface)cr;
                i++;
                if (i > index)
                {
                    break;
                }

                if (i == index)
                {
                    p = ps.Polygon();
                    s = ps.Surface();
                    l = e.Placement * ps.Location();
                    return;
                }
            }

            itcr.Next();
        }

        l = new Placement();
        p = null;
        s = null;
    }

    /// <summary>The polygon of the edge on the triangulation <paramref name="t"/> with location <paramref name="L"/>, or null.</summary>
    public static PolygonOnTriangulation? PolygonOnTriangulation(in Edge e,
                                                                      Triangulation? t,
                                                                      in Placement L)
    {
        Placement l = L.LeftDivided(e.Placement);
        bool eisreversed = (e.Orientation == Reversed);

        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsPolygonOnTriangulation(t, l))
            {
                if (cr.IsPolygonOnClosedTriangulation && eisreversed)
                {
                    return cr.PolygonOnTriangulation2();
                }
                else
                {
                    return cr.PolygonOnTriangulation();
                }
            }

            itcr.Next();
        }

        return null;
    }

    /// <summary>The first polygon on a triangulation of the edge, with its triangulation and location; nulls if none.</summary>
    public static void PolygonOnTriangulation(in Edge e,
                                              out PolygonOnTriangulation? p,
                                              out Triangulation? t,
                                              out Placement l)
    {
        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsPolygonOnTriangulation())
            {
                PolygonOnTriangulationRepresentation pt = (PolygonOnTriangulationRepresentation)cr;
                p = pt.PolygonOnTriangulation();
                t = pt.Triangulation();
                l = e.Placement * pt.Location();
                return;
            }

            itcr.Next();
        }

        l = new Placement();
        p = null;
        t = null;
    }

    /// <summary>
    /// The <paramref name="index"/>-th polygon on a triangulation of the edge (from 1), with its triangulation and
    /// location; nulls if none.
    /// </summary>
    public static void PolygonOnTriangulation(in Edge e,
                                              out PolygonOnTriangulation? p,
                                              out Triangulation? t,
                                              out Placement l,
                                              int index)
    {
        int i = 0;

        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsPolygonOnTriangulation())
            {
                PolygonOnTriangulationRepresentation pt = (PolygonOnTriangulationRepresentation)cr;
                i++;
                if (i > index)
                {
                    break;
                }

                if (i == index)
                {
                    t = pt.Triangulation();
                    p = pt.PolygonOnTriangulation();
                    l = e.Placement * pt.Location();
                    return;
                }
            }

            itcr.Next();
        }

        l = new Placement();
        p = null;
        t = null;
    }

    /// <summary>
    /// True if the edge has two pcurves in the parametric space of the face (it is on the closing curve of a closed
    /// surface), or two polygons on its triangulation.
    /// </summary>
    public static bool IsClosed(in Edge e, in Face f)
    {
        Surface? s = Tool.Surface(f, out Placement l);
        if (IsClosed(e, s, l))
        {
            return true;
        }

        Triangulation? t = Tool.Triangulation(f, out l);
        return IsClosed(e, t, l);
    }

    /// <summary>
    /// True if the edge has two pcurves in the parametric space of the surface (it is on the closing curve of a closed
    /// surface). False for planes.
    /// </summary>
    public static bool IsClosed(in Edge e, Surface? s, in Placement L)
    {
        // modified by NIZNHY-PKV Fri Oct 17 12:16:58 2008f
        if (IsPlane(s))
        {
            return false;
        }

        Placement l = L.LeftDivided(e.Placement);

        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsCurveOnSurface(s, l) && cr.IsCurveOnClosedSurface)
            {
                return true;
            }

            itcr.Next();
        }

        return false;
    }

    /// <summary>True if the edge has two arrays of indices in the triangulation.</summary>
    public static bool IsClosed(in Edge e, Triangulation? t, in Placement L)
    {
        if (t is null)
        {
            return false;
        }

        Placement l = L.LeftDivided(e.Placement);

        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsPolygonOnTriangulation(t, l) && cr.IsPolygonOnClosedTriangulation)
            {
                return true;
            }

            itcr.Next();
        }

        return false;
    }

    /// <summary>The tolerance of the edge, at least Precision::Confusion().</summary>
    public static double Tolerance(in Edge e)
    {
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        double p = te.Tolerance();
        double pMin = global::Kerf.Engine.Foundation.Precision.Confusion();
        if (p > pMin)
        {
            return p;
        }
        else
        {
            return pMin;
        }
    }

    /// <summary>The SameParameter flag of the edge.</summary>
    public static bool SameParameter(in Edge e)
    {
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        return te.SameParameter();
    }

    /// <summary>The SameRange flag of the edge.</summary>
    public static bool SameRange(in Edge e)
    {
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        return te.SameRange();
    }

    /// <summary>True if the edge is degenerated.</summary>
    public static bool Degenerated(in Edge e)
    {
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        return te.Degenerated();
    }

    /// <summary>The range of the edge: of its 3D curve, else of its first curve on a surface; zeros if none.</summary>
    public static void Range(in Edge e, out double first, out double last)
    {
        //  set the range to all the representations
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsCurve3D)
            {
                Curve3DRepresentation CR = (Curve3DRepresentation)cr;
                if (CR.Curve3D() is not null)
                {
                    first = CR.First();
                    last = CR.Last();
                    return;
                }
            }
            else if (cr.IsCurveOnSurface())
            {
                GCurve CR = (GCurve)cr;
                first = CR.First();
                last = CR.Last();
                return;
            }

            itcr.Next();
        }

        first = last = 0.0;
    }

    /// <summary>The range of the edge's curve on the surface; the edge's range if it has none.</summary>
    /// <remarks>OCCT sets the edge's Modified flag here; the port does too, unless the edge is frozen.</remarks>
    public static void Range(in Edge e, Surface? s, in Placement L, out double first, out double last)
    {
        Placement l = L.LeftDivided(e.Placement);

        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());
        first = last = 0.0;

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsCurveOnSurface(s, l))
            {
                CurveOnSurfaceRepresentation CR = (CurveOnSurfaceRepresentation)cr;
                CR.Range(out first, out last);
                break;
            }

            itcr.Next();
        }

        if (!itcr.More())
        {
            Range(e, out first, out last);
        }

        // OCCT (occt-issues.md): a query that sets the Modified flag. Kerf: frozen: not on a frozen edge.
        if (!e.TShape()!.IsFrozen)
        {
            e.TShape()!.Modified(true);
        }
    }

    /// <summary>The range of the edge's curve on the face; the edge's range if it has none.</summary>
    public static void Range(in Edge e, in Face f, out double first, out double last)
    {
        Surface? s = Tool.Surface(f, out Placement l);
        Range(e, s, l, out first, out last);
    }

    /// <summary>
    /// The UV points at the ends of the edge's curve on the surface; for a plane without one, the projections of the
    /// vertices; zeros otherwise.
    /// </summary>
    public static void UVPoints(in Edge e,
                                Surface? s,
                                in Placement L,
                                out Point2D pFirst,
                                out Point2D pLast)
    {
        Placement l = L.LeftDivided(e.Placement);
        bool eisreversed = (e.Orientation == Reversed);

        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsCurveOnSurface(s, l))
            {
                if (cr.IsCurveOnClosedSurface && eisreversed)
                {
                    CurveOnClosedSurface CR = (CurveOnClosedSurface)cr;
                    CR.UVPoints2(out pFirst, out pLast);
                }
                else
                {
                    CurveOnSurfaceRepresentation CR = (CurveOnSurfaceRepresentation)cr;
                    CR.UVPoints(out pFirst, out pLast);
                }

                return;
            }

            itcr.Next();
        }

        // for planar surface project the vertices
        // modif 21-05-97 : for RectangularTrimmedSurface, project the vertices
        PlaneSurface? gp;
        TrimmedSurface? grts = s as TrimmedSurface;
        if (grts is not null)
        {
            gp = grts.BasisSurface as PlaneSurface;
        }
        else
        {
            gp = s as PlaneSurface;
        }
        // end of modification from 21-05-97

        if (gp is not null)
        {
            // get the two vertices
            Exploration.Vertices(e, out Vertex vf, out Vertex vl);

            Placement linverted = L.Inverted();
            vf.Move(linverted, false);
            vl.Move(linverted, false);
            double u, v;
            Plane3D pln = gp.Plane;

            u = v = 0.0;
            if (!vf.IsDefault)
            {
                Point3D pf = Tool.Pnt(vf);
                global::Kerf.Engine.Geometry.ElSLib.Parameters(pln, pf, out u, out v);
            }

            pFirst = new Point2D(u, v);

            u = v = 0.0;
            if (!vl.IsDefault)
            {
                Point3D pl = Tool.Pnt(vl);
                global::Kerf.Engine.Geometry.ElSLib.Parameters(pln, pl, out u, out v);
            }

            pLast = new Point2D(u, v);
        }
        else
        {
            pFirst = new Point2D(0.0, 0.0);
            pLast = new Point2D(0.0, 0.0);
        }
    }

    /// <summary>The UV points at the ends of the edge's curve on the face.</summary>
    public static void UVPoints(in Edge e, in Face f, out Point2D pFirst, out Point2D pLast)
    {
        Surface? s = Tool.Surface(f, out Placement l);
        Edge localEdge = e;
        if (f.Orientation == Reversed)
        {
            localEdge.Reverse();
        }

        UVPoints(localEdge, s, l, out pFirst, out pLast);
    }

    /// <summary>Sets the UV points at the ends of the edge's curve on the surface.</summary>
    /// <remarks>Internal: it changes the edge, and throws <see cref="ImmutableObjectException"/> on a frozen one.</remarks>
    internal static void SetUVPoints(in Edge e,
                                     Surface? s,
                                     in Placement L,
                                     in Point2D pFirst,
                                     in Point2D pLast)
    {
        Placement l = L.LeftDivided(e.Placement);
        bool eisreversed = (e.Orientation == Reversed);

        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsCurveOnSurface(s, l))
            {
                if (cr.IsCurveOnClosedSurface && eisreversed)
                {
                    CurveOnClosedSurface cs = (CurveOnClosedSurface)cr;
                    cs.SetUVPoints2(pFirst, pLast);
                }
                else
                {
                    CurveOnSurfaceRepresentation cs = (CurveOnSurfaceRepresentation)cr;
                    cs.SetUVPoints(pFirst, pLast);
                }
            }

            itcr.Next();
        }
    }

    /// <summary>Sets the UV points at the ends of the edge's curve on the face.</summary>
    /// <remarks>Internal: it changes the edge, and throws <see cref="ImmutableObjectException"/> on a frozen one.</remarks>
    internal static void SetUVPoints(in Edge e, in Face f, in Point2D pFirst, in Point2D pLast)
    {
        Surface? s = Tool.Surface(f, out Placement l);
        Edge localEdge = e;
        if (f.Orientation == Reversed)
        {
            localEdge.Reverse();
        }

        SetUVPoints(localEdge, s, l, pFirst, pLast);
    }

    /// <summary>True if the edge has a continuity between the surfaces of the two faces.</summary>
    public static bool HasContinuity(in Edge e, in Face f1, in Face f2)
    {
        Surface? s1 = Tool.Surface(f1, out Placement l1);
        Surface? s2 = Tool.Surface(f2, out Placement l2);
        return HasContinuity(e, s1, s2, l1, l2);
    }

    /// <summary>The continuity of the edge between the surfaces of the two faces (C0 if none is stored).</summary>
    public static Continuity Continuity(in Edge e, in Face f1, in Face f2)
    {
        Surface? s1 = Tool.Surface(f1, out Placement l1);
        Surface? s2 = Tool.Surface(f2, out Placement l2);
        return Continuity(e, s1, s2, l1, l2);
    }

    /// <summary>True if the edge has a continuity between the two surfaces.</summary>
    public static bool HasContinuity(in Edge e,
                                     Surface? s1,
                                     Surface? s2,
                                     in Placement L1,
                                     in Placement L2)
    {
        Placement eloc = e.Placement;
        Placement l1 = L1.LeftDivided(eloc);
        Placement l2 = L2.LeftDivided(eloc);

        // find the representation
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsRegularity(s1, s2, l1, l2))
            {
                return true;
            }

            itcr.Next();
        }

        return false;
    }

    /// <summary>The continuity of the edge between the two surfaces (C0 if none is stored).</summary>
    public static Continuity Continuity(in Edge e,
                                           Surface? s1,
                                           Surface? s2,
                                           in Placement L1,
                                           in Placement L2)
    {
        Placement l1 = L1.LeftDivided(e.Placement);
        Placement l2 = L2.LeftDivided(e.Placement);

        // find the representation
        // OCCT reads ChangeCurves(), which the port guards against frozen edges: Curves() is the same list
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(((BrepTEdge)e.TShape()!).Curves());

        while (itcr.More())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsRegularity(s1, s2, l1, l2))
            {
                return cr.Continuity();
            }

            itcr.Next();
        }

        return C0;
    }

    /// <summary>True if the edge has a continuity between some two surfaces.</summary>
    public static bool HasContinuity(in Edge e)
    {
        BrepTEdge te = (BrepTEdge)e.TShape()!;
        var itcr = new NCollection_List<CurveRepresentation>.Iterator(te.Curves());
        for (; itcr.More(); itcr.Next())
        {
            CurveRepresentation cr = itcr.Value();
            if (cr.IsRegularity())
            {
                return true;
            }
        }

        return false;
    }

    /// <summary>The highest continuity stored on the edge (C0 if none).</summary>
    public static Continuity MaxContinuity(in Edge edge)
    {
        Continuity maxCont = C0;
        // OCCT reads ChangeCurves(), which the port guards against frozen edges: Curves() is the same list
        for (var reprIter = new NCollection_List<CurveRepresentation>.Iterator(((BrepTEdge)edge.TShape()!).Curves());
             reprIter.More();
             reprIter.Next())
        {
            CurveRepresentation repr = reprIter.Value();
            if (repr.IsRegularity())
            {
                Continuity cont = repr.Continuity();
                if ((int)cont > (int)maxCont)
                {
                    maxCont = cont;
                }
            }
        }

        return maxCont;
    }

    /// <summary>The 3D point of the vertex, placed.</summary>
    /// <exception cref="NullObjectException">The vertex is null.</exception>
    public static Point3D Pnt(in Vertex v)
    {
        BrepTVertex? tv = (BrepTVertex?)v.TShape();

        if (tv is null)
        {
            throw new NullObjectException("BRep_Tool:: TopoDS_Vertex hasn't gp_Pnt");
        }

        Placement inner = tv.Location();
        if (!inner.IsIdentity)
        {
            // Kerf (decision 87707): the two placements together, which may cancel, before the point is rounded by either
            Placement at = v.Placement * inner;
            return at.IsIdentity ? tv.Drawn() : tv.Drawn().Transformed(at.Transform);
        }

        Point3D p = tv.Pnt();
        if (v.Placement.IsIdentity)
        {
            return p;
        }

        return p.Transformed(v.Placement.Transform);
    }

    /// <summary>The tolerance of the vertex, at least Precision::Confusion().</summary>
    /// <exception cref="NullObjectException">The vertex is null.</exception>
    public static double Tolerance(in Vertex v)
    {
        BrepTVertex? tVert = (BrepTVertex?)v.TShape();

        if (tVert is null)
        {
            throw new NullObjectException("BRep_Tool:: TopoDS_Vertex hasn't gp_Pnt");
        }

        double p = tVert.Tolerance();
        double pMin = global::Kerf.Engine.Foundation.Precision.Confusion();
        if (p > pMin)
        {
            return p;
        }
        else
        {
            return pMin;
        }
    }

    /// <summary>
    /// The parameter of the vertex on the edge, if it has one: true, with the parameter. On false the port sets
    /// <paramref name="param"/> to 0 (OCCT leaves it unchanged).
    /// </summary>
    public static bool Parameter(in Vertex v, in Edge e, out double param)
    {
        param = 0.0;
        // Search the vertex in the edge

        bool rev = false;
        Shape vf = new Shape();
        Orientation orient = Internal;

        var itv = new Iterator(e.Oriented(Forward));

        // if the edge has no vertices
        // and is degenerated use the vertex orientation
        // RLE, june 94

        if (!itv.More() && Tool.Degenerated(e))
        {
            orient = v.Orientation;
        }

        while (itv.More())
        {
            Shape vcur = itv.Value();
            if (v.IsSame(vcur))
            {
                if (vf.IsDefault)
                {
                    vf = vcur;
                }
                else
                {
                    rev = e.Orientation == Reversed;
                    if (vcur.Orientation == v.Orientation)
                    {
                        vf = vcur;
                    }
                }
            }

            itv.Next();
        }

        if (!vf.IsDefault)
        {
            orient = vf.Orientation;
        }

        double f, l;

        if (orient == Forward)
        {
            Tool.Range(e, out f, out l);
            param = (rev) ? l : f;
            return true;
        }

        else if (orient == Reversed)
        {
            Tool.Range(e, out f, out l);
            param = (rev) ? f : l;
            return true;
        }

        else
        {
            Curve3D? c = Tool.Curve(e, out Placement L, out f, out l);
            L = L.LeftDivided(v.Placement);
            if (c is not null || Tool.Degenerated(e))
            {
                BrepTVertex tv = (BrepTVertex)v.TShape()!;
                var itpr = new NCollection_List<PointRepresentation>.Iterator(tv.Points());

                while (itpr.More())
                {
                    PointRepresentation pr = itpr.Value();
                    if (pr.IsPointOnCurve(c, L))
                    {
                        double p = pr.Parameter();
                        double res = p; // SVV 4 nov 99 - to avoid warnings on Linux
                        if (c is not null)
                        {
                            // Closed curves RLE 16 june 94
                            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(f))
                            {
                                param = pr.Parameter(); // p;
                                return true;
                            }

                            if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(l))
                            {
                                param = pr.Parameter(); // p;
                                return true;
                            }

                            Point3D pf = c.Value(f).Transformed(L.Transform);
                            Point3D pl = c.Value(l).Transformed(L.Transform);
                            double tol = Tool.Tolerance(v);
                            if (pf.DistanceTo(pl) < tol)
                            {
                                if (pf.DistanceTo(Tool.Pnt(v)) < tol)
                                {
                                    if (v.Orientation == Forward)
                                    {
                                        res = f; // p = f;
                                    }
                                    else
                                    {
                                        res = l; // p = l;
                                    }
                                }
                            }
                        }

                        param = res; // p;
                        return true;
                    }

                    itpr.Next();
                }
            }
            else
            {
                // no 3d curve !!
                // let us try with the first pcurve
                Tool.CurveOnSurface(e, out Curve2D? pc, out Surface? s, out L, out f, out l);
                L = L.LeftDivided(v.Placement);
                BrepTVertex tv = (BrepTVertex)v.TShape()!;
                var itpr = new NCollection_List<PointRepresentation>.Iterator(tv.Points());

                while (itpr.More())
                {
                    PointRepresentation pr = itpr.Value();
                    if (pr.IsPointOnCurveOnSurface(pc, s, L))
                    {
                        double p = pr.Parameter();
                        // Closed curves RLE 16 june 94
                        if (pc!.IsClosed)
                        {
                            if ((p == pc.FirstParameter) || (p == pc.LastParameter))
                            {
                                if (v.Orientation == Forward)
                                {
                                    p = pc.FirstParameter;
                                }
                                else
                                {
                                    p = pc.LastParameter;
                                }
                            }
                        }

                        param = p;
                        return true;
                    }

                    itpr.Next();
                }
            }
        }

        return false;
    }

    /// <summary>The parameter of the vertex on the edge.</summary>
    /// <exception cref="NoSuchObjectException">The vertex has no parameter on the edge.</exception>
    public static double Parameter(in Vertex v, in Edge e)
    {
        if (Parameter(v, e, out double p))
        {
            return p;
        }

        throw new NoSuchObjectException("BRep_Tool:: no parameter on edge");
    }

    /// <summary>The parameter of the vertex on the edge's curve on the face.</summary>
    /// <exception cref="NoSuchObjectException">The vertex has no parameter on the edge.</exception>
    public static double Parameter(in Vertex v, in Edge e, in Face f)
    {
        Surface? s = Tool.Surface(f, out Placement l);
        return Tool.Parameter(v, e, s, l);
    }

    /// <summary>The parameter of the vertex on the edge's curve on the surface.</summary>
    /// <exception cref="NoSuchObjectException">The vertex has no parameter on the edge.</exception>
    public static double Parameter(in Vertex v, in Edge e, Surface? s, in Placement L)
    {
        // Search the vertex in the edge

        bool rev = false;
        Shape vf = new Shape();
        var itv = new Iterator(e.Oriented(Forward));

        while (itv.More())
        {
            if (v.IsSame(itv.Value()))
            {
                if (vf.IsDefault)
                {
                    vf = itv.Value();
                }
                else
                {
                    rev = e.Orientation == Reversed;
                    if (itv.Value().Orientation == v.Orientation)
                    {
                        vf = itv.Value();
                    }
                }
            }

            itv.Next();
        }

        Orientation orient = Internal;
        if (!vf.IsDefault)
        {
            orient = vf.Orientation;
        }

        double f, l;

        if (orient == Forward)
        {
            Tool.Range(e, s, L, out f, out l);
            return (rev) ? l : f;
        }

        else if (orient == Reversed)
        {
            Tool.Range(e, s, L, out f, out l);
            return (rev) ? f : l;
        }

        else
        {
            Curve2D? pc = Tool.CurveOnSurface(e, s, L, out f, out l);
            BrepTVertex tv = (BrepTVertex)v.TShape()!;
            var itpr = new NCollection_List<PointRepresentation>.Iterator(tv.Points());

            while (itpr.More())
            {
                if (itpr.Value().IsPointOnCurveOnSurface(pc, s, L))
                {
                    return itpr.Value().Parameter();
                }

                itpr.Next();
            }
        }

        //----------------------------------------------------------

        Curve3D? c = Tool.Curve(e, out Placement l1, out f, out l);
        l1 = l1.LeftDivided(v.Placement);
        if (c is not null || Degenerated(e))
        {
            BrepTVertex tv = (BrepTVertex)v.TShape()!;
            var itpr = new NCollection_List<PointRepresentation>.Iterator(tv.Points());

            while (itpr.More())
            {
                PointRepresentation pr = itpr.Value();
                if (pr.IsPointOnCurve(c, l1))
                {
                    double p = pr.Parameter();
                    double res = p;
                    if (c is not null)
                    {
                        // Closed curves RLE 16 june 94
                        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(f))
                        {
                            return res;
                        }

                        if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(l))
                        {
                            return res;
                        }

                        Point3D pf = c.Value(f).Transformed(l1.Transform);
                        Point3D pl = c.Value(l).Transformed(l1.Transform);
                        double tol = Tool.Tolerance(v);
                        if (pf.DistanceTo(pl) < tol)
                        {
                            if (pf.DistanceTo(Tool.Pnt(v)) < tol)
                            {
                                if (v.Orientation == Forward)
                                {
                                    res = f;
                                }
                                else
                                {
                                    res = l;
                                }
                            }
                        }
                    }

                    return res;
                }

                itpr.Next();
            }
        }

        //----------------------------------------------------------

        throw new NoSuchObjectException("BRep_Tool:: no parameter on edge");
    }

    /// <summary>The parameters of the vertex on the face.</summary>
    /// <exception cref="NoSuchObjectException">The vertex has no parameters on the face.</exception>
    public static Point2D Parameters(in Vertex v, in Face f)
    {
        Surface? s = Tool.Surface(f, out Placement l);
        l = l.LeftDivided(v.Placement);
        BrepTVertex tv = (BrepTVertex)v.TShape()!;
        var itpr = new NCollection_List<PointRepresentation>.Iterator(tv.Points());

        // It is checked if there is PointRepresentation (case non Manifold)
        while (itpr.More())
        {
            if (itpr.Value().IsPointOnSurface(s, l))
            {
                return new Point2D(itpr.Value().Parameter(), itpr.Value().Parameter2());
            }

            itpr.Next();
        }

        Vertex vf, vl;
        Edge e;
        // Otherwise the edges are searched (PMN 4/06/97) It is not possible to succeed 999/1000!
        // even if often there is a way to make more economically than above...
        var exp = new Explorer();
        for (exp.Init(f, ShapeKind.Edge); exp.More(); exp.Next())
        {
            e = ShapeCasts.Edge(exp.Current());
            Exploration.Vertices(e, out vf, out vl);
            if ((v.IsSame(vf)) || (v.IsSame(vl)))
            {
                UVPoints(e, f, out Point2D pf, out Point2D pl);
                if (v.IsSame(vf))
                {
                    return pf;
                }
                else
                {
                    return pl; // Ambiguity (natural) for degenerated edges.
                }
            }
        }

        throw new NoSuchObjectException("BRep_Tool:: no parameters on surface");
    }

    /// <summary>
    /// True for a shell whose edges are each shared by two of its faces, a wire whose vertices are each shared by two
    /// of its edges, or an edge whose two vertices are the same; for other shapes, the Closed flag.
    /// </summary>
    public static bool IsClosed(in Shape shape)
    {
        if (shape.Type == ShapeKind.Shell)
        {
            return NoFreeEdge(shape);
        }
        else if (shape.Type == ShapeKind.Wire)
        {
            var map = new HashSet<Shape>(ShapeHasher.Instance);
            var exp = new Explorer(shape.Oriented(Forward), ShapeKind.Vertex);
            bool hasBound = false;
            for (; exp.More(); exp.Next())
            {
                Shape v = exp.Current();
                if (v.Orientation == Internal || v.Orientation == External)
                {
                    continue;
                }

                hasBound = true;
                if (!map.Add(v))
                {
                    map.Remove(v);
                }
            }

            return hasBound && map.Count == 0;
        }
        else if (shape.Type == ShapeKind.Edge)
        {
            Exploration.Vertices(ShapeCasts.Edge(shape), out Vertex vFirst, out Vertex vLast);
            return !vFirst.IsDefault && vFirst.IsSame(vLast);
        }

        return shape.ClosedFlag;
    }

    /// <summary>True for a face taken as a one-face shell: each of its edges is met twice.</summary>
    internal static bool IsClosedAsFace(in Shape face) => NoFreeEdge(face);

    private static bool NoFreeEdge(in Shape shape)
    {
        var map = new HashSet<Shape>(ShapeHasher.Instance);
        var exp = new Explorer(shape.Oriented(Forward), ShapeKind.Edge);
        bool hasBound = false;
        for (; exp.More(); exp.Next())
        {
            Edge e = ShapeCasts.Edge(exp.Current());
            if (Tool.Degenerated(e) || e.Orientation == Internal || e.Orientation == External)
            {
                continue;
            }

            hasBound = true;
            if (!map.Add(e))
            {
                map.Remove(e);
            }
        }

        return hasBound && map.Count == 0;
    }

    // modified by NIZNHY-PKV Fri Oct 17 14:09:58 2008 f
    // Kerf (lane PRF3, decision 3568): internal, for the wire check's face-wide shortcut, which must ask what IsClosed asks
    internal static bool IsPlane(Surface? aS)
    {
        bool bRet;
        PlaneSurface? gp;
        TrimmedSurface? grts = aS as TrimmedSurface;
        OffsetSurface? gofs = aS as OffsetSurface;

        if (gofs is not null)
        {
            gp = gofs.BasisSurface as PlaneSurface;
        }
        else if (grts is not null)
        {
            gp = grts.BasisSurface as PlaneSurface;
        }
        else
        {
            gp = aS as PlaneSurface;
        }

        bRet = gp is not null;

        return bRet;
    }

    /// <summary>The largest tolerance of the sub-shapes of the given type (FACE, EDGE or VERTEX); 0 otherwise.</summary>
    public static double MaxTolerance(in Shape shape, ShapeKind subShape)
    {
        double tol = 0.0;

        // Explorer Shape-Subshape.
        var expSS = new Explorer(shape, subShape);
        if (subShape == ShapeKind.Face)
        {
            for (; expSS.More(); expSS.Next())
            {
                Shape currentSubShape = expSS.Current();
                tol = Max(tol, Tolerance(ShapeCasts.Face(currentSubShape)));
            }
        }
        else if (subShape == ShapeKind.Edge)
        {
            for (; expSS.More(); expSS.Next())
            {
                Shape currentSubShape = expSS.Current();
                tol = Max(tol, Tolerance(ShapeCasts.Edge(currentSubShape)));
            }
        }
        else if (subShape == ShapeKind.Vertex)
        {
            for (; expSS.More(); expSS.Next())
            {
                Shape currentSubShape = expSS.Current();
                tol = Max(tol, Tolerance(ShapeCasts.Vertex(currentSubShape)));
            }
        }

        return tol;
    }
}
