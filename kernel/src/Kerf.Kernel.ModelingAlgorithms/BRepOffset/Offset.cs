// Port of: src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Offset.hxx
// Port of: src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Offset.lxx
// Port of: src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Offset.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1995-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Construction.Surfaces;
using Kerf.Engine.Construction.Values;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Geometry.CurveKind;
using static Kerf.Geometry.JoinKind;
using static Kerf.Geometry.Continuity;
using static Kerf.Geometry.SurfaceKind;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Offsets;

/// <summary>
/// Kerf (decision 2819): which way a face's offset goes at a point the face comes to, an apex or a pole
/// (<see cref="Offset.WayAtItsPoint"/>).
/// </summary>
internal enum PointWay
{
    /// <summary>No point the offset turns at: no apex or pole, or one where the normal hardly turns (a sphere's).</summary>
    None,
    /// <summary>Away from the axis the face closes about there.</summary>
    Away,
    /// <summary>Towards that axis, across it.</summary>
    Towards,
    /// <summary>
    /// A point whose way can't be read soundly: the normal has no single limit there, the face leaves it along its axis, or
    /// the face turns over within the offset's reach of it. The offset is refused, never guessed.
    /// </summary>
    Unread,
    /// <summary>
    /// A point whose way is read, but whose offset OCCT can't be trusted to make (review 4): the offset of the point isn't
    /// proved a circle about an axis through it (the face isn't a cone, nor a surface of revolution about such an axis), or,
    /// where the offset goes away from the axis, the face bends more tightly near the point than the offset. OCCT caps such a
    /// point as if it were round, and gave solids of the wrong size there, nothing said. The offset is refused.
    /// </summary>
    NotRound,
}

/// <summary>Builds the offset of a face, or the pipe or sphere joining offsets along an edge or at a vertex.</summary>
/// <remarks>
/// <para>
/// The offset of a face (<see cref="Init(in Face, double, bool, JoinKind)"/>) only reads the face: its
/// edges and vertices are new, but for those taken from <c>Created</c>, the images of its edges and vertices in the
/// offsets of other faces. As in OCCT, the offset writes pcurves on the new face and ranges into those
/// <c>Created</c> edges, in place: they are the 3D offset's own working edges and must be unfrozen (a frozen one throws
/// <see cref="ImmutableObjectException"/> at the first write).
/// </para>
/// <para>
/// The pipe along an edge and the sphere at a vertex write pcurves, ranges and flags into the edges they are given
/// (<c>Edge1</c>, <c>Edge2</c>, <c>FirstEdge</c>, <c>LastEdge</c>, the edges of <c>LEdge</c>), so that the pipe or
/// sphere shares them with the faces' offsets. Inside an operation's working overlay that takes writes (the 3D offset's
/// run) they are written in place, as in OCCT. Outside one, the construction runs in a working overlay of its own
/// (unit 10H5, <see cref="WorkingOverlay"/>): the writes into a caller's frozen edges go to working copies, and the
/// face holds new TShapes only for the edges and vertices that changed (the caller's own where, say, a vertex's
/// tolerance didn't grow).
/// </para>
/// <para>
/// <see cref="Face"/> and <see cref="Generated"/> freeze what they return (a publication point); ported code reads
/// <see cref="InternalFace"/> and <see cref="InternalGenerated"/>, which don't.
/// </para>
/// </remarks>
internal sealed class Offset
{
    private Shape _shape = new();
    private OffsetStatus _status = OffsetStatus.Unknown;
    private Face _face = new();

    // OCCT_DEBUG statics (Affich, NbOFFSET) and their blocks are left out.

    private static Point3D GetFarestCorner(in Wire aWire)
    {
        var vertices = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(aWire, ShapeKind.Vertex, vertices);

        double maxDist = 0.0;
        Point3D thePoint = new();
        for (int i = 0; i < vertices.Count; i++)
        {
            for (int j = 0; j < vertices.Count; j++)
            {
                Vertex v1 = ShapeCasts.Vertex(vertices[i]);
                Vertex v2 = ShapeCasts.Vertex(vertices[j]);
                Point3D p1 = Tool.Pnt(v1);
                Point3D p2 = Tool.Pnt(v2);
                double dist = p1.DistanceSquaredTo(p2);
                if (dist > maxDist)
                {
                    maxDist = dist;
                    thePoint = p1;
                }
            }
        }

        return thePoint;
    }

    //=================================================================================================

    private static void UpdateEdge(in Edge e, Curve3D? c, in Placement l, double tol)
    {
        // Cut curves to avoid copies in the extensions.
        var b = new BrepBuilder();
        if (c is TrimmedCurve3D bc)
        {
            b.UpdateEdge(e, bc.BasisCurve, l, tol);
        }
        else
        {
            b.UpdateEdge(e, c, l, tol);
        }
    }

    //=================================================================================================

    private static void UpdateEdge(in Edge e, Curve2D? c, in Face f, double tol)
    {
        // Cut curves to avoid copies in the extensions.
        var b = new BrepBuilder();
        if (c is TrimmedCurve2D bc)
        {
            b.UpdateEdge(e, bc.BasisCurve, f, tol);
        }
        else
        {
            b.UpdateEdge(e, c, f, tol);
        }
    }

    //=================================================================================================

    private static void UpdateEdge(in Edge e, Curve2D? c1, Curve2D? c2, in Face f, double tol)
    {
        // Cut curves to avoid copies in the extensions.
        var b = new BrepBuilder();
        Curve2D? nc1, nc2;
        if (c1 is TrimmedCurve2D bc1)
        {
            nc1 = bc1.BasisCurve;
        }
        else
        {
            nc1 = c1;
        }
        if (c2 is TrimmedCurve2D bc2)
        {
            nc2 = bc2.BasisCurve;
        }
        else
        {
            nc2 = c2;
        }
        b.UpdateEdge(e, nc1, nc2, f, tol);
    }

    //=======================================================================
    // function : ComputeCurve3d
    // purpose  : Particular case of Curve On Surface.
    //=======================================================================

    private static void ComputeCurve3d(in Edge edge, Curve2D curve, Surface surf, in Placement loc,
                                       double tol)
    {
        // try to find the particular case
        // if not found call BRepLib::BuildCurve3d

        bool isComputed = false;

        // Search only isos on analytic surfaces.
        var c = new CurveAdaptor2D(curve);
        var s = new SurfaceAdaptor(surf);
        CurveKind cTy = c.GetType();
        SurfaceKind sTy = s.GetType();
        var theBuilder = new BrepBuilder();

        if (sTy != Plane)
        { // if plane buildcurve3d manage KPart
            if (cTy == Line)
            {
                Direction2D d = c.Line().Direction;
                if (d.IsParallel(Constants.DX2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                { // Iso V.
                    if (sTy == SurfaceKind.Sphere)
                    {
                        Point2D p = c.Line().Origin;
                        if (Math.Abs(Math.Abs(p.Y) - M_PI / 2.0) < global::Kerf.Engine.Foundation.Precision.PConfusion())
                        {
                            theBuilder.Degenerated(edge, true);
                        }
                        else
                        {
                            Sphere3D sph = s.Sphere();
                            CoordinateSystem axis = sph.CoordinateSystem;
                            Circle3D ci = global::Kerf.Engine.Geometry.ElSLib.SphereVIso(axis, sph.Radius, p.Y);
                            Direction3D dRev = axis.XDirection.Cross(axis.YDirection);
                            var axeRev = new Axis3D(axis.Origin, dRev);
                            ci = ci.Rotated(axeRev, p.X);
                            CircleCurve3D circle = new CircleCurve3D(ci);
                            if (d.IsOpposite(Constants.DX2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                            {
                                circle.Reverse();
                            }
                            UpdateEdge(edge, circle, loc, tol);
                        }
                        isComputed = true;
                    }
                    else if (sTy == SurfaceKind.Cylinder)
                    {
                        Cylinder3D cyl = s.Cylinder();
                        Point2D p = c.Line().Origin;
                        CoordinateSystem axis = cyl.CoordinateSystem;
                        Circle3D ci = global::Kerf.Engine.Geometry.ElSLib.CylinderVIso(axis, cyl.Radius, p.Y);
                        Direction3D dRev = axis.XDirection.Cross(axis.YDirection);
                        var axeRev = new Axis3D(axis.Origin, dRev);
                        ci = ci.Rotated(axeRev, p.X);
                        CircleCurve3D circle = new CircleCurve3D(ci);
                        if (d.IsOpposite(Constants.DX2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                        {
                            circle.Reverse();
                        }
                        UpdateEdge(edge, circle, loc, tol);
                        isComputed = true;
                    }
                    else if (sTy == SurfaceKind.Cone)
                    {
                        Cone3D cone = s.Cone();
                        Point2D p = c.Line().Origin;
                        CoordinateSystem axis = cone.CoordinateSystem;
                        Circle3D ci = global::Kerf.Engine.Geometry.ElSLib.ConeVIso(axis, cone.ReferenceRadius, cone.SemiAngle.Radians, p.Y);
                        Direction3D dRev = axis.XDirection.Cross(axis.YDirection);
                        var axeRev = new Axis3D(axis.Origin, dRev);
                        ci = ci.Rotated(axeRev, p.X);
                        CircleCurve3D circle = new CircleCurve3D(ci);
                        if (d.IsOpposite(Constants.DX2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                        {
                            circle.Reverse();
                        }
                        UpdateEdge(edge, circle, loc, tol);
                        isComputed = true;
                    }
                    else if (sTy == SurfaceKind.Torus)
                    {
                        Torus3D tore = s.Torus();
                        Point2D p = c.Line().Origin;
                        CoordinateSystem axis = tore.CoordinateSystem;
                        Circle3D ci = global::Kerf.Engine.Geometry.ElSLib.TorusVIso(axis, tore.MajorRadius, tore.MinorRadius, p.Y);
                        Direction3D dRev = axis.XDirection.Cross(axis.YDirection);
                        var axeRev = new Axis3D(axis.Origin, dRev);
                        ci = ci.Rotated(axeRev, p.X);
                        CircleCurve3D circle = new CircleCurve3D(ci);
                        if (d.IsOpposite(Constants.DX2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                        {
                            circle.Reverse();
                        }
                        UpdateEdge(edge, circle, loc, tol);
                        isComputed = true;
                    }
                }
                else if (d.IsParallel(Constants.DY2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                { // Iso U.
                    if (sTy == SurfaceKind.Sphere)
                    {
                        Sphere3D sph = s.Sphere();
                        Point2D p = c.Line().Origin;
                        CoordinateSystem axis = sph.CoordinateSystem;
                        // calculate iso 0.
                        Circle3D ci = global::Kerf.Engine.Geometry.ElSLib.SphereUIso(axis, sph.Radius, 0.0);

                        // set to sameparameter (rotation of circle - offset of Y)
                        Direction3D dRev = axis.XDirection.Cross(axis.ZDirection);
                        var axeRev = new Axis3D(axis.Origin, dRev);
                        ci = ci.Rotated(axeRev, p.Y);

                        // transformation en iso U ( = P.X())
                        dRev = axis.XDirection.Cross(axis.YDirection);
                        axeRev = new Axis3D(axis.Origin, dRev);
                        ci = ci.Rotated(axeRev, p.X);
                        CircleCurve3D circle = new CircleCurve3D(ci);

                        if (d.IsOpposite(Constants.DY2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                        {
                            circle.Reverse();
                        }
                        UpdateEdge(edge, circle, loc, tol);
                        isComputed = true;
                    }
                    else if (sTy == SurfaceKind.Cylinder)
                    {
                        Cylinder3D cyl = s.Cylinder();
                        Point2D p = c.Line().Origin;
                        Line3D l = global::Kerf.Engine.Geometry.ElSLib.CylinderUIso(cyl.CoordinateSystem, cyl.Radius, p.X);
                        var tr = new Vector3D(l.Direction);
                        tr = tr.Multiplied(p.Y);
                        l = l.Translated(tr);
                        LineCurve3D line = new LineCurve3D(l);
                        if (d.IsOpposite(Constants.DY2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                        {
                            line.Reverse();
                        }
                        UpdateEdge(edge, line, loc, tol);
                        isComputed = true;
                    }
                    else if (sTy == SurfaceKind.Cone)
                    {
                        Cone3D cone = s.Cone();
                        Point2D p = c.Line().Origin;
                        Line3D l = global::Kerf.Engine.Geometry.ElSLib.ConeUIso(cone.CoordinateSystem, cone.ReferenceRadius, cone.SemiAngle.Radians, p.X);
                        var tr = new Vector3D(l.Direction);
                        tr = tr.Multiplied(p.Y);
                        l = l.Translated(tr);
                        LineCurve3D line = new LineCurve3D(l);
                        if (d.IsOpposite(Constants.DY2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                        {
                            line.Reverse();
                        }
                        UpdateEdge(edge, line, loc, tol);
                        isComputed = true;
                    }
                    else if (sTy == SurfaceKind.Torus)
                    {
                        Torus3D tore = s.Torus();
                        Point2D p = c.Line().Origin;
                        CoordinateSystem axis = tore.CoordinateSystem;
                        Circle3D ci = global::Kerf.Engine.Geometry.ElSLib.TorusUIso(axis, tore.MajorRadius, tore.MinorRadius, p.X);
                        ci = ci.Rotated(ci.Axis, p.Y);
                        CircleCurve3D circle = new CircleCurve3D(ci);

                        if (d.IsOpposite(Constants.DY2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                        {
                            circle.Reverse();
                        }
                        UpdateEdge(edge, circle, loc, tol);
                        isComputed = true;
                    }
                }
            }
        }
        else
        { // Cas Plan
            Curve3D c3d = Projections.To3d(curve, s.Plane());
            UpdateEdge(edge, c3d, loc, tol);
            isComputed = true;
        }
        if (!isComputed)
        {
            // BRepLib::BuildCurves3d(Edge,Tol);
            // Les Courbes 3d des edges dans le cas general ne sont calcules que si
            //  necessaire
            // ie dans les tuyaux et les bouchons ..
            //  dans la derniere etapes de MakeShells on reconstruira les courbes3d
            //  des edges du resultat qui n en ont pas.
        }
    }

    //=================================================================================================

    /// <summary>An empty offset.</summary>
    public Offset()
    {
    }

    //=================================================================================================

    /// <summary>The offset of <paramref name="face"/> by <paramref name="offset"/>.</summary>
    public Offset(in Face face, double offset, bool offsetOutside = true,
                             JoinKind joinType = Arc) =>
        Init(face, offset, offsetOutside, joinType);

    //=================================================================================================

    /// <summary>
    /// The offset of <paramref name="face"/>, sharing the edges already generated from other faces:
    /// <c>Created(E) = E'</c>, where E is an edge (or vertex) of the face and E' its image in the offset of another face
    /// sharing E with at least G1 continuity (so two tangent faces generate one edge, no pipe). The edges E' are written
    /// into and must be unfrozen.
    /// </summary>
    public Offset(in Face face, double offset, Dictionary<Shape, Shape> created,
                             bool offsetOutside = true, JoinKind joinType = Arc) =>
        Init(face, offset, created, offsetOutside, joinType);

    //=================================================================================================

    /// <summary>The pipe of radius <paramref name="offset"/> along <paramref name="path"/> between two edges.</summary>
    public Offset(in Edge path, in Edge edge1, in Edge edge2, double offset,
                             bool polynomial = false, double tol = 1.0e-4, Continuity conti = C1) =>
        Init(path, edge1, edge2, offset, polynomial, tol, conti);

    //=================================================================================================

    /// <summary>The pipe along <paramref name="path"/> between two edges, closed by the given end edges.</summary>
    public Offset(in Edge path, in Edge edge1, in Edge edge2, double offset,
                             in Edge firstEdge, in Edge lastEdge, bool polynomial = false,
                             double tol = 1.0e-4, Continuity conti = C1) =>
        Init(path, edge1, edge2, offset, firstEdge, lastEdge, polynomial, tol, conti);

    //=================================================================================================

    /// <summary>
    /// The sphere of radius <paramref name="offset"/> at <paramref name="vertex"/> bounded by the edges
    /// <paramref name="lEdge"/>. <paramref name="tol"/> and <paramref name="conti"/> are used only if
    /// <paramref name="polynomial"/> (for the approximation).
    /// </summary>
    public Offset(in Vertex vertex, NCollection_List<Shape> lEdge, double offset,
                             bool polynomial = false, double tol = 1.0e-4, Continuity conti = C1) =>
        Init(vertex, lEdge, offset, polynomial, tol, conti);

    //=================================================================================================

    /// <summary>Builds the offset of <paramref name="face"/> by <paramref name="offset"/>.</summary>
    public void Init(in Face face, double offset, bool offsetOutside = true,
                     JoinKind joinType = Arc)
    {
        var empty = new Dictionary<Shape, Shape>(ShapeHasher.Instance);
        Init(face, offset, empty, offsetOutside, joinType);
    }

    //=================================================================================================

    /// <summary>
    /// Builds the offset of <paramref name="face"/>, sharing the edges already generated from other faces (see the
    /// constructor). The edges of <paramref name="created"/> are written into and must be unfrozen.
    /// </summary>
    public void Init(in Face face, double offset, Dictionary<Shape, Shape> created,
                     bool offsetOutside = true, JoinKind joinType = Arc)
    {
        _shape = face;
        Moves = offset != 0;
        double myOffset = offset;
        if (face.Orientation == global::Kerf.Topology.Orientation.Reversed)
        {
            myOffset *= -1.0;
        }

        Surface s = Tool.Surface(face, out Placement L)!;
        // On detrime les surfaces, evite des recopies dans les extensions.
        if (s is TrimmedSurface rt)
        {
            s = rt.BasisSurface;
        }
        bool isTransformed = false;
        if ((s is global::Kerf.Geometry.BSplineSurface || s is ExtrusionSurface || s is RevolutionSurface
             || s is global::Kerf.Geometry.OffsetSurface)
            && !L.IsIdentity)
        {
            s = (Surface)s.Copy();
            s.Transform(L.Transform);
            isTransformed = true;
        }
        // particular case of cone
        if (s is ConicalSurface co)
        {
            Point3D Apex = co.Apex;
            global::Kerf.Engine.Geometry.ElSLib.Parameters(co.Cone, Apex, out double uc, out double vc);
            BrepTools.UVBounds(face, out double uu1, out double uu2, out double vv1, out double vv2);
            if (vv2 < vc && co.SemiAngle.Radians > 0)
            {
                myOffset *= -1;
            }
            else if (vv1 > vc && co.SemiAngle.Radians < 0)
            {
                myOffset *= -1;
            }
            if (!co.CoordinateSystem.IsRightHanded)
            {
                myOffset *= -1;
            }
        }

        // Kerf (decision 189301): one that is only C0 by its knots, and smooth across them, is offset as any smooth one
        BrepTools.UVBounds(face, out double us, out double ue, out double vs, out double ve);
        bool smooth = s.Continuity == global::Kerf.Geometry.Continuity.C0 && (myOffset == 0 || BRepOffset.SmoothAcross(s, us, ue, vs, ve, myOffset));
        Surface theSurf = global::Kerf.Engine.Offsets.BRepOffset.Surface(s, myOffset, out _status, smooth);

        // processing offsets of faces with possible degenerated edges
        bool uminDegen = false;
        bool umaxDegen = false;
        bool vminDegen = false;
        bool vmaxDegen = false;
        bool uisoDegen = false;
        Point3D minApex = new(), maxApex = new();
        // Kerf (review 4): how far the offset's iso where it is cut at the axis reaches from its point, which the vertex there
        // covers (a loft's rings, approximated separately, aren't quite of one surface of revolution, so its iso there isn't a
        // point: 1.7e-7 for review 3's crater, beyond the vertex's 1e-7)
        double minReach = 0, maxReach = 0;
        // An apex found above is on the unplaced surface, where the other points made into vertices below are placed by L. OCCT
        // put the apex's vertex unplaced, at the cone's apex as if it weren't moved, so a moved cone's offset came out a valid
        // solid with the wrong volume (decision 2817)
        Point3D Placed(Point3D apex) => !L.IsIdentity && !isTransformed ? apex.Transformed(L.Transform) : apex;
        bool hasSingularity = false;
        double fpar, lpar;
        BrepTools.UVBounds(face, out double uf1, out double uf2, out double vf1, out double vf2);
        // The reach of the cut at the min or max apex, chosen as the points are below
        double Reach(Point2D uv) => Math.Abs(uv.Y - vf1) <= global::Kerf.Engine.Foundation.Precision.Confusion() ? minReach : maxReach;
        if ((!offsetOutside || joinType != Arc)
            && (theSurf.GetType() == typeof(ConicalSurface) || theSurf.GetType() == typeof(global::Kerf.Geometry.OffsetSurface)))
        {
            var degEdges = new NCollection_Sequence<Shape>();
            var explo = new Explorer(face, ShapeKind.Edge);
            for (; explo.More(); explo.Next())
            {
                Edge edge = ShapeCasts.Edge(explo.Current());

                if (Tool.Degenerated(edge))
                {
                    Curve2D c2d = Tool.CurveOnSurface(edge, face, out double aF, out double aL)!;

                    Point2D fPnt2d = c2d.Value(aF), lPnt2d = c2d.Value(aL);

                    Point3D fPnt = s.Value(fPnt2d.X, fPnt2d.Y),
                           lPnt = s.Value(lPnt2d.X, lPnt2d.Y);

                    //  aFPnt.SquareDistance(aLPnt) > Precision::SquareConfusion() -
                    // is a sufficient condition of troubles: non-singular case, but edge is degenerated.
                    // So, normal handling of degenerated edges is not applicable in case of non-singular point.
                    if (fPnt.DistanceSquaredTo(lPnt) < global::Kerf.Engine.Foundation.Precision.SquareConfusion())
                    {
                        degEdges.Append(edge);
                    }
                }
            }
            if (!degEdges.IsEmpty())
            {
                const double tolApex = 1.0e-5;
                // define the iso of singularity (u or v)
                Edge theDegEdge = ShapeCasts.Edge(degEdges[1]);
                Curve2D curve = Tool.CurveOnSurface(theDegEdge, face, out fpar, out lpar)!;
                Point2D fp2d = curve.Value(fpar);
                Point2D lp2d = curve.Value(lpar);
                if (Math.Abs(fp2d.X - lp2d.X) <= global::Kerf.Engine.Foundation.Precision.PConfusion())
                {
                    uisoDegen = true;
                }

                if (degEdges.Length() == 2)
                {
                    if (uisoDegen)
                    {
                        uminDegen = true;
                        umaxDegen = true;
                    }
                    else
                    {
                        vminDegen = true;
                        vmaxDegen = true;
                    }
                }
                else // DegEdges.Length() == 1
                {
                    if (uisoDegen)
                    {
                        if (Math.Abs(fp2d.X - uf1) <= global::Kerf.Engine.Foundation.Precision.Confusion())
                        {
                            uminDegen = true;
                        }
                        else
                        {
                            umaxDegen = true;
                        }
                    }
                    else
                    {
                        if (Math.Abs(fp2d.Y - vf1) <= global::Kerf.Engine.Foundation.Precision.Confusion())
                        {
                            vminDegen = true;
                        }
                        else
                        {
                            vmaxDegen = true;
                        }
                    }
                }
                if (theSurf.GetType() == typeof(ConicalSurface))
                {
                    Cone3D theCone = ((ConicalSurface)theSurf).Cone;
                    Point3D apex = theCone.Apex;
                    global::Kerf.Engine.Geometry.ElSLib.Parameters(theCone, apex, out double uapex, out double vapex);
                    if (vminDegen)
                    {
                        theSurf = new TrimmedSurface(theSurf, uf1, uf2, vapex, vf2);
                        minApex = apex;
                        hasSingularity = true;
                    }
                    else if (vmaxDegen)
                    {
                        theSurf = new TrimmedSurface(theSurf, uf1, uf2, vf1, vapex);
                        maxApex = apex;
                        hasSingularity = true;
                    }
                }
                else // TheSurf->DynamicType() == STANDARD_TYPE(Geom_OffsetSurface)
                {
                    // Kerf (decision 2897): the offset's basis, read before a pole changes the surface: OCCT casts the
                    // surface to Geom_OffsetSurface at each pole, and after the first pole's cut or extension it is a
                    // trimmed surface or a B-spline, so a face with two poles (a lemon) failed with an invalid cast
                    Surface offsetBasis = ((global::Kerf.Geometry.OffsetSurface)theSurf).BasisSurface;
                    // Kerf: the bounds of the extended surface are named aU1.. (C# forbids reusing u1.. below)
                    if (uminDegen)
                    {
                        Curve3D uiso = theSurf.UIsoCurve(uf1);
                        if (OffsetTool.Gabarit(uiso) > tolApex)
                        {
                            Surface basisSurf = offsetBasis;
                            Point3D papex, pfirst, pquart, pmid;
                            papex = basisSurf.Value(uf1, vf1);
                            pfirst = theSurf.Value(uf1, vf1);
                            pquart = theSurf.Value(uf1, 0.75 * vf1 + 0.25 * vf2);
                            pmid = theSurf.Value(uf1, 0.5 * (vf1 + vf2));
                            Vector3D dirApex = (new Vector3D(pfirst, pquart)).Cross(new Vector3D(pfirst, pmid));
                            var lineApex = new LineCurve3D(papex, new Direction3D(dirApex));
                            Vector3D dirGeneratrix = basisSurf.DN(uf1, vf1, 1, 0);
                            var lineGeneratrix = new LineCurve3D(pfirst, new Direction3D(dirGeneratrix));
                            var theExtrema = new ExtremaCurveCurve(lineGeneratrix, lineApex);
                            theExtrema.NearestPoints(out Point3D pint1, out Point3D pint2);
                            double length = pfirst.DistanceTo(pint1);
                            if (offsetOutside)
                            {
                                // Kerf (decision 2893): only for mitred joins (offsetOutside with arc joins doesn't come
                                // here), carried on to the axis straight, along its tangent at the point (the owner's
                                // decision 9), where OCCT's ExtendSurfByLength bends it on with the face's curvature
                                Surface surf = new TrimmedSurface(theSurf, uf1, uf2, vf1, vf2);
                                global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfStraight(ref surf, length, true, false);
                                theSurf = surf;
                                theSurf.ParameterBounds(out double aU1, out double aU2, out double aV1, out double aV2);
                                minApex = theSurf.Value(aU1, vf1);
                            }
                            else
                            {
                                Curve3D viso = theSurf.VIsoCurve(vf1);
                                var projector = new ProjectPointOnCurve(pint1, viso);
                                double newFirstU = MeetsTheAxis(theSurf, true, uf1, uf2, vf1, vf2, projector.LowerDistanceParameter(), papex, dirApex, CutMargin(face, papex, pfirst), out minReach);
                                theSurf = new TrimmedSurface(theSurf, newFirstU, uf2, vf1, vf2);
                                minApex = theSurf.Value(newFirstU, vf1);
                            }
                            hasSingularity = true;
                        }
                    } // end of if (UminDegen)
                    if (umaxDegen)
                    {
                        Curve3D uiso = theSurf.UIsoCurve(uf2);
                        if (OffsetTool.Gabarit(uiso) > tolApex)
                        {
                            Surface basisSurf = offsetBasis;
                            Point3D papex, pfirst, pquart, pmid;
                            papex = basisSurf.Value(uf2, vf1);
                            pfirst = theSurf.Value(uf2, vf1);
                            pquart = theSurf.Value(uf2, 0.75 * vf1 + 0.25 * vf2);
                            pmid = theSurf.Value(uf2, 0.5 * (vf1 + vf2));
                            Vector3D dirApex = (new Vector3D(pfirst, pquart)).Cross(new Vector3D(pfirst, pmid));
                            var lineApex = new LineCurve3D(papex, new Direction3D(dirApex));
                            Vector3D dirGeneratrix = basisSurf.DN(uf2, vf1, 1, 0);
                            var lineGeneratrix = new LineCurve3D(pfirst, new Direction3D(dirGeneratrix));
                            var theExtrema = new ExtremaCurveCurve(lineGeneratrix, lineApex);
                            theExtrema.NearestPoints(out Point3D pint1, out Point3D pint2);
                            double length = pfirst.DistanceTo(pint1);
                            if (offsetOutside)
                            {
                                Surface surf = new TrimmedSurface(theSurf, uf1, uf2, vf1, vf2);
                                global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfStraight(ref surf, length, true, true);
                                theSurf = surf;
                                theSurf.ParameterBounds(out double aU1, out double aU2, out double aV1, out double aV2);
                                maxApex = theSurf.Value(aU2, vf1);
                            }
                            else
                            {
                                Curve3D viso = theSurf.VIsoCurve(vf1);
                                var projector = new ProjectPointOnCurve(pint1, viso);
                                double newLastU = MeetsTheAxis(theSurf, true, uf2, uf1, vf1, vf2, projector.LowerDistanceParameter(), papex, dirApex, CutMargin(face, papex, pfirst), out maxReach);
                                theSurf = new TrimmedSurface(theSurf, uf1, newLastU, vf1, vf2);
                                maxApex = theSurf.Value(newLastU, vf1);
                            }
                            hasSingularity = true;
                        }
                    } // end of if (UmaxDegen)
                    if (vminDegen)
                    {
                        Curve3D viso = theSurf.VIsoCurve(vf1);
                        if (OffsetTool.Gabarit(viso) > tolApex)
                        {
                            Surface basisSurf = offsetBasis;
                            Point3D papex, pfirst, pquart, pmid;
                            papex = basisSurf.Value(uf1, vf1);
                            pfirst = theSurf.Value(uf1, vf1);
                            pquart = theSurf.Value(0.75 * uf1 + 0.25 * uf2, vf1);
                            pmid = theSurf.Value(0.5 * (uf1 + uf2), vf1);
                            Vector3D dirApex = (new Vector3D(pfirst, pquart)).Cross(new Vector3D(pfirst, pmid));
                            var lineApex = new LineCurve3D(papex, new Direction3D(dirApex));
                            Vector3D dirGeneratrix = basisSurf.DN(uf1, vf1, 0, 1);
                            var lineGeneratrix = new LineCurve3D(pfirst, new Direction3D(dirGeneratrix));
                            var theExtrema = new ExtremaCurveCurve(lineGeneratrix, lineApex);
                            theExtrema.NearestPoints(out Point3D pint1, out Point3D pint2);
                            double length = pfirst.DistanceTo(pint1);
                            if (offsetOutside)
                            {
                                Surface surf = new TrimmedSurface(theSurf, uf1, uf2, vf1, vf2);
                                global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfStraight(ref surf, length, false, false);
                                theSurf = surf;
                                theSurf.ParameterBounds(out double aU1, out double aU2, out double aV1, out double aV2);
                                minApex = theSurf.Value(uf1, aV1);
                            }
                            else
                            {
                                Curve3D uiso = theSurf.UIsoCurve(uf1);
                                var projector = new ProjectPointOnCurve(pint1, uiso);
                                double newFirstV = MeetsTheAxis(theSurf, false, vf1, vf2, uf1, uf2, projector.LowerDistanceParameter(), papex, dirApex, CutMargin(face, papex, pfirst), out minReach);
                                theSurf = new TrimmedSurface(theSurf, uf1, uf2, newFirstV, vf2);
                                minApex = theSurf.Value(uf1, newFirstV);
                                // TheSurf = new Geom_RectangularTrimmedSurface(TheSurf, uf1, uf2, vf1+length, vf2);
                                // MinApex = TheSurf->Value( uf1, vf1+length );
                            }
                            hasSingularity = true;
                        }
                    } // end of if (VminDegen)
                    if (vmaxDegen)
                    {
                        Curve3D viso = theSurf.VIsoCurve(vf2);
                        if (OffsetTool.Gabarit(viso) > tolApex)
                        {
                            Surface basisSurf = offsetBasis;
                            Point3D papex, pfirst, pquart, pmid;
                            papex = basisSurf.Value(uf1, vf2);
                            pfirst = theSurf.Value(uf1, vf2);
                            pquart = theSurf.Value(0.75 * uf1 + 0.25 * uf2, vf2);
                            pmid = theSurf.Value(0.5 * (uf1 + uf2), vf2);
                            Vector3D dirApex = (new Vector3D(pfirst, pquart)).Cross(new Vector3D(pfirst, pmid));
                            var lineApex = new LineCurve3D(papex, new Direction3D(dirApex));
                            Vector3D dirGeneratrix = basisSurf.DN(uf1, vf2, 0, 1);
                            var lineGeneratrix = new LineCurve3D(pfirst, new Direction3D(dirGeneratrix));
                            var theExtrema = new ExtremaCurveCurve(lineGeneratrix, lineApex);
                            theExtrema.NearestPoints(out Point3D pint1, out Point3D pint2);
                            double length = pfirst.DistanceTo(pint1);
                            if (offsetOutside)
                            {
                                Surface surf = new TrimmedSurface(theSurf, uf1, uf2, vf1, vf2);
                                global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfStraight(ref surf, length, false, true);
                                theSurf = surf;
                                theSurf.ParameterBounds(out double aU1, out double aU2, out double aV1, out double aV2);
                                maxApex = theSurf.Value(uf1, aV2);
                            }
                            else
                            {
                                Curve3D uiso = theSurf.UIsoCurve(uf1);
                                var projector = new ProjectPointOnCurve(pint1, uiso);
                                double newLastV = MeetsTheAxis(theSurf, false, vf2, vf1, uf1, uf2, projector.LowerDistanceParameter(), papex, dirApex, CutMargin(face, papex, pfirst), out maxReach);
                                theSurf = new TrimmedSurface(theSurf, uf1, uf2, vf1, newLastV);
                                maxApex = theSurf.Value(uf1, newLastV);
                                // TheSurf = new Geom_RectangularTrimmedSurface(TheSurf, uf1, uf2, vf1, vf2-length);
                                // MaxApex = TheSurf->Value( uf1, vf2-length );
                            }
                            hasSingularity = true;
                        }
                    } // end of if (VmaxDegen)
                } // end of else (case of Geom_OffsetSurface)
            } // end of if (!DegEdges.IsEmpty())
        } // end of processing offsets of faces with possible degenerated edges

        // find the PCurves of the edges of <Faces>

        var myBuilder = new BrepBuilder();
        myBuilder.MakeFace(ref _face);
        if (!isTransformed)
        {
            myBuilder.UpdateFace(_face, theSurf, L, Tool.Tolerance(face));
        }
        else
        {
            myBuilder.UpdateFace(_face, theSurf, new Placement(), Tool.Tolerance(face));
        }

        var mapSS = new Dictionary<Shape, Shape>(ShapeHasher.Instance);

        // mise a jour de la map sur les vertex deja crees
        Shape localShapeOriented = face.Oriented(Forward);
        Face curFace = ShapeCasts.Face(localShapeOriented);
        //  TopoDS_Face CurFace = TopoDS::Face(Face.Oriented(TopAbs_FORWARD));

        var vonDegen = new HashSet<Shape>(ShapeHasher.Instance);
        theSurf.ParameterBounds(out double u1, out double u2, out double v1, out double v2);

        var exp = new Explorer(curFace, ShapeKind.Edge);
        for (; exp.More(); exp.Next())
        {
            Edge e = ShapeCasts.Edge(exp.Current());
            Exploration.Vertices(e, out Vertex V1, out Vertex V2);
            if (hasSingularity && Tool.Degenerated(e))
            {
                vonDegen.Add(V1);
            }
            if (created.ContainsKey(e))
            {
                Edge oe = ShapeCasts.Edge(created.GetValue(e));
                Exploration.Vertices(oe, out Vertex ov1, out Vertex ov2);
                if (!mapSS.ContainsKey(V1))
                {
                    mapSS[V1] = ov1;
                }
                if (!mapSS.ContainsKey(V2))
                {
                    mapSS[V2] = ov2;
                }
            }
            if (created.ContainsKey(V1))
            {
                if (!mapSS.ContainsKey(V1))
                {
                    mapSS[V1] = created.GetValue(V1);
                }
            }
            if (created.ContainsKey(V2))
            {
                if (!mapSS.ContainsKey(V2))
                {
                    mapSS[V2] = created.GetValue(V2);
                }
            }
        }

        var expw = new Explorer(curFace, ShapeKind.Wire);
        for (; expw.More(); expw.Next())
        {
            Wire w = ShapeCasts.Wire(expw.Current());
            var expe = new Explorer(w.Oriented(Forward), ShapeKind.Edge);
            Wire ow = new();
            myBuilder.MakeWire(ref ow);
            for (; expe.More(); expe.Next())
            {
                Edge e = ShapeCasts.Edge(expe.Current());
                Exploration.Vertices(e, out Vertex V1, out Vertex V2);
                Point2D p2d1 = new(), p2d2 = new();
                Point3D p1, p2;
                double vstart, vend;
                double f, l;
                Curve2D C2d = Tool.CurveOnSurface(e, curFace, out f, out l)!;
                // Kerf (decision 86401): a seam whose pcurve is a segment, or in a mitred offset any edge, as the line it is: these are carried
                // on past their ends. Round joins stop at an edge between two faces, which stays as it was
                bool carriedOn = joinType == global::Kerf.Geometry.JoinKind.Intersection || Tool.IsClosed(e, curFace);
                if (carriedOn)
                {
                    C2d = Unbounded(C2d, theSurf);
                }
                Edge oe = new();
                if (mapSS.ContainsKey(e) && !vonDegen.Contains(V1) && !vonDegen.Contains(V2))
                { // c`est un edge de couture
                    oe = ShapeCasts.Edge(mapSS.GetValue(e));
                    Shape localShape = e.Reversed();
                    Curve2D? C2d_1 = Tool.CurveOnSurface(ShapeCasts.Edge(localShape), curFace, out f, out l);
                    //	occ::handle<Geom2d_Curve> C2d_1 =
                    //	  BRep_Tool::CurveOnSurface(TopoDS::Edge(E.Reversed()),CurFace,f,l);
                    if (C2d_1 is not null && carriedOn)
                    {
                        C2d_1 = Unbounded(C2d_1, theSurf);
                    }
                    if (e.Orientation == Forward)
                    {
                        UpdateEdge(oe, C2d, C2d_1, _face, Tool.Tolerance(e));
                    }
                    else
                    {
                        UpdateEdge(oe, C2d_1, C2d, _face, Tool.Tolerance(e));
                    }
                    myBuilder.Range(oe, f, l);
                }
                else
                {
                    Shape localShape = e.Oriented(Forward);
                    Edge eforward = ShapeCasts.Edge(localShape);
                    p2d1 = C2d.Value(Tool.Parameter(V1, eforward, curFace));
                    p2d2 = C2d.Value(Tool.Parameter(V2, eforward, curFace));
                    if (vonDegen.Contains(V1))
                    {
                        if (Math.Abs(p2d1.Y - vf1) <= global::Kerf.Engine.Foundation.Precision.Confusion())
                        {
                            p1 = Placed(minApex);
                            vstart = v1;
                        }
                        else
                        {
                            p1 = Placed(maxApex);
                            vstart = v2;
                        }
                    }
                    else
                    {
                        theSurf.D0(p2d1.X, p2d1.Y, out p1);
                        if (!L.IsIdentity && !isTransformed)
                        {
                            p1 = p1.Transformed(L.Transform);
                        }
                        vstart = p2d1.Y;
                    }
                    if (vonDegen.Contains(V2))
                    {
                        if (Math.Abs(p2d2.Y - vf1) <= global::Kerf.Engine.Foundation.Precision.Confusion())
                        {
                            p2 = Placed(minApex);
                            vend = v1;
                        }
                        else
                        {
                            p2 = Placed(maxApex);
                            vend = v2;
                        }
                    }
                    else
                    {
                        theSurf.D0(p2d2.X, p2d2.Y, out p2);
                        if (!L.IsIdentity && !isTransformed)
                        {
                            p2 = p2.Transformed(L.Transform);
                        }
                        vend = p2d2.Y;
                    }
                    // E a-t-il ume image dans la Map des Created ?
                    if (created.ContainsKey(e))
                    {
                        oe = ShapeCasts.Edge(created.GetValue(e));
                    }
                    else if (mapSS.ContainsKey(e))
                    { // seam edge
                        oe = ShapeCasts.Edge(mapSS.GetValue(e));
                    }
                    else
                    {
                        myBuilder.MakeEdge(ref oe);
                        Vertex ov1 = new(), ov2 = new();
                        if (mapSS.ContainsKey(V1))
                        {
                            ov1 = ShapeCasts.Vertex(mapSS.GetValue(V1));
                        }
                        else
                        {
                            myBuilder.MakeVertex(ref ov1);
                            myBuilder.UpdateVertex(ov1, p1, vonDegen.Contains(V1) ? Math.Max(Tool.Tolerance(V1), Reach(p2d1)) : Tool.Tolerance(V1));
                            mapSS[V1] = ov1;
                        }
                        if (mapSS.ContainsKey(V2))
                        {
                            ov2 = ShapeCasts.Vertex(mapSS.GetValue(V2));
                        }
                        else
                        {
                            myBuilder.MakeVertex(ref ov2);
                            myBuilder.UpdateVertex(ov2, p2, vonDegen.Contains(V2) ? Math.Max(Tool.Tolerance(V2), Reach(p2d2)) : Tool.Tolerance(V2));
                            mapSS[V2] = ov2;
                        }
                        myBuilder.Add(oe, ov1.Oriented(V1.Orientation));
                        myBuilder.Add(oe, ov2.Oriented(V2.Orientation));
                        if (Tool.Degenerated(e))
                        {
                            myBuilder.Degenerated(oe, true);
                            // OCCT_DEBUG check of the degenerated edge's ends left out.
                        }
                    }
                    if (vonDegen.Contains(V1) || vonDegen.Contains(V2))
                    {
                        if (vonDegen.Contains(V1))
                        {
                            p2d1 = p2d1.WithY(vstart);
                        }
                        if (vonDegen.Contains(V2))
                        {
                            p2d2 = p2d2.WithY(vend);
                        }
                        C2d = new LineCurve2D(p2d1, new Direction2D(new Vector2D(p2d1, p2d2)));
                        f = 0.0;
                        l = p2d1.DistanceTo(p2d2);
                        if (mapSS.ContainsKey(e)) // seam edge
                        {
                            Curve2D? C2d_1 = Tool.CurveOnSurface(oe, _face, out f, out l);
                            if (e.Orientation == Forward)
                            {
                                UpdateEdge(oe, C2d, C2d_1, _face, Tool.Tolerance(e));
                            }
                            else
                            {
                                UpdateEdge(oe, C2d_1, C2d, _face, Tool.Tolerance(e));
                            }
                        }
                        else
                        {
                            UpdateEdge(oe, C2d, _face, Tool.Tolerance(e));
                        }
                        // myBuilder.Range(OE,f,l);
                        myBuilder.Range(oe, _face, f, l);
                        if (!Tool.Degenerated(e) && theSurf.IsUClosed)
                        {
                            Shape localShapeReversedE = e.Reversed();
                            Curve2D C2d_1 =
                                Tool.CurveOnSurface(ShapeCasts.Edge(localShapeReversedE), curFace, out f, out l)!;
                            p2d1 = C2d_1.Value(Tool.Parameter(V1, e, curFace));
                            p2d2 = C2d_1.Value(Tool.Parameter(V2, e, curFace));
                            if (vonDegen.Contains(V1))
                            {
                                p2d1 = p2d1.WithY(vstart);
                            }
                            if (vonDegen.Contains(V2))
                            {
                                p2d2 = p2d2.WithY(vend);
                            }
                            C2d_1 = new LineCurve2D(p2d1, new Direction2D(new Vector2D(p2d1, p2d2)));
                            if (e.Orientation == Forward)
                            {
                                UpdateEdge(oe, C2d, C2d_1, _face, Tool.Tolerance(e));
                            }
                            else
                            {
                                UpdateEdge(oe, C2d_1, C2d, _face, Tool.Tolerance(e));
                            }
                        }
                        /*
                        if (!BRep_Tool::Degenerated(E))
                          {
                        occ::handle<Geom_Line> theLine = new Geom_Line( P1, gp_Vec(P1, P2) );
                        myBuilder.UpdateEdge( OE, theLine, BRep_Tool::Tolerance(E) );
                          }
                        */
                    }
                    else
                    {
                        UpdateEdge(oe, C2d, _face, Tool.Tolerance(e));
                        myBuilder.Range(oe, f, l);
                        // ComputeCurve3d(OE,C2d,TheSurf,L,BRep_Tool::Tolerance(E));
                    }
                    if (!Tool.Degenerated(oe))
                    {
                        ComputeCurve3d(oe, C2d, theSurf, L, Tool.Tolerance(e));
                    }
                    mapSS[e] = oe;
                }
                myBuilder.Add(ow, oe.Oriented(e.Orientation));
            }
            myBuilder.Add(_face, ow.Oriented(w.Orientation));
        }

        _face.Orient(face.Orientation);

        BrepTools.Update(_face);
    }

    // Kerf (decision 86401): a bounded pcurve that is a line run at unit speed (a segment written as a Bezier or B-spline of degree 1:
    // a loft's seam on its cone or cylinder, a file's), as that line at the same parameters, which goes on for ever; itself otherwise.
    // The offset edge's curve in space is made from its pcurve: from a line's, a line, which the mitred joins carry on past its ends as
    // they need; from a segment's a B-spline as long as the segment, which stopped at the face it no longer meets. Only on a plane,
    // cylinder or cone, whose straight lines go on: a spline's surface ends, and its edges stay as they were
    private static Curve2D Unbounded(Curve2D curve, Surface surface)
    {
        while (surface is TrimmedSurface trim)
        {
            surface = trim.BasisSurface;
        }
        if (surface is not (PlaneSurface or CylindricalSurface or ConicalSurface))
        {
            return curve;
        }
        Curve2D basis = curve is TrimmedCurve2D trimmed ? trimmed.BasisCurve : curve;
        if (basis is LineCurve2D
            || basis is not (BezierCurve2D { ControlPointCount: 2, IsRational: false }
                             or BSplineCurve2D { ControlPointCount: 2, KnotCount: 2, Degree: 1, IsRational: false, IsPeriodic: false }))
        {
            return basis is LineCurve2D ? basis : curve;
        }
        double first = basis.FirstParameter, last = basis.LastParameter;
        Point2D from = basis.Value(first), to = basis.Value(last);
        double length = from.DistanceTo(to);
        if (!(length > global::Kerf.Engine.Foundation.Precision.PConfusion())
            || !(Math.Abs(length - (last - first)) <= Max(global::Kerf.Engine.Foundation.Precision.PConfusion(), 1e-12 * length)))
        {
            return curve;
        }
        Vector2D along = new(from, to);
        return new LineCurve2D(from.Translated(along * (-first / length)), new Direction2D(along));
    }

    // Kerf (decision 2819): how far onto the face's side of the axis the cut at the axis lands, so that rounding never leaves
    // the offset folded over the axis by a hair (OCCT's check of faces crossing found one so at a crater lofted to a point): a
    // tenth of the face's tolerance, and never under a part in 1e12 of the pole's coordinates and the offset, which the
    // rounding of the iso's points grows with. OCCT's check of the cut face for crossing itself still turns on rounding at the
    // cut's corner: review 4 found the crater refused moved, tilted or scaled by 1000 with a hundredth of the confusion
    // tolerance, and no margin from 1e-9 to 1e-5, with OCCT's axis or one read from the face, makes its verdict the same in
    // every placement (round 5); this, with OCCT's axis, builds the crater in the most of them. Where the check refuses, the
    // refusal is loud, never wrong
    private static double CutMargin(in Face face, Point3D apex, Point3D across)
    {
        double tolerance = Math.Max(Tool.Tolerance(face), global::Kerf.Engine.Foundation.Precision.Confusion());
        double size = Math.Max(Math.Max(Math.Abs(apex.X), Math.Abs(apex.Y)), Math.Abs(apex.Z)) + apex.DistanceTo(across);
        return Math.Max(tolerance / 10, 1e-12 * size);
    }

    // Kerf (decision 2819): the parameter across, from the pole at `from` towards `to`, where the offset surface (its pole across
    // the axis through `apex` along `axis` from the face, the face running round it over [roundFrom, roundTo]) meets the axis,
    // OCCT's own `guess` refined; `reach`, how far the offset's iso there reaches from its point there. OCCT cuts the offset
    // where the tangent at the pole meets the axis, projected back on one iso across: right for a cone, whose iso is that
    // tangent, and off the axis for a curved meridian, so the offset's point there wasn't on the axis and the solid came out a
    // little wrong, nothing said (a crater lofted to a point, offset 0.3 mitred: 1913.9778667 for 1913.9787168). Each point of
    // the offset's pole lies across the axis from the face; at each of 64 points round, each iso across's side of the axis is
    // read against its own pole point, and the cut is where the last of them comes over to the face's side, by `margin`
    // (CutMargin): the first change of side found by 256 samples and then halved to the last bit. Where no change is found the
    // guess stands. For a surface of revolution every iso comes over at once; a loft's rings, approximated separately, aren't
    // quite of one, and with one iso read the rest were left folded over the axis by up to 1.7e-7, crossing there by how the
    // crater was placed (review 4). The crater's offsets become exact (round: 1910.9896525 for 1910.9896250)
    private static double MeetsTheAxis(Surface offset, bool inU, double from, double to, double roundFrom, double roundTo, double guess,
                                       Point3D apex, Vector3D axis, double margin, out double reach)
    {
        reach = 0;
        if (!(axis.Magnitude > 0.0))
        {
            return guess;
        }
        Vector3D a = axis.Normalized();
        Point3D At(double h, double w) => inU ? offset.Value(h, w) : offset.Value(w, h);
        Vector3D Across(Point3D p)
        {
            Vector3D r = new(apex, p);
            return r - a * r.Dot(a);
        }
        const int Round = 64;
        var rounds = new List<(double W, Vector3D Side)>(Round + 1);
        for (int k = 0; k <= Round; k++)
        {
            double w = roundFrom + (roundTo - roundFrom) * k / Round;
            Vector3D side = Across(At(from, w)) * -1.0;
            if (side.Magnitude > global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                rounds.Add((w, side.Normalized()));
            }
        }
        if (rounds.Count == 0)
        {
            return guess;
        }
        double Side(double t)
        {
            double least = double.MaxValue;
            foreach (var (w, side) in rounds)
            {
                least = Math.Min(least, Across(At(t, w)).Dot(side));
            }
            return least;
        }
        const int Samples = 256;
        double lo = from, hi = double.NaN;
        for (int k = 1; k <= Samples; k++)
        {
            double t = from + (to - from) * k / Samples;
            if (Side(t) > margin)
            {
                hi = t;
                break;
            }
            lo = t;
        }
        if (double.IsNaN(hi))
        {
            return guess;
        }
        for (int i = 0; i < 200 && lo != hi; i++)
        {
            double mid = (lo + hi) / 2;
            if (mid == lo || mid == hi)
            {
                break;
            }
            if (Side(mid) > margin)
            {
                hi = mid;
            }
            else
            {
                lo = mid;
            }
        }
        Point3D first = At(hi, roundFrom);
        for (int k = 1; k <= 4 * Round; k++)
        {
            reach = Math.Max(reach, first.DistanceTo(At(hi, roundFrom + (roundTo - roundFrom) * k / (4 * Round))));
        }
        return hi;
    }

    /// <summary>
    /// Kerf (decision 2819): which way <paramref name="face"/>'s offset by <paramref name="offset"/> (along its normal, with its
    /// orientation) goes at a point the face comes to (a cone's apex, a surface's pole), which
    /// <see cref="Init(in Face, double, Dictionary{Shape, Shape}, bool, JoinKind)"/> reads as offsetOutside: away from the axis
    /// the face closes about there, or towards it. OCCT's BRepOffset_MakeOffset passes the sign of the shape's offset for every
    /// face, whatever its normal, so a face whose normal points towards its axis at the point (in a reversed shell, a pointed
    /// hole, a crater) was offset the wrong way there. A cone's way, turned for the face's orientation, its nappe and its frame
    /// as Init turns it, is read from its geometry; any other surface's at the point itself, from its derivatives there, and
    /// <see cref="PointWay.Unread"/> where that has no single answer (<see cref="AtPole"/>).
    /// </summary>
    internal static PointWay WayAtItsPoint(in Face face, double offset)
    {
        if (offset == 0.0)
        {
            return PointWay.None;
        }
        double myOffset = face.Orientation == global::Kerf.Topology.Orientation.Reversed ? -offset : offset;
        Surface? s = Tool.Surface(face, out _);
        if (s is TrimmedSurface rt)
        {
            s = rt.BasisSurface;
        }
        switch (s)
        {
            case null or PlaneSurface or CylindricalSurface or SphericalSurface or ToroidalSurface:
                return PointWay.None;
            case ConicalSurface co:
            {
                // As Init turns it
                global::Kerf.Engine.Geometry.ElSLib.Parameters(co.Cone, co.Apex, out _, out double vc);
                BrepTools.UVBounds(face, out _, out _, out double vv1, out double vv2);
                if ((vv2 < vc && co.SemiAngle.Radians > 0) || (vv1 > vc && co.SemiAngle.Radians < 0))
                {
                    myOffset *= -1;
                }
                if (!co.CoordinateSystem.IsRightHanded)
                {
                    myOffset *= -1;
                }
                return myOffset > 0.0 ? PointWay.Away : PointWay.Towards;
            }
            default:
                return AtPoles(face, s, myOffset);
        }
    }

    /// <summary>
    /// <see cref="WayAtItsPoint"/> as true (away from the axis), false (towards it) or null (no point to read it at, or
    /// unread).
    /// </summary>
    internal static bool? AwayFromItsAxis(in Face face, double offset) => WayAtItsPoint(face, offset) switch
    {
        PointWay.Away => true,
        PointWay.Towards => false,
        _ => null,
    };

    // The way at each pole of the face: a degenerate edge whose ends are one point of the surface, as Init takes them. Init takes
    // one way for the whole face, so two poles read different ways are unread
    private static PointWay AtPoles(in Face face, Surface s, double offset)
    {
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        if (!(double.IsFinite(u1) && double.IsFinite(u2) && double.IsFinite(v1) && double.IsFinite(v2)))
        {
            return PointWay.None;
        }
        double tolerance = Math.Max(Tool.Tolerance(face), global::Kerf.Engine.Foundation.Precision.Confusion());
        PointWay way = PointWay.None;
        for (var explo = new Explorer(face, ShapeKind.Edge); explo.More(); explo.Next())
        {
            Edge edge = ShapeCasts.Edge(explo.Current());
            if (!Tool.Degenerated(edge) || Tool.CurveOnSurface(edge, face, out double f, out double l) is not { } c2d)
            {
                continue;
            }
            Point2D p = c2d.Value(f), q = c2d.Value(l);
            if (s.Value(p.X, p.Y).DistanceSquaredTo(s.Value(q.X, q.Y)) >= global::Kerf.Engine.Foundation.Precision.SquareConfusion())
            {
                continue;
            }
            // A degenerate edge at constant u runs round in v
            PointWay pole = Math.Abs(p.X - q.X) <= global::Kerf.Engine.Foundation.Precision.PConfusion()
                ? AtPole(s, inU: true, p.X, u1, u2, v1, v2, offset, tolerance)
                : AtPole(s, inU: false, p.Y, v1, v2, u1, u2, offset, tolerance);
            if (pole is PointWay.Unread or PointWay.NotRound)
            {
                return pole;
            }
            if (pole is PointWay.Away or PointWay.Towards
                && !OffsetWholeAtPole(s, Math.Abs(p.X - q.X) <= global::Kerf.Engine.Foundation.Precision.PConfusion(),
                                      Math.Abs(p.X - q.X) <= global::Kerf.Engine.Foundation.Precision.PConfusion() ? p.X : p.Y,
                                      u1, u2, v1, v2, offset, tolerance))
            {
                return PointWay.Unread;
            }
            if (pole != PointWay.None && way != PointWay.None && pole != way)
            {
                return PointWay.Unread;
            }
            if (pole != PointWay.None)
            {
                way = pole;
            }
        }
        return way;
    }

    // Kerf (decision 2894): whether the offset surface is whole at the pole: its points on the pole and a millionth of the face
    // across from it agree, within a thousandth of the offset (and the face's tolerance). A face whose pole is a hair off its
    // axis (review 5's ogive with its meridian 1e-9 or 1e-8 from the axis, closed by tolerance) has a ring there a nanometre
    // across, and the offset surface's normal on it turns sideways: its offset there was a ring 0.61 across where just inside
    // it is 0.35, and the offset built from it was a valid solid of the wrong size (or, OCCT's, ran for minutes)
    private static bool OffsetWholeAtPole(Surface s, bool inU, double at, double u1, double u2, double v1, double v2,
                                          double offset, double tolerance)
    {
        double first = inU ? u1 : v1, last = inU ? u2 : v2, from = inU ? v1 : u1, to = inU ? v2 : u2;
        double into = Math.Abs(at - first) <= Math.Abs(at - last) ? 1.0 : -1.0;
        double h = 1e-6 * Math.Abs(last - first);
        try
        {
            var os = new global::Kerf.Geometry.OffsetSurface(s, offset);
            for (int i = 0; i < 8; i++)
            {
                double w = from + (i + 0.5) / 8 * (to - from);
                Point3D a = inU ? os.Value(at, w) : os.Value(w, at);
                Point3D b = inU ? os.Value(at + into * h, w) : os.Value(w, at + into * h);
                if (!(a.DistanceTo(b) <= 1e-3 * Math.Abs(offset) + 10 * tolerance))
                {
                    return false;
                }
            }
            return true;
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return false;
        }
    }

    // Points round the pole the reading is taken at
    private const int RoundThePole = 16;

    // How round a pole must be for an offset across it (review 4): the limits of the normals and of the tangents across round it
    // the same angle to its axis, their axial parts equal to a part in 1e7 (RoundAbout). The pole's offset is then a circle to
    // that part of the offset, well under any tolerance the offsets here are built to
    private const double Roundness = 1e-7;

    // The limits at a pole at parameter `at` (of u where inU, else of v), the face running from it into its range the way `into`
    // says and round it over [from, to]: at each of RoundThePole points round it, the unit tangent across (into the face) and the
    // unit limit of the normal, with the pole's point and the axis the face closes about there; false where the normal has no
    // limit or no axis is found.
    //
    // At the pole itself the derivative round it vanishes, growing as the distance h from the pole times the mixed derivative
    // d2P/dudv, so the normal dP/du x dP/dv tends to the direction of the mixed derivative crossed with the derivative across,
    // taken into the face: the limit of the normal at each point round the pole, from the surface's own derivatives there. The
    // axis is along the vector area the limits of the tangents across and of the normals sweep round the pole, which for a
    // surface of revolution is its axis exactly, however its meridian leaves the pole.
    private static bool Limits(Surface s, bool inU, double at, double into, double from, double to,
                               Vector3D[] tangents, Vector3D[] normals, out Point3D apex, out Vector3D axis)
    {
        apex = default;
        axis = default;
        double x = 0, y = 0, z = 0;
        for (int i = 0; i < RoundThePole; i++)
        {
            if (!LimitAt(s, inU, at, into, from + (i + 0.5) / RoundThePole * (to - from), out Point3D p, out tangents[i], out normals[i]))
            {
                return false;
            }
            (x, y, z) = (x + p.X, y + p.Y, z + p.Z);
        }
        apex = new Point3D(x / RoundThePole, y / RoundThePole, z / RoundThePole);

        // The vector area the tangents and normals sweep, closed by the chord where the face is part of a turn
        Vector3D swept = new(0, 0, 0);
        for (int i = 0; i < RoundThePole; i++)
        {
            int j = (i + 1) % RoundThePole;
            swept += tangents[i].Cross(tangents[j]) + normals[i].Cross(normals[j]);
        }
        if (!(swept.Magnitude > 1e-9))
        {
            return false;
        }
        axis = swept.Normalized();
        return true;
    }

    // The pole's point at `w` round it, with the unit tangent across into the face and the unit limit of the normal there; false
    // where the normal has no limit
    private static bool LimitAt(Surface s, bool inU, double at, double into, double w, out Point3D p, out Vector3D tangent, out Vector3D normal)
    {
        var (u, v) = inU ? (at, w) : (w, at);
        s.D2(u, v, out p, out Vector3D du, out Vector3D dv, out _, out _, out Vector3D duv);
        Vector3D off = inU ? du : dv;
        Vector3D limit = (inU ? off.Cross(duv) : duv.Cross(off)) * into;
        double offLength = off.Magnitude, limitLength = limit.Magnitude;
        if (!(offLength > 0.0 && double.IsFinite(offLength)) || !(limitLength > 1e-12 * offLength * duv.Magnitude && double.IsFinite(limitLength)))
        {
            (tangent, normal) = (default, default);
            return false;
        }
        tangent = off * (into / offLength);
        normal = limit / limitLength;
        return true;
    }

    // The way at a pole at parameter `at` (of u where inU, else of v) of the face's range [first, last] across it, the face
    // running round it over [from, to].
    //
    // With the limits round the pole (Limits), the offset at the pole goes away from the axis where the normal's part across the
    // axis has the sign of the tangent's: their product, -(t.a)(n.a) as t and n are square, is positive. Unread, never guessed:
    // - where the normal has no limit there (the mixed derivative along the derivative across, or nought), or no axis is found;
    // - where the tangent across has no part away from the axis (a meridian tangent to its axis at the pole, sine under 1e-4),
    //   along which Init's extension or trim would run parallel to the axis;
    // - where the readings round the pole differ in sign, or are nought;
    // - where a reading further out disagrees: from the pole across the face as far as the offset can reach back across the
    //   axis (twice the offset and twice where a face moving towards its axis meets it), each point's normal across the axis
    //   against its own place across it (r.n, both across the axis) keeps the pole's sign. Init's trim or extension at the pole
    //   follows the face's tangent there, and is wrong where the face turns over within that reach. The points are taken
    //   evenly over the reach and halving the way to the pole until within ten times the confusion tolerance of it (closer,
    //   the face isn't told from its point), or to a part in 1e12 of the face's range.
    // Read, the pole is still refused (NotRound, review 4) unless OCCT's offset across it is right:
    // - its offset must be proved a circle about an axis through it (RoundAbout), which OCCT's round cap (a sphere cut at a
    //   circle through three points of the pole's offset) and its cut at the axis take it to be: an elliptic or oblique cone
    //   made by a loft came out a valid solid of the wrong size;
    // - read away from its axis, the face mustn't bend anywhere across it more tightly than the offset, either way (a radius of
    //   curvature across under |offset|, BendsAcross): bent towards the offset's side, the offset folds back on itself, a
    //   swallowtail OCCT keeps; bent the other way that tightly, a rational meridian with a weight near nought, OCCT's offset
    //   surface there was up to 0.8 off, with tolerances of 0.6 to close it. Read towards its axis, the offset is cut where it
    //   meets the axis and checked for faces crossing (OffsetOperations.Crossing).
    // A pole where the normal hardly turns (a sphere's, a dome's: its offset's pole is a circle within the face's tolerance) is
    // no point the offset turns at: None, as the way there makes no difference.
    private static PointWay AtPole(Surface s, bool inU, double at, double first, double last, double from, double to,
                                   double offset, double tolerance)
    {
        double into = Math.Abs(at - first) <= Math.Abs(at - last) ? 1.0 : -1.0;
        double across = Math.Abs(last - first);
        (double U, double V) Uv(double w, double h) => inU ? (at + into * h, w) : (w, at + into * h);
        double Round(int i) => from + (i + 0.5) / RoundThePole * (to - from);

        var tangents = new Vector3D[RoundThePole];
        var normals = new Vector3D[RoundThePole];
        if (!Limits(s, inU, at, into, from, to, tangents, normals, out Point3D apex, out Vector3D axis))
        {
            return PointWay.Unread;
        }

        double widest = 0, steepest = 1, lowest = double.MaxValue, highest = double.MinValue;
        for (int i = 0; i < RoundThePole; i++)
        {
            double n = normals[i].Dot(axis), t = tangents[i].Dot(axis);
            widest = Math.Max(widest, Math.Sqrt(Math.Max(0.0, 1 - n * n)));
            steepest = Math.Min(steepest, Math.Sqrt(Math.Max(0.0, 1 - t * t)));
            (lowest, highest) = (Math.Min(lowest, n), Math.Max(highest, n));
        }
        if (Math.Abs(offset) * widest <= tolerance)
        {
            return PointWay.None;
        }
        if (steepest < 1e-4)
        {
            return PointWay.Unread;
        }
        int sign = 0;
        for (int i = 0; i < RoundThePole; i++)
        {
            double c = -tangents[i].Dot(axis) * normals[i].Dot(axis);
            if (!(Math.Abs(c) > 1e-12) || (sign != 0 && Math.Sign(c) != sign))
            {
                return PointWay.Unread;
            }
            sign = Math.Sign(c);
        }
        PointWay way = sign * offset > 0 ? PointWay.Away : PointWay.Towards;

        double reach = 2 * Math.Abs(offset) * (1 + widest / steepest);
        double near = 10 * global::Kerf.Engine.Foundation.Precision.Confusion();
        for (int i = 0; i < RoundThePole; i++)
        {
            double w = Round(i);
            // The parameter the reach ends at, doubling out from the pole
            double h = across * 1e-6;
            while (h < across && Place(w, h) is { } r && r.Magnitude <= reach)
            {
                h = Math.Min(across, 2 * h);
            }
            const int Evenly = 64;
            for (int k = 1; k <= Evenly; k++)
            {
                if (!Agrees(w, h * k / Evenly))
                {
                    return PointWay.Unread;
                }
            }
            for (double hh = h / (2 * Evenly); hh > across * 1e-12; hh /= 2)
            {
                if (Place(w, hh) is not { } r || r.Magnitude < near)
                {
                    break;
                }
                if (!Agrees(w, hh))
                {
                    return PointWay.Unread;
                }
            }
        }
        // Away from the axis, whether the face bends more tightly than the offset anywhere across it, the pole included
        bool bent = false;
        for (int i = 0; i < RoundThePole && way == PointWay.Away && !bent; i++)
        {
            bent = BendsAcross(Round(i));
        }
        // The pole's offset, at |offset| along these normals, is a circle about the axis only where they make one angle with it
        bool round = highest - lowest <= Roundness && RoundAbout(s, inU, at, into, from, to, apex, axis);
        return bent || !round ? PointWay.NotRound : way;

        Vector3D? Place(double w, double h)
        {
            var (u, v) = Uv(w, h);
            Vector3D r = new(apex, s.Value(u, v));
            return double.IsFinite(r.Magnitude) ? r : null;
        }

        // Whether the reading at (w, h) has the pole's sign, or is past the reach, or is nought (a rim at the point itself, or a
        // normal too short to read: the points either side decide)
        bool Agrees(double w, double h)
        {
            var (u, v) = Uv(w, h);
            s.D1(u, v, out Point3D p, out Vector3D du, out Vector3D dv);
            Vector3D r = new(apex, p);
            Vector3D normal = du.Cross(dv);
            double length = normal.Magnitude;
            if (r.Magnitude > reach || !(length > 0.0) || !double.IsFinite(length))
            {
                return true;
            }
            Vector3D n = normal / length;
            Vector3D rAcross = r - axis * r.Dot(axis), nAcross = n - axis * n.Dot(axis);
            return rAcross.Dot(nAcross) * sign >= -1e-9 * rAcross.Magnitude;
        }

        // Whether the face's curve across at w, from the pole to the face's far side, bends anywhere more tightly than the offset
        // (a radius of curvature within |offset|), or can't be read for it. It is read at 64 points evenly across and, for a
        // spline (a B-spline or Bezier surface, or a surface of revolution or offset of one whose meridian is one), at more of
        // Chebyshev's points on each knot span of the curve across than the degree of its bend's polynomial there (decision
        // 2896: a spline's curvature changes sharply only across its knots, so a dimple between knots a 640th apart, review 5's,
        // is read on its own spans); and between two neighbouring points where its tangent turns by more than a fiftieth of a
        // radian, at the middle, halving so to a part in 1e13 of the face's range (review 4's rational ogive with its pole's
        // weight 1e-6 has a near-corner at (6, 6), 7.2 from its point, where OCCT's offset came out 1.06e-5 too big). Within a
        // span the points bound the polynomial (|C' x C''|^2 d^2 - |C'|^6, of degree under 6p, rational under 10p), as
        // RoundLimits' bound the limits round the pole: a bend hidden between them would have to be within the polynomial's
        // own swing at them. A surface that isn't a spline across (an analytic one) is smooth there, and read at the 64 points.
        bool BendsAcross(double w)
        {
            const int Evenly = 64;
            var hs = new List<double>();
            for (int k = 0; k <= Evenly; k++)
            {
                hs.Add(across * k / Evenly);
            }
            if (SplineAcross(s, inU) is { } spline)
            {
                double lo = Math.Min(first, last), hi = Math.Max(first, last);
                var breaks = new List<double> { lo };
                breaks.AddRange(spline.Knots.Where(t => t > lo && t < hi).Order());
                breaks.Add(hi);
                int points = (spline.Rational ? 10 * spline.Degree : 6 * spline.Degree) + 3;
                for (int b = 0; b + 1 < breaks.Count; b++)
                {
                    for (int k = 0; k < points; k++)
                    {
                        double t = (breaks[b] + breaks[b + 1]) / 2 + (breaks[b + 1] - breaks[b]) / 2 * Math.Cos(Math.PI * (k + 0.5) / points);
                        hs.Add(Math.Clamp((t - at) * into, 0.0, across));
                    }
                    hs.Add(Math.Clamp((breaks[b] - at) * into, 0.0, across));
                }
            }
            hs.Sort();
            (Vector3D Tangent, bool Bent) previous = Across(w, hs[0]);
            if (previous.Bent)
            {
                return true;
            }
            for (int k = 1; k < hs.Count; k++)
            {
                if (hs[k] <= hs[k - 1])
                {
                    continue;
                }
                var next = Across(w, hs[k]);
                if (next.Bent || Between(w, hs[k - 1], previous.Tangent, hs[k], next.Tangent, 0))
                {
                    return true;
                }
                previous = next;
            }
            return false;
        }

        bool Between(double w, double h0, Vector3D t0, double h1, Vector3D t1, int depth)
        {
            if (Turn(t0, t1) <= 0.02 || h1 - h0 <= across * 1e-13 || depth >= 60)
            {
                return false;
            }
            double hm = (h0 + h1) / 2;
            var (tm, bent) = Across(w, hm);
            return bent || Between(w, h0, t0, hm, tm, depth + 1) || Between(w, hm, tm, h1, t1, depth + 1);
        }

        static double Turn(Vector3D a, Vector3D b) => Math.Atan2(a.Cross(b).Magnitude, a.Dot(b));

        // The unit tangent across at (w, h), and whether the curve across bends there more tightly than the offset: its
        // curvature |C' x C''| / |C'|^3 at least 1 / |offset|; a curve that doesn't move there can't be read, and bends
        (Vector3D Tangent, bool Bent) Across(double w, double h)
        {
            var (u, v) = Uv(w, h);
            s.D2(u, v, out _, out Vector3D du, out Vector3D dv, out Vector3D duu, out Vector3D dvv, out _);
            Vector3D d1 = inU ? du : dv, d2 = inU ? duu : dvv;
            double speed = d1.Magnitude;
            if (!(speed > 0.0) || !double.IsFinite(speed) || !double.IsFinite(d2.Magnitude))
            {
                return (new Vector3D(0, 0, 0), true);
            }
            return (d1 / speed, d1.Cross(d2).Magnitude * Math.Abs(offset) >= speed * speed * speed);
        }
    }

    // Kerf (decision 2896): the knots, degree and rationality of a surface's curve across in u (inU) or v, where it is a spline
    // there: a B-spline or Bezier surface, a surface of revolution whose meridian is one (across in v), or an offset of one
    private static (IReadOnlyList<double> Knots, int Degree, bool Rational)? SplineAcross(Surface s, bool inU)
    {
        switch (s)
        {
            case TrimmedSurface t:
                return SplineAcross(t.BasisSurface, inU);
            case global::Kerf.Geometry.OffsetSurface o:
                return SplineAcross(o.BasisSurface, inU) is { } basis ? (basis.Knots, basis.Degree + 1, basis.Rational) : null;
            case global::Kerf.Geometry.BSplineSurface b:
                return inU ? (b.UKnots, b.UDegree, b.IsURational || b.IsVRational) : (b.VKnots, b.VDegree, b.IsURational || b.IsVRational);
            case global::Kerf.Geometry.BezierSurface z:
                return (new[] { 0.0, 1.0 }, inU ? z.UDegree : z.VDegree, z.IsURational || z.IsVRational);
            case RevolutionSurface r when !inU:
                return SplineCurve(r.BasisCurve);
            default:
                return null;
        }

        static (IReadOnlyList<double>, int, bool)? SplineCurve(Curve3D c) => c switch
        {
            TrimmedCurve3D t => SplineCurve(t.BasisCurve),
            global::Kerf.Geometry.BSplineCurve3D b => (b.Knots, b.Degree, b.IsRational),
            global::Kerf.Geometry.BezierCurve3D z => (new[] { 0.0, 1.0 }, z.Degree, z.IsRational),
            _ => null,
        };
    }

    // Kerf (decision 2819, review 4): whether a pole's offset is proved a circle about an axis through the pole, from the
    // surface's own definition: OCCT caps such a point with a sphere cut at a circle through three points of the pole's offset,
    // and cuts it at the axis or carries it on to it as if it were one. The pole's offset is the pole moved |offset| along the
    // limit of the normal at each point round it, so it is a circle about the axis exactly where those limits all make one
    // angle with the axis (their axial parts equal).
    // - A surface of revolution, round in u (its angle), whose axis passes through the pole: so by its definition. For a whole
    //   turn the test that the axis passes through the pole is vacuous: the pole is the mean of 16 points round it, which lies
    //   on the axis whatever the meridian's end does. That is harmless, as a degenerate edge there means the end is within
    //   tolerance of the axis (review 5: first poles 1e-10 to 1e-8 off the axis read round, as they should).
    // - A B-spline or Bezier surface (a loft of coaxial circles): the limits of the tangent across and of the normal at the pole
    //   are, on each knot span round it, rational in the parameter round, so (n.a)^2 - c^2 |n|^2 for the unnormalised normal is
    //   a polynomial there, of degree under ten times the degree round (four times, not rational). It is read at more of
    //   Chebyshev's points of each span than that degree, so the polynomial's staying within the bound at them bounds it between
    //   them too (by under five times as much). That bounds the polynomial, not the angle: bounding n.a itself also needs |n|
    //   not to fall far below its largest at the points, which rational weights could make it do within a span. Measured
    //   (review 5, the exact circle with weights from 1e-16 to 1e24), the spread between the points was 1.00 to 1.01 times
    //   that at them. The same for the tangents (the face leaves the pole along a cone of revolution about the
    //   axis). Both to a part in 1e7 (Roundness). A loft's rings are circles approximated by polynomials, separately: the
    //   crater's are of degree 14 and round to 1.5e-9 of their radius, and its pole's normals make one angle with its axis to
    //   3e-8. That is round to well under the face's tolerance, not exactly.
    // Anything else (an extrusion or offset surface coming to a point) isn't proved, and is refused; an elliptic or oblique cone
    // made by a loft has limits a part in 10 or so apart, and is refused by them.
    private static bool RoundAbout(Surface s, bool inU, double at, double into, double from, double to, Point3D apex, Vector3D axis)
    {
        switch (s)
        {
            case RevolutionSurface revolution:
            {
                if (inU)
                {
                    return false;
                }
                Axis3D line = revolution.Axis;
                Vector3D d = new(line.Direction);
                Vector3D w = new(line.Origin, apex);
                return (w - d * w.Dot(d)).Magnitude <= global::Kerf.Engine.Foundation.Precision.Confusion()
                       && Math.Abs(Math.Abs(d.Dot(axis)) - 1) <= Roundness;
            }
            case global::Kerf.Geometry.BSplineSurface spline:
                return RoundLimits(s, inU, at, into, from, to, inU ? spline.VKnots : spline.UKnots, inU ? spline.VDegree : spline.UDegree,
                                   spline.IsURational || spline.IsVRational, axis);
            case global::Kerf.Geometry.BezierSurface bezier:
                return RoundLimits(s, inU, at, into, from, to, [0.0, 1.0], inU ? bezier.VDegree : bezier.UDegree,
                                   bezier.IsURational || bezier.IsVRational, axis);
            default:
                return false;
        }
    }

    // RoundAbout for a polynomial or rational surface whose degree round the pole is `degree`, its knots round it `knots`
    private static bool RoundLimits(Surface s, bool inU, double at, double into, double from, double to, IReadOnlyList<double> knots,
                                    int degree, bool rational, Vector3D axis)
    {
        double lo = Math.Min(from, to), hi = Math.Max(from, to);
        var breaks = new List<double> { lo };
        breaks.AddRange(knots.Where(k => k > lo && k < hi).Order());
        breaks.Add(hi);
        int points = (rational ? 10 * degree : 4 * degree) + 3;
        double nFirst = double.NaN, tFirst = double.NaN;
        for (int b = 0; b + 1 < breaks.Count; b++)
        {
            for (int k = 0; k < points; k++)
            {
                double w = (breaks[b] + breaks[b + 1]) / 2 + (breaks[b + 1] - breaks[b]) / 2 * Math.Cos(Math.PI * (k + 0.5) / points);
                if (!LimitAt(s, inU, at, into, w, out _, out Vector3D tangent, out Vector3D normal))
                {
                    return false;
                }
                double n = normal.Dot(axis), t = tangent.Dot(axis);
                if (double.IsNaN(nFirst))
                {
                    (nFirst, tFirst) = (n, t);
                }
                if (!(Math.Abs(n - nFirst) <= Roundness) || !(Math.Abs(t - tFirst) <= Roundness))
                {
                    return false;
                }
            }
        }
        return !double.IsNaN(nFirst);
    }

    //=================================================================================================

    /// <summary>
    /// Builds the pipe of radius <paramref name="offset"/> along <paramref name="path"/> between
    /// <paramref name="edge1"/> and <paramref name="edge2"/>, which get pcurves on it.
    /// </summary>
    public void Init(in Edge path, in Edge edge1, in Edge edge2, double offset,
                     bool polynomial = false, double tol = 1.0e-4, Continuity conti = C1)
    {
        Edge firstEdge = new(), lastEdge = new();
        Init(path, edge1, edge2, offset, firstEdge, lastEdge, polynomial, tol, conti);
    }

    //=================================================================================================

    /// <summary>
    /// Builds the pipe of radius <paramref name="offset"/> along <paramref name="path"/> between
    /// <paramref name="edge1"/> and <paramref name="edge2"/>, closed at its ends by <paramref name="firstEdge"/> and
    /// <paramref name="lastEdge"/> (or new edges when null). The given edges get pcurves on the pipe, in place (in a
    /// working overlay when frozen: see the class remarks).
    /// </summary>
    public void Init(in Edge path, in Edge edge1, in Edge edge2, double offset,
                     in Edge firstEdge, in Edge lastEdge, bool polynomial = false, double tol = 1.0e-4,
                     Continuity conti = C1)
    {
        // Kerf: the edges are written below: in a working overlay (unit 10H5)
        using WorkingOverlay? overlay = WorkingOverlay.BeginUnlessWriting(new Shape());
        InitPipe(path, edge1, edge2, offset, firstEdge, lastEdge, polynomial, tol, conti);
        if (overlay is not null)
        {
            _face = ShapeCasts.Face(overlay.Finish(_face));
        }
    }

    // The body of OCCT's Init(Path, Edge1, Edge2, Offset, FirstEdge, LastEdge, ...), on the edges to write.
    private void InitPipe(in Edge path, in Edge edge1, in Edge edge2, double offset,
                          in Edge firstEdge, in Edge lastEdge, bool polynomial, double tol,
                          Continuity conti)
    {
        bool c1Denerated = false;
        bool c2Denerated = false;
        _status = OffsetStatus.Good;
        _shape = path;

        Placement loc;
        var f = new double[3];
        var l = new double[3];

        Curve3D cp = Tool.Curve(path, out loc, out f[0], out l[0])!;
        cp = new TrimmedCurve3D(cp, f[0], l[0]);
        cp.Transform(loc.Transform);
        var hcp = new CurveAdaptor(cp);

        Curve3D? c1 = Tool.Curve(edge1, out loc, out f[1], out l[1]);

        CurveAdaptorBase hEdge1;
        bool c1is3D = true;
        if (c1 is null)
        {
            c1is3D = false;
            Tool.CurveOnSurface(edge1, out Curve2D? c12d, out Surface? s1, out loc, out f[1], out l[1]);
            s1 = (Surface)s1!.Transformed(loc.Transform);
            c12d = new TrimmedCurve2D(c12d!, f[1], l[1]);
            var hs1 = new SurfaceAdaptor(s1);
            var hc1 = new CurveAdaptor2D(c12d);
            // Kerf: OCCT copies a local Adaptor3d_CurveOnSurface Cons(HC1, HS1)
            hEdge1 = new CurveOnSurface(hc1, hs1);
        }
        else
        {
            c1 = new TrimmedCurve3D(c1, f[1], l[1]);
            c1.Transform(loc.Transform);
            hEdge1 = new CurveAdaptor(c1);
            var ac1 = new CurveAdaptor(c1);
            if (ac1.GetType() == Circle)
            {
                c1Denerated = (ac1.Circle().Radius < global::Kerf.Engine.Foundation.Precision.Confusion());
            }
        }

        Curve3D? c2 = Tool.Curve(edge2, out loc, out f[2], out l[2]);

        CurveAdaptorBase hEdge2;
        bool c2is3D = true;
        if (c2 is null)
        {
            c2is3D = false;
            Tool.CurveOnSurface(edge2, out Curve2D? c12d, out Surface? s1, out loc, out f[2], out l[2]);
            s1 = (Surface)s1!.Transformed(loc.Transform);
            c12d = new TrimmedCurve2D(c12d!, f[2], l[2]);
            var hs1 = new SurfaceAdaptor(s1);
            var hc1 = new CurveAdaptor2D(c12d);
            // Kerf: OCCT copies a local Adaptor3d_CurveOnSurface Cons(HC1, HS1)
            hEdge2 = new CurveOnSurface(hc1, hs1);
        }
        else
        {
            c2 = new TrimmedCurve3D(c2, f[2], l[2]);
            c2.Transform(loc.Transform);
            hEdge2 = new CurveAdaptor(c2);
            var ac2 = new CurveAdaptor(c2);
            if (ac2.GetType() == Circle)
            {
                c2Denerated = (ac2.Circle().Radius < global::Kerf.Engine.Foundation.Precision.Confusion());
            }
        }

        // Calcul du tuyau
        var pipe = new SurfacePipe(hcp, hEdge1, hEdge2, Math.Abs(offset));
        pipe.Perform(tol, polynomial, conti);
        if (!pipe.IsDone)
        {
            throw new ConstructionErrorException("GeomFill_Pipe : Cannot make a surface");
        }
        double errorPipe = pipe.ErrorOnSurf();

        Surface s = pipe.InternalSurface()!;
        bool exchUV = pipe.ExchangeUV();
        s.ParameterBounds(out double f1, out double l1, out double f2, out double l2);

        // Perform the face
        double pathTol = Tool.Tolerance(path);
        double theTol;
        var myBuilder = new BrepBuilder();
        myBuilder.MakeFace(ref _face);
        var id = new Placement();
        myBuilder.UpdateFace(_face, s, id, pathTol);

        // update de Edge1. (Rem : has already a 3d curve)
        double u, u1, u2;
        Curve2D pc;
        if (exchUV)
        {
            pc = new LineCurve2D(new Point2D(0, f2), new Direction2D(Direction2D.D.X));
            u1 = f1;
            u2 = l1;
            if (!c1is3D)
            {
                c1 = s.VIsoCurve(f2);
            }
        }
        else
        {
            pc = new LineCurve2D(new Point2D(f1, 0), new Direction2D(Direction2D.D.Y));
            u1 = f2;
            u2 = l2;
            if (!c1is3D)
            {
                c1 = s.UIsoCurve(f1);
            }
        }

        Curve3D? dummy = null;
        if (!c1is3D)
        {
            UpdateEdge(edge1, c1, id, Tool.Tolerance(edge1));
        }
        else if (c1Denerated)
        {
            UpdateEdge(edge1, dummy, id, Tool.Tolerance(edge1));
            myBuilder.Degenerated(edge1, true);
        }

        theTol = Max(pathTol, Tool.Tolerance(edge1) + errorPipe);
        UpdateEdge(edge1, pc, _face, theTol);

        // mise a same range de la nouvelle pcurve.
        if (!c1is3D && !c1Denerated)
        {
            myBuilder.SameRange(edge1, false);
            myBuilder.Range(edge1, u1, u2, true);
        }
        myBuilder.Range(edge1, _face, u1, u2);
        BrepLibrary.SameRange(edge1);

        // mise a sameparameter pour les KPart
        if (errorPipe == 0)
        {
            theTol = Max(theTol, tol);
            myBuilder.SameParameter(edge1, false);
            BrepLibrary.SameParameter(edge1, theTol);
        }

        // Update de edge2. (Rem : has already a 3d curve)
        if (exchUV)
        {
            pc = new LineCurve2D(new Point2D(0, l2), new Direction2D(Direction2D.D.X));
            u1 = f1;
            u2 = l1;
            if (!c2is3D)
            {
                c2 = s.VIsoCurve(l2);
            }
        }
        else
        {
            pc = new LineCurve2D(new Point2D(l1, 0), new Direction2D(Direction2D.D.Y));
            u1 = f2;
            u2 = l2;
            if (!c2is3D)
            {
                c2 = s.UIsoCurve(l1);
            }
        }

        if (!c2is3D)
        {
            UpdateEdge(edge2, c2, id, Tool.Tolerance(edge2));
        }
        else if (c2Denerated)
        {
            UpdateEdge(edge2, dummy, id, Tool.Tolerance(edge2));
            myBuilder.Degenerated(edge2, true);
        }

        theTol = Max(pathTol, Tool.Tolerance(edge2) + errorPipe);
        UpdateEdge(edge2, pc, _face, theTol);

        // mise a same range de la nouvelle pcurve.
        myBuilder.SameRange(edge2, false);
        if (!c2is3D && !c2Denerated)
        {
            myBuilder.Range(edge2, u1, u2, true);
        }
        myBuilder.Range(edge2, _face, u1, u2);
        BrepLibrary.SameRange(edge2);

        // mise a sameparameter pour les KPart
        if (errorPipe == 0)
        {
            theTol = Max(theTol, tol);
            myBuilder.SameParameter(edge2, false);
            BrepLibrary.SameParameter(edge2, theTol);
        }

        Edge edge3 = new(), edge4 = new();
        // eval edge3
        Exploration.Vertices(path, out Vertex v1f, out Vertex v1l);
        bool isClosed = (v1f.IsSame(v1l));

        Exploration.Vertices(edge1, out v1f, out v1l);
        Exploration.Vertices(edge2, out Vertex v2f, out Vertex v2l);

        bool startDegenerated = (v1f.IsSame(v2f));
        bool endDegenerated = (v1l.IsSame(v2l));

        bool e3rev = false;
        bool e4rev = false;

        Vertex vVf, vVl;
        if (firstEdge.IsDefault)
        {
            myBuilder.MakeEdge(ref edge3);
            myBuilder.Add(edge3, v1f.Oriented(Forward));
            myBuilder.Add(edge3, v2f.Oriented(global::Kerf.Topology.Orientation.Reversed));
        }
        else
        {
            Shape localEdge = firstEdge.Oriented(Forward);
            edge3 = ShapeCasts.Edge(localEdge);
            //    Edge3 = TopoDS::Edge(FirstEdge.Oriented(TopAbs_FORWARD));
            Exploration.Vertices(edge3, out vVf, out vVl);
            // OCCT_DEBUG warning on unshared vertices left out.
            if (!vVf.IsSame(v1f) && !vVf.IsSame(v2f))
            {
                // On fait vraisemblablement des conneries !!
                // On cree un autre edge, on appelle le Sewing apres.
                myBuilder.MakeEdge(ref edge3);
                myBuilder.Add(edge3, v1f.Oriented(Forward));
                myBuilder.Add(edge3, v2f.Oriented(global::Kerf.Topology.Orientation.Reversed));
            }
            else if (!vVf.IsSame(v1f))
            {
                edge3.Reverse();
                e3rev = true;
            }
        }

        if (isClosed)
        {
            edge4 = edge3;
        }

        double tolApp = global::Kerf.Engine.Foundation.Precision.Approximation();

        LineCurve2D L1, L2;
        if (isClosed)
        {
            if (exchUV)
            {
                // rem : si ExchUv, il faut  reverser le Wire.
                // donc l'edge Forward dans la face sera E4 : d'ou L1 et L2
                L2 = new LineCurve2D(new Point2D(f1, 0), new Direction2D(Direction2D.D.Y));
                L1 = new LineCurve2D(new Point2D(l1, 0), new Direction2D(Direction2D.D.Y));
                u1 = f2;
                u2 = l2;
            }
            else
            {
                L1 = new LineCurve2D(new Point2D(0, f2), new Direction2D(Direction2D.D.X));
                L2 = new LineCurve2D(new Point2D(0, l2), new Direction2D(Direction2D.D.X));
                u1 = f1;
                u2 = l1;
            }
            if (e3rev)
            {
                L1.Reverse();
                L2.Reverse();
                u = -u1;
                u1 = -u2;
                u2 = u;
            }
            UpdateEdge(edge3, L1, L2, _face, pathTol);
            myBuilder.Range(edge3, _face, u1, u2);
            if (startDegenerated)
            {
                myBuilder.Degenerated(edge3, true);
            }
            else if (firstEdge.IsDefault)
            { // then the 3d curve has not been yet computed
                ComputeCurve3d(edge3, L1, s, id, tolApp);
            }
        }
        else
        {
            if (lastEdge.IsDefault)
            {
                myBuilder.MakeEdge(ref edge4);
                myBuilder.Add(edge4, v1l.Oriented(Forward));
                myBuilder.Add(edge4, v2l.Oriented(global::Kerf.Topology.Orientation.Reversed));
            }
            else
            {
                Shape localEdge = lastEdge.Oriented(Forward);
                edge4 = ShapeCasts.Edge(localEdge);
                //      Edge4 = TopoDS::Edge(LastEdge.Oriented(TopAbs_FORWARD));
                Exploration.Vertices(edge4, out vVf, out vVl);
                // OCCT_DEBUG warning on unshared vertices left out.
                if (!vVf.IsSame(v1l) && !vVf.IsSame(v2l))
                {
                    // On fait vraisemblablement des conneries !!
                    // On cree un autre edge, on appelle le Sewing apres.
                        myBuilder.MakeEdge(ref edge4);
                    myBuilder.Add(edge4, v1l.Oriented(Forward));
                    myBuilder.Add(edge4, v2l.Oriented(global::Kerf.Topology.Orientation.Reversed));
                }
                else if (!vVf.IsSame(v1l))
                {
                    edge4.Reverse();
                    e4rev = true;
                }
            }

            if (exchUV)
            {
                L1 = new LineCurve2D(new Point2D(f1, 0), new Direction2D(Direction2D.D.Y));
                u1 = f2;
                u2 = l2;
            }
            else
            {
                L1 = new LineCurve2D(new Point2D(0, f2), new Direction2D(Direction2D.D.X));
                u1 = f1;
                u2 = l1;
            }
            if (e3rev)
            {
                L1.Reverse();
                u = -u1;
                u1 = -u2;
                u2 = u;
            }
            UpdateEdge(edge3, L1, _face, pathTol);
            myBuilder.Range(edge3, _face, u1, u2);
            if (startDegenerated)
            {
                myBuilder.Degenerated(edge3, true);
            }
            else if (firstEdge.IsDefault)
            { // then the 3d curve has not been yet computed
                ComputeCurve3d(edge3, L1, s, id, tolApp);
            }

            if (exchUV)
            {
                L2 = new LineCurve2D(new Point2D(l1, 0), new Direction2D(Direction2D.D.Y));
                u1 = f2;
                u2 = l2;
            }
            else
            {
                L2 = new LineCurve2D(new Point2D(0, l2), new Direction2D(Direction2D.D.X));
                u1 = f1;
                u2 = l1;
            }
            if (e4rev)
            {
                L2.Reverse();
                u = -u1;
                u1 = -u2;
                u2 = u;
            }
            UpdateEdge(edge4, L2, _face, pathTol);
            myBuilder.Range(edge4, _face, u1, u2);
            if (endDegenerated)
            {
                myBuilder.Degenerated(edge4, true);
            }
            else if (lastEdge.IsDefault)
            { // then the 3d curve has not been yet computed
                ComputeCurve3d(edge4, L2, s, id, tolApp);
            }
        }

        // SameParameter ??
        if (!firstEdge.IsDefault && !startDegenerated)
        {
            BrepLibrary.BuildCurve3d(edge3, pathTol);
            myBuilder.SameRange(edge3, false);
            myBuilder.SameParameter(edge3, false);
            BrepLibrary.SameParameter(edge3, tol);
        }
        if (!lastEdge.IsDefault && !endDegenerated)
        {
            BrepLibrary.BuildCurve3d(edge4, pathTol);
            myBuilder.SameRange(edge4, false);
            myBuilder.SameParameter(edge4, false);
            BrepLibrary.SameParameter(edge4, tol);
        }

        Wire w = new();
        myBuilder.MakeWire(ref w);

        myBuilder.Add(w, edge1.Oriented(global::Kerf.Topology.Orientation.Reversed));
        myBuilder.Add(w, edge2.Oriented(Forward));
        myBuilder.Add(w, edge4.Reversed());
        myBuilder.Add(w, edge3);

        if (exchUV)
        {
            w.Reverse();
        }

        myBuilder.Add(_face, w);
        if (exchUV)
        {
            _face.Reverse();
        }

        BrepTools.Update(_face);

        if (edge1.Orientation == global::Kerf.Topology.Orientation.Reversed)
        {
            _face.Reverse();
        }
    }

    //=================================================================================================

    /// <summary>
    /// Builds the sphere of radius <paramref name="offset"/> centred on <paramref name="vertex"/>, bounded by the
    /// edges <paramref name="lEdge"/>, which get pcurves on it, in place (in a working overlay when frozen: see the
    /// class remarks). <paramref name="tol"/> and <paramref name="conti"/> are used only if
    /// <paramref name="polynomial"/> (for the approximation).
    /// </summary>
    public void Init(in Vertex vertex, NCollection_List<Shape> lEdge, double offset,
                     bool polynomial = false, double tol = 1.0e-4, Continuity conti = C1)
    {
        // Kerf: the edges are written below: in a working overlay (unit 10H5)
        using WorkingOverlay? overlay = WorkingOverlay.BeginUnlessWriting(new Shape());
        InitSphere(vertex, lEdge, offset, polynomial, tol, conti);
        if (overlay is not null)
        {
            _face = ShapeCasts.Face(overlay.Finish(_face));
        }
    }

    // The body of OCCT's Init(Vertex, LEdge, Offset, Polynomial, TolApp, Conti), on the edges to write.
    private void InitSphere(in Vertex vertex, NCollection_List<Shape> lEdge, double offset,
                            bool polynomial, double tolApp, Continuity conti)
    {
        _status = OffsetStatus.Good;
        _shape = vertex;

        // evaluate the Ax3 of the Sphere
        // find 3 different vertices in LEdge
        var it = new NCollection_List<Shape>.Iterator();

        // OCCT_DEBUG naming of the shapes (Affich) left out.

        Point3D origin = Tool.Pnt(vertex);

        //// Find the axis of the sphere to exclude
        //// degenerated and seam edges from the face under construction
        var mw = new LibraryMakeWire();
        mw.Add(lEdge);
        Wire theWire = mw.InternalWire();

        var fixer = new ShapeFixer(theWire);
        fixer.Perform();
        theWire = ShapeCasts.Wire(fixer.InternalShape());

        var globalProps = new Properties();
        MassPropertiesBuilder.LinearProperties(theWire, globalProps);
        Point3D baryCenter = globalProps.CentreOfMass();
        var xdir = new Vector3D(baryCenter, origin);

        Point3D farestCorner = GetFarestCorner(theWire);
        Plane3D thePlane = new MakePln(origin, baryCenter, farestCorner).Value();
        Direction3D vdir = thePlane.Axis.Direction;

        var axis = new CoordinateSystem(origin, vdir, new Direction3D(xdir));

        Surface s = new SphericalSurface(axis, Math.Abs(offset));

        double f, l, tol = Tool.Tolerance(vertex);

        Placement loc = new();
        var myBuilder = new BrepBuilder();
        myBuilder.MakeFace(ref _face);
        Surface ss = s;

        // En polynomial, calcul de la surface par F(u,v).
        // Pas de changement de parametre, donc ProjLib sur la Sphere
        // reste OK.
        if (polynomial)
        {
            var approx = new ApproxSurface(s, tolApp, conti, conti, 10, 10, 10, 1);
            // Kerf (decision 2797): only within its tolerance, measured; the sphere itself otherwise, which is exact
            if (approx.IsWithin)
            {
                ss = approx.Surface()!;
            }
        }

        myBuilder.UpdateFace(_face, ss, loc, tol);

        Wire w = new();
        myBuilder.MakeWire(ref w);

        for (it.Initialize(lEdge); it.More(); it.Next())
        {
            Edge e = ShapeCasts.Edge(it.Value());

            Curve3D? c = Tool.Curve(e, out loc, out f, out l);
            if (c is null)
            {
                BrepLibrary.BuildCurve3d(e, Tool.Tolerance(e));
                c = Tool.Curve(e, out loc, out f, out l);
            }
            c = new TrimmedCurve3D(c!, f, l);
            c.Transform(loc.Transform);

            Curve2D pCurve = global::Kerf.Engine.Geometry.Projection.GeomProjLib.Curve2d(c, s)!;
            // check if the first point of PCurve in is the canonical boundaries
            // of the sphere. Else move it.
            // the transformation is : U` = U + PI + 2 k  PI
            //                         V` = +/- PI + 2 k` PI
            Point2D p2d = pCurve.Value(f);
            bool isToAdjust = false;
            if (p2d.Y < -M_PI / 2.0)
            {
                isToAdjust = true;
                pCurve.Mirror(new Axis2D(new Point2D(0.0, -M_PI / 2.0), Constants.DX2d()));
            }
            else if (p2d.Y > M_PI / 2.0)
            {
                isToAdjust = true;
                pCurve.Mirror(new Axis2D(new Point2D(0.0, M_PI / 2.0), Constants.DX2d()));
            }
            if (isToAdjust)
            {
                // set the u firstpoint in [0,2*pi]
                var tr = new Vector2D(M_PI, 0.0);
                if (p2d.X > M_PI)
                {
                    tr = tr.Reversed();
                }
                pCurve.Translate(tr);
            }

            UpdateEdge(e, pCurve, _face, tol);
            myBuilder.Range(e, _face, f, l);
            myBuilder.Add(w, e);
        }
        if (offset < 0.0)
        {
            myBuilder.Add(_face, w.Oriented(global::Kerf.Topology.Orientation.Reversed));
            _face.Reverse();
        }
        else
        {
            myBuilder.Add(_face, w);
        }

        BrepTools.Update(_face);
    }

    //=================================================================================================

    /// <summary>Builds the pipe of radius |<paramref name="offset"/>| around the free boundary
    /// <paramref name="edge"/> (used only by the rolling ball).</summary>
    public void Init(in Edge edge, double offset)
    {
        _shape = edge;
        double myOffset = Math.Abs(offset);

        Curve3D cp = Tool.Curve(edge, out Placement loc, out double f, out double l)!;
        cp = new TrimmedCurve3D(cp, f, l);
        cp.Transform(loc.Transform);

        var pipe = new SurfacePipe(cp, myOffset);
        pipe.Perform();
        if (!pipe.IsDone)
        {
            throw new ConstructionErrorException("GeomFill_Pipe : Cannot make a surface");
        }

        var mf = new LibraryMakeFace(pipe.InternalSurface()!, global::Kerf.Engine.Foundation.Precision.Confusion());
        _face = mf.InternalFace();

        if (offset < 0.0)
        {
            _face.Reverse();
        }
    }

    //=================================================================================================

    /// <summary>The shape the offset was built from.</summary>
    public Shape InitialShape() => _shape;

    //=================================================================================================

    /// <summary>The offset face (frozen).</summary>
    public Face Face()
    {
        _face.TShape()?.FreezeGraph();
        return _face;
    }

    /// <summary><see cref="Face"/> without freezing, for ported code.</summary>
    internal Face InternalFace() => _face;

    //=================================================================================================

    /// <summary>
    /// The shape generated from a sub-shape of the initial shape (frozen): for a face, the offset of one of its edges;
    /// for a path edge, the end edge of the pipe at one of its vertices.
    /// </summary>
    public Shape Generated(in Shape shape)
    {
        Shape aShape = InternalGenerated(shape);
        aShape.TShape()?.FreezeGraph();
        return aShape;
    }

    /// <summary><see cref="Generated"/> without freezing, for ported code.</summary>
    internal Shape InternalGenerated(in Shape shape)
    {
        Shape aShape = new();

        switch (_shape.Type)
        {
            case global::Kerf.Topology.ShapeKind.Face:
            {
                var exp = new Explorer(_shape.Oriented(Forward), ShapeKind.Edge);
                var expo = new Explorer(_face.Oriented(Forward), ShapeKind.Edge);
                for (; exp.More() && expo.More(); exp.Next(), expo.Next())
                {
                    if (shape.IsSame(exp.Current()))
                    {
                        if (_shape.Orientation == global::Kerf.Topology.Orientation.Reversed)
                        {
                            aShape = expo.Current().Reversed();
                        }
                        else
                        {
                            aShape = expo.Current();
                        }
                        break;
                    }
                }
            }
            break;

            case ShapeKind.Edge:
                // have generate a pipe.
            {
                Exploration.Vertices(ShapeCasts.Edge(_shape), out Vertex v1, out Vertex v2);

                var expf = new Explorer(_face.Oriented(Forward), ShapeKind.Wire);
                var expo = new Explorer(expf.Current().Oriented(Forward), ShapeKind.Edge);
                expo.Next();
                expo.Next();

                if (v2.IsSame(shape))
                {
                    if (expf.Current().Orientation == global::Kerf.Topology.Orientation.Reversed)
                    {
                        aShape = expo.Current().Reversed();
                    }
                    else
                    {
                        aShape = expo.Current();
                    }
                }
                else
                {
                    expo.Next();
                    if (expf.Current().Orientation == global::Kerf.Topology.Orientation.Reversed)
                    {
                        aShape = expo.Current().Reversed();
                    }
                    else
                    {
                        aShape = expo.Current();
                    }
                }
                if (_face.Orientation == global::Kerf.Topology.Orientation.Reversed)
                {
                    aShape.Reverse();
                }
            }
            break;
            default:
                break;
        }

        return aShape;
    }

    //=================================================================================================

    /// <summary>Whether the face is moved, not left where it is (an offset of 0).</summary>
    public bool Moves { get; private set; }

    /// <summary>The status of the offset surface.</summary>
    public OffsetStatus Status() => _status;
}
