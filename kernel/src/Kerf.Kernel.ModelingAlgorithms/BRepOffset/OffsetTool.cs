// Port of: src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Tool.hxx
// Port of: src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset_Tool.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1995-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans;
using Kerf.Engine.Booleans.Algo;
using Kerf.Engine.Booleans.Data;
using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Extrema;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Engine.Geometry.Projection;
using Kerf.Engine.Healing.Custom;
using Kerf.Engine.Intersection.Surfaces;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Intersection.TwoD;
using Kerf.Engine.Measurement;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Geometry.CurveKind;
using static Kerf.Geometry.Continuity;
using static Kerf.Geometry.SurfaceKind;
using static Kerf.Topology.Orientation;
using static Kerf.Topology.Containment;

namespace Kerf.Engine.Offsets;

/// <summary>The offset algorithms' topological and geometric tools.</summary>
/// <remarks>
/// <para>
/// Tools of the offset algorithms, which, as in OCCT, write into the shapes they are given: the section tools
/// (<see cref="Inter3D"/>, <see cref="TryProject"/>, <see cref="PipeInter"/>, <see cref="InterOrExtent"/>,
/// <see cref="Inter2d"/>) build 3D curves and pcurves on the faces' and edges' own edges, raise their vertices' and
/// edges' tolerances, and (<see cref="Inter2d"/>, through BRep_Builder.UpdateVertex) record the new vertices'
/// parameters on the edges; <see cref="EnLargeFace"/> with <c>UpDatePCurve</c> moves the pcurves of the face's edges
/// onto the enlarged surface and gives the face that surface; <see cref="ExtentFace"/> puts the face's edges' pcurves
/// on the enlarged face, sets their ranges, and projects their vertices on the new edges;
/// <see cref="CorrectOrientation"/> reverses edges in the descendants' lists of the AsDes it is given. The shapes written are the offset's own working shapes (the faces and edges the offset
/// builds, and the offset's own copy of the caller's shape, unit 7E): they must be unfrozen; a frozen one throws at
/// the first write. The shapes handed out are not frozen.
/// </para>
/// <para>
/// Geometry stored in shapes is frozen, so where OCCT changes it in place the port changes a copy: the 2D curves
/// <c>PutInBounds</c> translates, and the offset surface whose basis <c>EnlargeGeometry</c> replaces (OCCT changes the
/// face's own surface there).
/// </para>
/// </remarks>
internal static class OffsetTool
{
    // The constant defines the maximal value to enlarge surfaces.
    // It is limited to 1.e+7. This limitation is justified by the
    // floating point format. As we can have only 15
    // valuable decimal numbers, then during intersection of surfaces with
    // bounds of 1.e+8 the possible inaccuracy might appear already in seventh
    // decimal place which will be more than Precision::Confusion value -
    // 1.e-7, default tolerance value for the section curves.
    // By decreasing the max enlarge value to 1.e+7 the inaccuracy will be
    // shifted to eighth decimal place, i.e. the inaccuracy will be
    // decreased to values less than 1.e-7.
    private const double TheInfini = 1.0e+7;

    // OCCT_DEBUG: AffichExtent (debug output) is left out.

    //=================================================================================================

    /// <summary>
    /// <paramref name="v1"/> is the first vertex and <paramref name="v2"/> the last vertex of <paramref name="e"/>,
    /// taking account of the edge's orientation.
    /// </summary>
    public static void EdgeVertices(in Edge e, out Vertex v1, out Vertex v2)
    {
        if (e.Orientation == Reversed)
        {
            Exploration.Vertices(e, out v2, out v1);
        }
        else
        {
            Exploration.Vertices(e, out v1, out v2);
        }
    }

    //=================================================================================================

    private static void FindPeriod(in Face f, ref double umin, ref double umax, ref double vmin, ref double vmax)
    {
        Box2d b = new();
        Explorer exp = new();
        for (exp.Init(f, ShapeKind.Edge); exp.More(); exp.Next())
        {
            Edge e = ShapeCasts.Edge(exp.Current());

            Curve2D? c = Tool.CurveOnSurface(e, f, out double pf, out double pl);
            if (c is null)
            {
                return;
            }
            CurveAdaptor2D pc = new(c, pf, pl);
            double i, nbp = 20;
            if (pc.GetType() == Line)
            {
                nbp = 2;
            }
            double step = (pl - pf) / nbp;
            pc.D0(pf, out Point2D p);
            b.Add(p);
            for (i = 2; i < nbp; i++)
            {
                pf += step;
                pc.D0(pf, out p);
                b.Add(p);
            }
            pc.D0(pl, out p);
            b.Add(p);
            b.Get(out umin, out vmin, out umax, out vmax);
        }
    }

    //=======================================================================
    // function : PutInBounds
    // purpose  : Recadre la courbe 2d dans les bounds de la face
    //=======================================================================

    private static void PutInBounds(in Face F, in Edge e, ref Curve2D c2d)
    {
        // OCCT leaves these uninitialized (FindPeriod may not write them): the port starts them at 0.
        double umin = 0.0, umax = 0.0, vmin = 0.0, vmax = 0.0;
        Tool.Range(e, out double f, out double l);

        // Recup S avec la location pour eviter la copie.
        Surface s = Tool.Surface(F, out Placement L)!;

        if (s.GetType() == typeof(TrimmedSurface))
        {
            s = ((TrimmedSurface)s).BasisSurface;
        }
        //---------------
        // Recadre en U.
        //---------------
        if (!s.IsUPeriodic && !s.IsVPeriodic)
        {
            return;
        }

        FindPeriod(F, ref umin, ref umax, ref vmin, ref vmax);

        if (s.IsUPeriodic)
        {
            double period = s.UPeriod;
            double eps = period * 1.0e-6;
            Point2D pf = c2d.Value(f);
            Point2D pl = c2d.Value(l);
            Point2D pm = c2d.Value(0.34 * f + 0.66 * l);
            double minC = Min(pf.X, pl.X);
            minC = Min(minC, pm.X);
            double maxC = Max(pf.X, pl.X);
            maxC = Max(maxC, pm.X);
            double du = 0.0;
            if (minC < umin - eps)
            {
                du = ((int)((umin - minC) / period) + 1) * period;
            }
            if (minC > umax + eps)
            {
                du = -((int)((minC - umax) / period) + 1) * period;
            }
            if (du != 0)
            {
                Vector2D t1 = new(du, 0.0);
                OwnCurve(ref c2d);
                c2d.Translate(t1);
                minC += du;
                maxC += du;
            }
            // Ajuste au mieux la courbe dans le domaine.
            if (maxC > umax + 100 * eps)
            {
                double d1 = maxC - umax;
                double d2 = umin - minC + period;
                if (d2 < d1)
                {
                    du = -period;
                }
                if (du != 0.0)
                {
                    Vector2D t2 = new(du, 0.0);
                    OwnCurve(ref c2d);
                    c2d.Translate(t2);
                }
            }
        }
        //------------------
        // Recadre en V.
        //------------------
        if (s.IsVPeriodic)
        {
            double period = s.VPeriod;
            double eps = period * 1.0e-6;
            Point2D pf = c2d.Value(f);
            Point2D pl = c2d.Value(l);
            Point2D pm = c2d.Value(0.34 * f + 0.66 * l);
            double minC = Min(pf.Y, pl.Y);
            minC = Min(minC, pm.Y);
            double maxC = Max(pf.Y, pl.Y);
            maxC = Max(maxC, pm.Y);
            double dv = 0.0;
            if (minC < vmin - eps)
            {
                dv = ((int)((vmin - minC) / period) + 1) * period;
            }
            if (minC > vmax + eps)
            {
                dv = -((int)((minC - vmax) / period) + 1) * period;
            }
            if (dv != 0)
            {
                Vector2D t1 = new(0.0, dv);
                OwnCurve(ref c2d);
                c2d.Translate(t1);
                minC += dv;
                maxC += dv;
            }
            // Ajuste au mieux la courbe dans le domaine.
            if (maxC > vmax + 100 * eps)
            {
                double d1 = maxC - vmax;
                double d2 = vmin - minC + period;
                if (d2 < d1)
                {
                    dv = -period;
                }
                if (dv != 0.0)
                {
                    Vector2D t2 = new(0.0, dv);
                    OwnCurve(ref c2d);
                    c2d.Translate(t2);
                }
            }
        }
    }

    // Kerf: OCCT translates the 2D curve it is given in place; it may be frozen (an intersector's result, or a
    // pcurve of a shape), so the port translates a copy, which the caller receives as OCCT's caller receives its own.
    private static void OwnCurve(ref Curve2D c2d)
    {
        if (c2d.IsFrozen)
        {
            c2d = (Curve2D)c2d.Copy();
        }
    }

    //=================================================================================================

    /// <summary>The largest side of the curve's bounding box.</summary>
    public static double Gabarit(Curve3D aCurve)
    {
        CurveAdaptor gc = new(aCurve);
        Box box = new();
        Add3dCurve.Add(gc, global::Kerf.Engine.Foundation.Precision.Confusion(), ref box);
        double dist;
        box.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);
        dist = Max((xmax - xmin), (ymax - ymin));
        dist = Max(dist, (zmax - zmin));
        return dist;
    }

    //=================================================================================================

    private static void BuildPCurves(in Edge e, in Face F)
    {
        Curve2D? c2d = Tool.CurveOnSurface(e, F, out double ff, out double ll);
        if (c2d is not null)
        {
            return;
        }

        // double Tolerance = std::max(Precision::Confusion(),BRep_Tool::Tolerance(E));
        double tolerance = global::Kerf.Engine.Foundation.Precision.Confusion();

        FaceSurfaceAdaptor AS = new(F, false);
        EdgeCurveAdaptor ac = new(e);

        // Try to find pcurve on a bound of BSpline or Bezier surface
        Surface theSurf = Tool.Surface(F)!;
        Type typS = theSurf.GetType();
        if (typS == typeof(global::Kerf.Geometry.OffsetSurface))
        {
            typS = ((global::Kerf.Geometry.OffsetSurface)theSurf).BasisSurface.GetType();
        }
        if (typS == typeof(global::Kerf.Geometry.BezierSurface) || typS == typeof(global::Kerf.Geometry.BSplineSurface))
        {
            Point3D fpoint = ac.Value(ac.FirstParameter());
            Point3D lpoint = ac.Value(ac.LastParameter());
            Face theFace = new LibraryMakeFace(theSurf, global::Kerf.Engine.Foundation.Precision.Confusion()).InternalFace();
            double u1 = 0.0, u2 = 0.0, tolProj = 1.0e-4; // 1.e-5;
            Edge theEdge = new();
            Explorer explo = new();
            explo.Init(theFace, ShapeKind.Edge);
            for (; explo.More(); explo.Next())
            {
                Edge edge = ShapeCasts.Edge(explo.Current());
                EdgeCurveAdaptor curve = new(edge);
                CurvePointExtrema fextr = new(fpoint, curve);
                if (!fextr.IsDone || fextr.ExtCount < 1)
                {
                    continue;
                }
                double dist2, dist2min = RealLast();
                int i;
                for (i = 1; i <= fextr.ExtCount; i++)
                {
                    dist2 = fextr.SquareDistance(i);
                    if (dist2 < dist2min)
                    {
                        dist2min = dist2;
                        u1 = fextr.Point(i).Parameter();
                    }
                }
                if (dist2min > tolProj * tolProj)
                {
                    continue;
                }
                CurvePointExtrema lextr = new(lpoint, curve);
                if (!lextr.IsDone || lextr.ExtCount < 1)
                {
                    continue;
                }
                dist2min = RealLast();
                for (i = 1; i <= lextr.ExtCount; i++)
                {
                    dist2 = lextr.SquareDistance(i);
                    if (dist2 < dist2min)
                    {
                        dist2min = dist2;
                        u2 = lextr.Point(i).Parameter();
                    }
                }
                if (dist2min <= tolProj * tolProj)
                {
                    theEdge = edge;
                    break;
                }
            } // for (; Explo.More(); Explo.Current())

            if (!theEdge.IsDefault)
            {
                // Construction of pcurve
                if (u2 < u1)
                {
                    double temp = u1;
                    u1 = u2;
                    u2 = temp;
                }
                c2d = Tool.CurveOnSurface(theEdge, theFace, out double f, out double l);
                c2d = new TrimmedCurve2D(c2d!, u1, u2);

                if (theSurf.IsUPeriodic || theSurf.IsVPeriodic)
                {
                    PutInBounds(F, e, ref c2d);
                }

                BrepBuilder b = new();
                b.UpdateEdge(e, c2d, F, Tool.Tolerance(e));
                BrepLibrary.SameRange(e);

                return;
            }
        } // if (typS == ...

        FaceSurfaceAdaptor hs = (FaceSurfaceAdaptor)AS.ShallowCopy();
        EdgeCurveAdaptor hc = (EdgeCurveAdaptor)ac.ShallowCopy();

        ProjectedCurve proj = new(hs, hc, tolerance);

        switch (proj.GetType())
        {
            case Line:
                c2d = new LineCurve2D(proj.Line());
                break;

            case Circle:
                c2d = new CircleCurve2D(proj.Circle());
                break;

            case Ellipse:
                c2d = new EllipseCurve2D(proj.Ellipse());
                break;

            case Parabola:
                c2d = new ParabolaCurve2D(proj.Parabola());
                break;

            case Hyperbola:
                c2d = new HyperbolaCurve2D(proj.Hyperbola());
                break;

            case BezierCurve:
                c2d = proj.Bezier();
                break;

            case BSplineCurve:
                c2d = proj.BSpline();
                break;
            default:
                break;
        }

        if (AS.IsUPeriodic || AS.IsVPeriodic)
        {
            // OCCT: C2d may still be null here (another type of projection), and PutInBounds dereferences it.
            PutInBounds(F, e, ref c2d!);
        }
        if (c2d is not null)
        {
            BrepBuilder b = new();
            b.UpdateEdge(e, c2d, F, Tool.Tolerance(e));
        }
        else
        {
            throw new ConstructionErrorException("BRepOffset_Tool::BuildPCurves");
        }
    }

    //=================================================================================================

    /// <summary>
    /// <paramref name="e"/> is a section between <paramref name="f1"/> and <paramref name="f2"/>: computes
    /// <paramref name="o1"/>, the orientation of E in F1 influenced by F2, and <paramref name="o2"/> likewise.
    /// </summary>
    public static void OrientSection(in Edge e, in Face f1, in Face f2,
                                     out Orientation o1, out Orientation o2)
    {
        double f, l;

        Surface s1 = Tool.Surface(f1)!;
        Surface s2 = Tool.Surface(f2)!;
        Curve2D c1 = Tool.CurveOnSurface(e, f1, out f, out l)!;
        Curve2D c2 = Tool.CurveOnSurface(e, f2, out f, out l)!;
        Curve3D c = Tool.Curve(e, out Placement L, out f, out l)!;

        EdgeCurveAdaptor bAcurve = new(e);

        AbscissaPoint ap = new(bAcurve, AbscissaPoint.Length(bAcurve) / 2.0, f);
        double parOnC;

        if (ap.IsDone)
        {
            parOnC = ap.Parameter();
        }
        else
        {
            parOnC = AlgoTools2D.IntermediatePoint(f, l);
        }

        Vector3D t1 = c.DN(parOnC, 1).Transformed(L.Transform);
        if (t1.MagnitudeSquared > Constants.Resolution())
        {
            t1 = t1.Normalized();
        }

        Point2D p = c1.Value(parOnC);

        s1.D1(p.X, p.Y, out Point3D p3, out Vector3D d1U, out Vector3D d1V);
        Vector3D dn1 = d1U.Cross(d1V);
        if (f1.Orientation == Reversed)
        {
            dn1 = dn1.Reversed();
        }

        p = c2.Value(parOnC);
        s2.D1(p.X, p.Y, out p3, out d1U, out d1V);
        Vector3D dn2 = d1U.Cross(d1V);
        if (f2.Orientation == Reversed)
        {
            dn2 = dn2.Reversed();
        }

        Vector3D proVec = dn2.Cross(t1);
        double prod = dn1.Dot(proVec);
        if (prod < 0.0)
        {
            o1 = Forward;
        }
        else
        {
            o1 = Reversed;
        }
        proVec = dn1.Cross(t1);
        prod = dn2.Dot(proVec);
        if (prod < 0.0)
        {
            o2 = Forward;
        }
        else
        {
            o2 = Reversed;
        }
        if (f1.Orientation == Reversed)
        {
            o1 = global::Kerf.Engine.Topology.TopAbs.Reverse(o1);
        }
        if (f2.Orientation == Reversed)
        {
            o2 = global::Kerf.Engine.Topology.TopAbs.Reverse(o2);
        }
    }

    //=================================================================================================

    /// <summary>
    /// Looks for the common vertices and edges of the faces <paramref name="f1"/> and <paramref name="f2"/>:
    /// <paramref name="le"/> receives the common edges, <paramref name="lv"/> the common vertices. True if any
    /// was found.
    /// </summary>
    public static bool FindCommonShapes(in Face f1, in Face f2, NCollection_List<Shape> le,
                                        NCollection_List<Shape> lv)
    {
        bool bFoundEdges = FindCommonShapes(f1, f2, ShapeKind.Edge, le);
        bool bFoundVerts = FindCommonShapes(f1, f2, ShapeKind.Vertex, lv);
        return bFoundEdges || bFoundVerts;
    }

    //=================================================================================================

    /// <summary>
    /// Looks for the common sub-shapes of type <paramref name="type"/> of <paramref name="s1"/> and
    /// <paramref name="s2"/>, which <paramref name="lsc"/> receives. True if any was found.
    /// </summary>
    public static bool FindCommonShapes(in Shape s1, in Shape s2, ShapeKind type,
                                        NCollection_List<Shape> lsc)
    {
        lsc.Clear();
        //
        HashSet<Shape> ms = new(ShapeHasher.Instance);
        Explorer exp = new(s1, type);
        for (; exp.More(); exp.Next())
        {
            ms.Add(exp.Current());
        }
        //
        if (ms.Count == 0)
        {
            return false;
        }
        //
        HashSet<Shape> mFence = new(ShapeHasher.Instance);
        exp.Init(s2, type);
        for (; exp.More(); exp.Next())
        {
            Shape aS2 = exp.Current();
            if (ms.Contains(aS2))
            {
                if (mFence.Add(aS2))
                {
                    lsc.Append(aS2);
                }
            }
        }
        //
        return !lsc.IsEmpty();
    }

    //=================================================================================================

    private static bool ToSmall(Curve3D c)
    {
        double tol = 10 * global::Kerf.Engine.Foundation.Precision.Confusion();
        double m = (c.FirstParameter * 0.668 + c.LastParameter * 0.332);
        Point3D p1 = c.Value(c.FirstParameter);
        Point3D p2 = c.Value(c.LastParameter);
        Point3D p3 = c.Value(m);
        if (p1.DistanceTo(p2) > tol)
        {
            return false;
        }
        if (p2.DistanceTo(p3) > tol)
        {
            return false;
        }
        return true;
    }

    //=================================================================================================

    private static bool IsOnSurface(Curve3D c, Surface s, double tolConf, out double tolReached)
    {
        double f = c.FirstParameter;
        double l = c.LastParameter;
        int n = 5;
        double du = (f - l) / (n - 1); // OCCT: (f - l), so the points sampled run from f away from l
        tolReached = 0.0;

        Point3D p;
        double u, v;

        SurfaceAdaptor AS = new(s);

        switch (AS.GetType())
        {
            case Plane:
            {
                CoordinateSystem ax = AS.Plane().CoordinateSystem;
                for (int i = 0; i < n; i++)
                {
                    p = c.Value(f + i * du);
                    global::Kerf.Engine.Geometry.ElSLib.PlaneParameters(ax, p, out u, out v);
                    tolReached = p.DistanceTo(global::Kerf.Engine.Geometry.ElSLib.PlaneValue(u, v, ax));
                    if (tolReached > tolConf)
                    {
                        return false;
                    }
                }
                break;
            }
            case SurfaceKind.Cylinder:
            {
                CoordinateSystem ax = AS.Cylinder().CoordinateSystem;
                double rad = AS.Cylinder().Radius;
                for (int i = 0; i < n; i++)
                {
                    p = c.Value(f + i * du);
                    global::Kerf.Engine.Geometry.ElSLib.CylinderParameters(ax, rad, p, out u, out v);
                    tolReached = p.DistanceTo(global::Kerf.Engine.Geometry.ElSLib.CylinderValue(u, v, ax, rad));
                    if (tolReached > tolConf)
                    {
                        return false;
                    }
                }
                break;
            }
            case SurfaceKind.Cone:
            {
                CoordinateSystem ax = AS.Cone().CoordinateSystem;
                double rad = AS.Cone().ReferenceRadius;
                double alp = AS.Cone().SemiAngle.Radians;
                for (int i = 0; i < n; i++)
                {
                    p = c.Value(f + i * du);
                    global::Kerf.Engine.Geometry.ElSLib.ConeParameters(ax, rad, alp, p, out u, out v);
                    tolReached = p.DistanceTo(global::Kerf.Engine.Geometry.ElSLib.ConeValue(u, v, ax, rad, alp));
                    if (tolReached > tolConf)
                    {
                        return false;
                    }
                }
                break;
            }
            case SurfaceKind.Sphere:
            {
                CoordinateSystem ax = AS.Sphere().CoordinateSystem;
                double rad = AS.Sphere().Radius;
                for (int i = 0; i < n; i++)
                {
                    p = c.Value(f + i * du);
                    global::Kerf.Engine.Geometry.ElSLib.SphereParameters(ax, rad, p, out u, out v);
                    tolReached = p.DistanceTo(global::Kerf.Engine.Geometry.ElSLib.SphereValue(u, v, ax, rad));
                    if (tolReached > tolConf)
                    {
                        return false;
                    }
                }
                break;
            }
            case SurfaceKind.Torus:
            {
                CoordinateSystem ax = AS.Torus().CoordinateSystem;
                double r1 = AS.Torus().MajorRadius;
                double r2 = AS.Torus().MinorRadius;
                for (int i = 0; i < n; i++)
                {
                    p = c.Value(f + i * du);
                    global::Kerf.Engine.Geometry.ElSLib.TorusParameters(ax, r1, r2, p, out u, out v);
                    tolReached = p.DistanceTo(global::Kerf.Engine.Geometry.ElSLib.TorusValue(u, v, ax, r1, r2));
                    if (tolReached > tolConf)
                    {
                        return false;
                    }
                }
                break;
            }

            default:
            {
                return false;
            }
        }

        return true;
    }

    //=================================================================================================

    /// <summary>
    /// The sections of the surfaces of <paramref name="f1"/> and <paramref name="f2"/> as new edges with pcurves on
    /// both faces: <paramref name="l1"/> receives them oriented on F1, <paramref name="l2"/> on F2.
    /// </summary>
    public static void PipeInter(in Face f1, in Face f2, NCollection_List<Shape> l1,
                                 NCollection_List<Shape> l2, Containment side)
    {
        Curve3D ci;
        l1.Clear();
        l2.Clear();
        BrepBuilder b = new();
        Surface s1 = Tool.Surface(f1)!;
        Surface s2 = Tool.Surface(f2)!;

        IntSS inter = new(s1, s2, global::Kerf.Engine.Foundation.Precision.Confusion(), true, true, true);

        if (inter.IsDone)
        {
            for (int i = 1; i <= inter.LineCount; i++)
            {
                ci = inter.Line(i);
                if (ToSmall(ci))
                {
                    continue;
                }
                Edge e = new LibraryMakeEdge(ci).InternalEdge();
                if (inter.HasLineOnS1(i))
                {
                    Curve2D c2 = inter.LineOnS1(i)!;
                    PutInBounds(f1, e, ref c2);
                    b.UpdateEdge(e, c2, f1, Tool.Tolerance(e));
                }
                else
                {
                    BuildPCurves(e, f1);
                }
                if (inter.HasLineOnS2(i))
                {
                    Curve2D c2 = inter.LineOnS2(i)!;
                    PutInBounds(f2, e, ref c2);
                    b.UpdateEdge(e, c2, f2, Tool.Tolerance(e));
                }
                else
                {
                    BuildPCurves(e, f2);
                }
                OrientSection(e, f1, f2, out Orientation o1, out Orientation o2);
                if (side == Out)
                {
                    o1 = global::Kerf.Engine.Topology.TopAbs.Reverse(o1);
                    o2 = global::Kerf.Engine.Topology.TopAbs.Reverse(o2);
                }
                l1.Append(e.Oriented(o1));
                l2.Append(e.Oriented(o2));
            }
        }
    }

    //=======================================================================
    // function : IsAutonomVertex
    // purpose  : Checks whether a vertex is "autonom" or not
    //=======================================================================

    private static bool IsAutonomVertex(in Shape vertex, DS pds, in Face face1,
                                        in Face face2)
    {
        int nV = pds.Index(vertex);
        Span<int> nF = stackalloc int[2];
        nF[0] = pds.Index(face1);
        nF[1] = pds.Index(face2);

        for (int i = 0; i < 2; i++)
        {
            FaceInfo faceInfo = pds.FaceInfo(nF[i]);
            NCollection_IntMap indMap = faceInfo.VerticesOn();
            if (indMap.Contains(nV))
            {
                return false;
            }
        }

        return true;
    }

    //=======================================================================
    // function : IsAutonomVertex
    // purpose  : Checks whether a vertex is "autonom" or not
    //=======================================================================

    private static bool IsAutonomVertex(in Shape aVertex, DS pDS)
    {
        int index;
        int nbVVs, nbEEs, nbEFs, aInt;
        //
        index = pDS.Index(aVertex);
        if (index == -1)
        {
            int i, i1, i2;
            i1 = pDS.SourceShapeCount;
            i2 = pDS.ShapeCount;
            for (i = i1; i < i2; ++i)
            {
                Shape sx = pDS.Shape(i);
                if (sx.IsSame(aVertex))
                {
                    index = i;
                    break;
                }
            }
        }
        //
        if (!pDS.IsNewShape(index))
        {
            return false;
        }
        // check if vertex with index "index" is not created in VV or EE or EF interference
        // VV
        List<InterfVV> vVs = pDS.InterfVV();
        nbVVs = vVs.Count;
        for (aInt = 0; aInt < nbVVs; aInt++)
        {
            InterfVV vv = vVs[aInt];
            if (vv.HasIndexNew())
            {
                if (vv.IndexNew() == index)
                {
                    return false;
                }
            }
        }
        // EE
        List<InterfEE> eEs = pDS.InterfEE();
        nbEEs = eEs.Count;
        for (aInt = 0; aInt < nbEEs; aInt++)
        {
            InterfEE ee = eEs[aInt];
            CommonPrt cp = ee.CommonPart();
            if (cp.Type() == ShapeKind.Vertex)
            {
                if (ee.IndexNew() == index)
                {
                    return false;
                }
            }
        }
        // EF
        List<InterfEF> eFs = pDS.InterfEF();
        nbEFs = eFs.Count;
        for (aInt = 0; aInt < nbEFs; aInt++)
        {
            InterfEF ef = eFs[aInt];
            CommonPrt cp = ef.CommonPart();
            if (cp.Type() == ShapeKind.Vertex)
            {
                if (ef.IndexNew() == index)
                {
                    return false;
                }
            }
        }
        return true;
    }

    //=======================================================================
    // function : AreConnex
    // purpose  : define if two shapes are connex by a vertex (vertices)
    //=======================================================================

    private static bool AreConnex(in Wire w1, in Wire w2)
    {
        Exploration.Vertices(w1, out Vertex v11, out Vertex v12);
        Exploration.Vertices(w2, out Vertex v21, out Vertex v22);

        return v11.IsSame(v21) || v11.IsSame(v22) || v12.IsSame(v21) || v12.IsSame(v22);
    }

    //=======================================================================
    // function : AreClosed
    // purpose  : define if two edges are connex by two vertices
    //=======================================================================

    private static bool AreClosed(in Edge e1, in Edge e2)
    {
        Exploration.Vertices(e1, out Vertex v11, out Vertex v12);
        Exploration.Vertices(e2, out Vertex v21, out Vertex v22);

        return (v11.IsSame(v21) && v12.IsSame(v22)) || (v11.IsSame(v22) && v12.IsSame(v21));
    }

    //=================================================================================================

    private static bool BSplineEdges(in Edge e1, in Edge e2, int par1, int par2, ref double angle)
    {
        double param1, param2;

        Curve3D c1 = Tool.Curve(e1, out double first1, out double last1)!;
        if (c1.GetType() == typeof(TrimmedCurve3D))
        {
            c1 = ((TrimmedCurve3D)c1).BasisCurve;
        }

        Curve3D c2 = Tool.Curve(e2, out double first2, out double last2)!;
        if (c2.GetType() == typeof(TrimmedCurve3D))
        {
            c2 = ((TrimmedCurve3D)c2).BasisCurve;
        }

        if (c1.GetType() != typeof(BSplineCurve3D) || c2.GetType() != typeof(BSplineCurve3D))
        {
            return false;
        }

        param1 = (par1 == 0) ? first1 : last1;
        param2 = (par2 == 0) ? first2 : last2;

        c1.D1(param1, out Point3D pnt1, out Vector3D der1);
        c2.D1(param2, out Point3D pnt2, out Vector3D der2);

        if (der1.Magnitude <= Constants.Resolution() || der2.Magnitude <= Constants.Resolution())
        {
            angle = M_PI / 2.0;
        }
        else
        {
            angle = der1.AngleRadiansTo(der2);
        }

        return true;
    }

    //=================================================================================================

    private static double AngleWireEdge(in Wire aWire, in Edge anEdge)
    {
        Vertex cv;
        Exploration.Vertices(aWire, out Vertex v11, out Vertex v12);
        Exploration.Vertices(anEdge, out Vertex v21, out Vertex v22);
        cv = (v11.IsSame(v21) || v11.IsSame(v22)) ? v11 : v12;
        Edge firstEdge = new();
        Iterator itw = new(aWire);
        for (; itw.More(); itw.Next())
        {
            firstEdge = ShapeCasts.Edge(itw.Value());
            Exploration.Vertices(firstEdge, out Vertex v1, out Vertex v2);
            if (v1.IsSame(cv) || v2.IsSame(cv))
            {
                v11 = v1;
                v12 = v2;
                break;
            }
        }
        // OCCT leaves Angle uninitialized, and BSplineEdges doesn't set it unless both edges are B-splines: the port
        // starts it at 0.
        double angle = 0.0;
        if (v11.IsSame(cv) && v21.IsSame(cv))
        {
            BSplineEdges(firstEdge, anEdge, 0, 0, ref angle);
            angle = M_PI - angle;
        }
        else if (v11.IsSame(cv) && v22.IsSame(cv))
        {
            BSplineEdges(firstEdge, anEdge, 0, 1, ref angle);
        }
        else if (v12.IsSame(cv) && v21.IsSame(cv))
        {
            BSplineEdges(firstEdge, anEdge, 1, 0, ref angle);
        }
        else
        {
            BSplineEdges(firstEdge, anEdge, 1, 1, ref angle);
            angle = M_PI - angle;
        }
        return angle;
    }

    //=================================================================================================

    private static void ReconstructPCurves(in Edge anEdge)
    {
        Curve3D c3d = Tool.Curve(anEdge, out double f, out double l)!;

        NCollection_List<CurveRepresentation>.Iterator itcr = new(((BrepTEdge)anEdge.TShape()!).ChangeCurves());
        for (; itcr.More(); itcr.Next())
        {
            CurveRepresentation curveRep = itcr.Value();
            if (curveRep.IsCurveOnSurface())
            {
                Surface theSurf = curveRep.Surface()!;
                Placement theLoc = curveRep.Location();
                theLoc = anEdge.Placement * theLoc;
                theSurf = (Surface)theSurf.Transformed(theLoc.Transform);
                Curve2D? projPCurve = global::Kerf.Engine.Geometry.Projection.GeomProjLib.Curve2d(c3d, f, l, theSurf);
                if (projPCurve is not null)
                {
                    curveRep.PCurve(projPCurve);
                }
            }
        }
    }

    //=================================================================================================

    private static Curve2D ConcatPCurves(in Edge e1, in Edge e2, in Face f, bool after,
                                              out double newFirst, out double newLast)
    {
        double tol = 1.0e-7;
        Continuity continuity = C1;
        int maxDeg = 14;
        int maxSeg = 16;

        Curve2D pCurve1, pCurve2, newPCurve;

        pCurve1 = Tool.CurveOnSurface(e1, f, out double first1, out double last1)!;
        if (pCurve1.GetType() == typeof(TrimmedCurve2D))
        {
            pCurve1 = ((TrimmedCurve2D)pCurve1).BasisCurve;
        }

        pCurve2 = Tool.CurveOnSurface(e2, f, out double first2, out double last2)!;
        if (pCurve2.GetType() == typeof(TrimmedCurve2D))
        {
            pCurve2 = ((TrimmedCurve2D)pCurve2).BasisCurve;
        }

        if (pCurve1 == pCurve2)
        {
            newPCurve = pCurve1;
            newFirst = Min(first1, first2);
            newLast = Max(last1, last2);
        }
        else if (pCurve1.GetType() == pCurve2.GetType()
                 && (pCurve1.GetType() == typeof(LineCurve2D) || pCurve1 is ConicCurve2D))
        {
            newPCurve = pCurve1;
            Point2D p1, p2;
            p1 = pCurve2.Value(first2);
            p2 = pCurve2.Value(last2);
            if (pCurve1.GetType() == typeof(LineCurve2D))
            {
                LineCurve2D lin1 = (LineCurve2D)pCurve1;
                Line2D theLin = lin1.Line;
                first2 = global::Kerf.Engine.Geometry.ElCLib.Parameter(theLin, p1);
                last2 = global::Kerf.Engine.Geometry.ElCLib.Parameter(theLin, p2);
            }
            else if (pCurve1.GetType() == typeof(CircleCurve2D))
            {
                CircleCurve2D circ1 = (CircleCurve2D)pCurve1;
                Circle2D theCirc = circ1.Circle;
                first2 = global::Kerf.Engine.Geometry.ElCLib.Parameter(theCirc, p1);
                last2 = global::Kerf.Engine.Geometry.ElCLib.Parameter(theCirc, p2);
            }
            else if (pCurve1.GetType() == typeof(EllipseCurve2D))
            {
                EllipseCurve2D ell1 = (EllipseCurve2D)pCurve1;
                Ellipse2D theElips = ell1.Ellipse;
                first2 = global::Kerf.Engine.Geometry.ElCLib.Parameter(theElips, p1);
                last2 = global::Kerf.Engine.Geometry.ElCLib.Parameter(theElips, p2);
            }
            else if (pCurve1.GetType() == typeof(ParabolaCurve2D))
            {
                ParabolaCurve2D parab1 = (ParabolaCurve2D)pCurve1;
                Parabola2D theParab = parab1.Parabola;
                first2 = global::Kerf.Engine.Geometry.ElCLib.Parameter(theParab, p1);
                last2 = global::Kerf.Engine.Geometry.ElCLib.Parameter(theParab, p2);
            }
            else if (pCurve1.GetType() == typeof(HyperbolaCurve2D))
            {
                HyperbolaCurve2D hypr1 = (HyperbolaCurve2D)pCurve1;
                Hyperbola2D theHypr = hypr1.Hyperbola;
                first2 = global::Kerf.Engine.Geometry.ElCLib.Parameter(theHypr, p1);
                last2 = global::Kerf.Engine.Geometry.ElCLib.Parameter(theHypr, p2);
            }
            newFirst = Min(first1, first2);
            newLast = Max(last1, last2);
        }
        else
        {
            TrimmedCurve2D tc1 = new(pCurve1, first1, last1);
            TrimmedCurve2D tc2 = new(pCurve2, first2, last2);
            CompCurveToBSplineCurve2D concat2d = new(tc1);
            concat2d.Add(tc2, global::Kerf.Engine.Foundation.Precision.Confusion(), after);
            newPCurve = concat2d.BSplineCurve()!;
            if (newPCurve.Continuity < C1)
            {
                ApproxCurve2D approx2d = new(newPCurve, tol, continuity, maxSeg, maxDeg);
                // Kerf (decision 2793): the smoother curve only where it is within its tolerance; otherwise the joined
                // curve is exact, kept as OCCT keeps it when there's no approximation at all
                if (approx2d.IsWithin)
                {
                    newPCurve = approx2d.Curve()!;
                }
            }
            newFirst = newPCurve.FirstParameter;
            newLast = newPCurve.LastParameter;
        }

        return newPCurve;
    }

    //=================================================================================================

    private static Edge Glue(in Edge e1, in Edge e2, in Vertex vfirst, in Vertex vlast,
                                    bool after, in Face f1, bool addPCurve1, in Face f2, bool addPCurve2,
                                    double glueTol)
    {
        Edge newEdge = new();

        double tol = 1.0e-7;
        Continuity continuity = global::Kerf.Geometry.Continuity.C1;
        int maxDeg = 14;
        int maxSeg = 16;

        Curve3D c1, c2, newCurve;
        Curve2D newPCurve;
        double fparam = 0.0, lparam = 0.0;
        bool isCanonic = false;

        c1 = Tool.Curve(e1, out double first1, out double last1)!;
        if (c1.GetType() == typeof(TrimmedCurve3D))
        {
            c1 = ((TrimmedCurve3D)c1).BasisCurve;
        }

        c2 = Tool.Curve(e2, out double first2, out double last2)!;
        if (c2.GetType() == typeof(TrimmedCurve3D))
        {
            c2 = ((TrimmedCurve3D)c2).BasisCurve;
        }

        if (c1 == c2)
        {
            newCurve = c1;
            fparam = Min(first1, first2);
            lparam = Max(last1, last2);
        }
        else if (c1.GetType() == c2.GetType() && (c1.GetType() == typeof(LineCurve3D) || c1 is ConicCurve3D))
        {
            isCanonic = true;
            newCurve = c1;
        }
        else
        {
            TrimmedCurve3D tc1 = new(c1, first1, last1);
            TrimmedCurve3D tc2 = new(c2, first2, last2);
            CompCurveToBSplineCurve concat = new(tc1);
            if (!concat.Add(tc2, glueTol, after))
            {
                return newEdge;
            }
            newCurve = concat.BSplineCurve()!;
            if (newCurve.Continuity < global::Kerf.Geometry.Continuity.C1)
            {
                ApproxCurve approx3d = new(newCurve, tol, continuity, maxSeg, maxDeg);
                // Kerf (decision 2793): the smoother curve only where it is within its tolerance; otherwise the joined
                // curve is exact, kept as OCCT keeps it when there's no approximation at all
                if (approx3d.IsWithin)
                {
                    newCurve = approx3d.Curve()!;
                }
            }
            fparam = newCurve.FirstParameter;
            lparam = newCurve.LastParameter;
        }

        BrepBuilder bb = new();

        if (isCanonic)
        {
            newEdge = new LibraryMakeEdge(newCurve, vfirst, vlast).InternalEdge();
        }
        else
        {
            newEdge = new LibraryMakeEdge(newCurve, vfirst, vlast, fparam, lparam).InternalEdge();
        }

        double newFirst, newLast;
        if (addPCurve1)
        {
            newPCurve = ConcatPCurves(e1, e2, f1, after, out newFirst, out newLast);
            bb.UpdateEdge(newEdge, newPCurve, f1, 0.0);
            bb.Range(newEdge, f1, newFirst, newLast);
        }
        if (addPCurve2)
        {
            newPCurve = ConcatPCurves(e1, e2, f2, after, out newFirst, out newLast);
            bb.UpdateEdge(newEdge, newPCurve, f2, 0.0);
            bb.Range(newEdge, f2, newFirst, newLast);
        }

        return newEdge;
    }

    //=================================================================================================

    // Whether the faces meet in several places apart, of which the nearest the edge is kept
    private static bool CheckIntersFF(DS pDS, in Edge refEdge, IndexedSet<Shape> trueEdges, Face cap)
    {
        List<InterfFF> fFs = pDS.InterfFF();
        int nb = fFs.Count;
        int i, j, nbe = 0;

        Compound edges = new();
        BrepBuilder bb = new();
        bb.MakeCompound(ref edges);

        for (i = 0; i < nb; ++i)
        {
            InterfFF fFi = fFs[i];
            List<SectionCurve> bCurves = fFi.Curves();
            int nbCurves = bCurves.Count;

            for (j = 0; j < nbCurves; ++j)
            {
                SectionCurve bc = bCurves[j];
                NCollection_List<PaveBlock> sectEdges = bc.PaveBlocks();

                NCollection_List<PaveBlock>.Iterator pbIt = new();
                pbIt.Initialize(sectEdges);

                for (; pbIt.More(); pbIt.Next())
                {
                    PaveBlock pb = pbIt.Value();
                    int nSect = pb.Edge();
                    Edge edge = ShapeCasts.Edge(pDS.Shape(nSect));
                    bb.Add(edges, edge);
                    nbe++;
                }
            }
        }

        if (nbe == 0)
        {
            return false;
        }

        NCollection_List<Shape> compList = new();
        AlgoTools.MakeConnexityBlocks(edges, ShapeKind.Vertex, ShapeKind.Edge, compList);

        Shape nearestCompound = new();
        if (compList.Extent() == 1)
        {
            nearestCompound = compList.First();
        }
        else
        {
            EdgeCurveAdaptor bAcurve = new(refEdge);
            Point3D pref = bAcurve.Value((bAcurve.FirstParameter() + bAcurve.LastParameter()) / 2);
            Vertex vref = new LibraryMakeVertex(pref).InternalVertex();
            double minDist = RealLast();
            // Kerf (decision 75005): whether what is nearest lies on the cap
            bool onCap = false;
            NCollection_List<Shape>.Iterator itl = new(compList);
            for (; itl.More(); itl.Next())
            {
                Shape compound = itl.Value();

                DistanceShapeShape projector = new(vref, compound);
                if (!projector.IsDone || projector.SolutionCount == 0)
                {
                    continue;
                }

                double dist = projector.Value();
                // Kerf (decision 75005): the offset outwards of a face that runs on smoothly from a wall's opening (an edge's
                // rounding) meets the opening's surface twice, as far to either side of the edge between them, and OCCT takes
                // whichever rounding makes the nearer. The wall ends at the one off the opening
                bool on = !cap.IsDefault && LiesOver(cap, projector.PointOnShape2(1));
                double near = cap.IsDefault ? 0 : Math.Max(global::Kerf.Engine.Foundation.Precision.Confusion(), dist / 1000);
                if (on == onCap || Math.Abs(dist - minDist) > near ? dist < minDist : onCap)
                {
                    minDist = dist;
                    nearestCompound = compound;
                    onCap = on;
                }
            }
        }

        Exploration.MapShapes(nearestCompound, ShapeKind.Edge, trueEdges);
        return compList.Extent() > 1;
    }

    //=================================================================================================

    // Kerf (decision 75005): whether a point lies within a face, off its edges
    private static bool LiesOver(Face face, Point3D point) =>
        Tool.Surface(face)!.TryProjectNearest(point, out var on)
        && new FClass2d(face, global::Kerf.Engine.Foundation.Precision.Confusion()).Perform(new Point2D(on.U, on.V)) == In;

    //=================================================================================================

    private static Edge AssembleEdge(DS pDS, in Face f1, in Face f2, bool addPCurve1,
                                            bool addPCurve2, NCollection_Sequence<Shape> edgesForConcat)
    {
        Edge nullEdge = new();
        Edge curEdge = ShapeCasts.Edge(edgesForConcat[1]);
        double glueTol = global::Kerf.Engine.Foundation.Precision.Confusion();

        for (int j = 2; j <= edgesForConcat.Length(); j++)
        {
            Edge edge = ShapeCasts.Edge(edgesForConcat[j]);
            bool after = false;
            Vertex vfirst = new(), vlast = new();
            bool areClosedWire = AreClosed(curEdge, edge);
            if (areClosedWire)
            {
                Exploration.Vertices(curEdge, out Vertex v1, out Vertex v2);
                bool isAutonomV1 = IsAutonomVertex(v1, pDS, f1, f2);
                bool isAutonomV2 = IsAutonomVertex(v2, pDS, f1, f2);
                if (isAutonomV1)
                {
                    after = false;
                    vfirst = vlast = v2;
                }
                else if (isAutonomV2)
                {
                    after = true;
                    vfirst = vlast = v1;
                }
                else
                {
                    return nullEdge;
                }
            }
            else
            {
                Vertex cv = new();
                Exploration.CommonVertex(curEdge, edge, ref cv);
                bool isAutonomCV = false;
                if (!cv.IsDefault)
                {
                    isAutonomCV = IsAutonomVertex(cv, pDS, f1, f2);
                }
                if (isAutonomCV)
                {
                    glueTol = Tool.Tolerance(cv);
                    Exploration.Vertices(curEdge, out Vertex v11, out Vertex v12);
                    Exploration.Vertices(edge, out Vertex v21, out Vertex v22);
                    if (v11.IsSame(cv) && v21.IsSame(cv))
                    {
                        vfirst = v22;
                        vlast = v12;
                    }
                    else if (v11.IsSame(cv) && v22.IsSame(cv))
                    {
                        vfirst = v21;
                        vlast = v12;
                    }
                    else if (v12.IsSame(cv) && v21.IsSame(cv))
                    {
                        vfirst = v11;
                        vlast = v22;
                    }
                    else
                    {
                        vfirst = v11;
                        vlast = v21;
                    }
                }
                else
                {
                    return nullEdge;
                }
            } // end of else (open wire)

            Edge newEdge = Glue(curEdge, edge, vfirst, vlast, after, f1, addPCurve1, f2, addPCurve2, glueTol);
            if (newEdge.IsDefault)
            {
                return nullEdge;
            }
            else
            {
                curEdge = newEdge;
            }
        } // end of for (int j = 2; j <= EdgesForConcat.Length(); j++)

        return curEdge;
    }

    //=================================================================================================

    /// <summary>
    /// The section of <paramref name="f1"/> and <paramref name="f2"/>: <paramref name="lInt1"/> receives its edges
    /// oriented on F1, <paramref name="lInt2"/> the same edges oriented on F2. With a reference edge, the section
    /// edges nearest to it are kept and glued where they can be.
    /// Kerf (decision 75005): of two as near, those off <paramref name="cap"/>, the opening of a wall made outwards, are kept.
    /// </summary>
    public static bool Inter3D(in Face f1, in Face f2, NCollection_List<Shape> lInt1,
                               NCollection_List<Shape> lInt2, Containment side, in Edge refEdge,
                               in Face refFace1, in Face refFace2, bool straight = false, Face cap = default)
    {
        NCollection_List<Shape> l1 = lInt1;
        NCollection_List<Shape> l2 = lInt2;

        // Check if the faces are planar and not trimmed - in this case
        // the IntTools_FaceFace intersection algorithm will be used directly.
        FaceSurfaceAdaptor bas1 = new(f1, false), bas2 = new(f2, false);
        if (bas1.GetType() == Plane && bas2.GetType() == Plane)
        {
            bas1.Initialize(f1, true);
            if (IsInf(bas1.LastUParameter()) && IsInf(bas1.LastVParameter()))
            {
                bas2.Initialize(f2, true);
                if (IsInf(bas2.LastUParameter()) && IsInf(bas2.LastVParameter()))
                {
                    // Intersect the planes without pave filler
                    PerformPlanes(f1, f2, side, l1, l2);
                    return false;
                }
            }
        }

        // create 3D curves on faces
        BrepLibrary.BuildCurves3d(f1);
        BrepLibrary.BuildCurves3d(f2);
        UpdateVertexTolerances(f1);
        UpdateVertexTolerances(f2);

        PaveFiller pf = new();
        NCollection_List<Shape> ls = new();
        ls.Append(f1);
        ls.Append(f2);
        pf.SetArguments(ls);
        //
        pf.Perform();

        IndexedSet<Shape> trueEdges = new(ShapeHasher.Instance);
        bool apart = false;
        if (!refEdge.IsDefault)
        {
            apart = CheckIntersFF(pf.PDS()!, refEdge, trueEdges, cap);
        }

        bool addPCurve1 = true;
        bool addPCurve2 = true;

        DS pDS = pf.PDS()!;
        List<InterfFF> fFs = pDS.InterfFF();
        int nb = fFs.Count;
        int i = 0, j = 0, k;
        // Store Result
        l1.Clear();
        l2.Clear();
        Orientation o1, o2;
        BrepBuilder bb = new();
        //
        IntersectionContext? context = pf.Context();
        //
        for (i = 0; i < nb; i++)
        {
            InterfFF fFi = fFs[i];
            List<SectionCurve> bCurves = fFi.Curves();

            int nbCurves = bCurves.Count;

            for (j = 0; j < nbCurves; j++)
            {
                SectionCurve bc = bCurves[j];
                NCollection_List<PaveBlock> sectEdges = bc.PaveBlocks();

                NCollection_List<PaveBlock>.Iterator pbIt = new();
                pbIt.Initialize(sectEdges);

                for (; pbIt.More(); pbIt.Next())
                {
                    PaveBlock pb = pbIt.Value();
                    int nSect = pb.Edge();
                    Edge edge = ShapeCasts.Edge(pDS.Shape(nSect));
                    if (trueEdges.Count != 0 && !trueEdges.Contains(edge))
                    {
                        continue;
                    }
                    // Kerf (decision 2893): a mitred offset's section along an iso of a face carried on straight is that
                    // iso, exactly, where its approximation can't follow the corner where the face's own surface and its
                    // straight continuation meet (a curvature that jumps there)
                    if (straight && StraightSection(edge, f1, f2, bc) is { } exact)
                    {
                        edge = exact;
                    }

                    Curve3D? c3DE = Tool.Curve(edge, out double f, out double l);
                    TrimmedCurve3D? c3DETrim = null;

                    if (c3DE is not null)
                    {
                        c3DETrim = new TrimmedCurve3D(c3DE, f, l);
                    }

                    double tolEdge = Tool.Tolerance(edge);

                    if (!AlgoTools2D.HasCurveOnSurface(edge, f1))
                    {
                        Curve2D? c2d = bc.Curve().FirstCurve2d();
                        if (c3DETrim is not null)
                        {
                            Curve2D? c2dNew;

                            if (c3DE!.IsPeriodic)
                            {
                                AlgoTools2D.AdjustPCurveOnFace(f1, f, l, c2d!, out c2dNew, context);
                            }
                            else
                            {
                                AlgoTools2D.AdjustPCurveOnFace(f1, c3DETrim, c2d!, out c2dNew, context);
                            }
                            c2d = c2dNew;
                        }
                        bb.UpdateEdge(edge, c2d, f1, tolEdge);
                    }

                    if (!AlgoTools2D.HasCurveOnSurface(edge, f2))
                    {
                        Curve2D? c2d = bc.Curve().SecondCurve2d();
                        if (c3DETrim is not null)
                        {
                            Curve2D? c2dNew;

                            if (c3DE!.IsPeriodic)
                            {
                                AlgoTools2D.AdjustPCurveOnFace(f2, f, l, c2d!, out c2dNew, context);
                            }
                            else
                            {
                                AlgoTools2D.AdjustPCurveOnFace(f2, c3DETrim, c2d!, out c2dNew, context);
                            }
                            c2d = c2dNew;
                        }
                        bb.UpdateEdge(edge, c2d, f2, tolEdge);
                    }

                    OrientSection(edge, f1, f2, out o1, out o2);
                    if (side == Out)
                    {
                        o1 = global::Kerf.Engine.Topology.TopAbs.Reverse(o1);
                        o2 = global::Kerf.Engine.Topology.TopAbs.Reverse(o2);
                    }

                    l1.Append(edge.Oriented(o1));
                    l2.Append(edge.Oriented(o2));
                }
            }
        }

        double sameParTol = global::Kerf.Engine.Foundation.Precision.Confusion();
        bool isEl1 = false, isEl2 = false;

        Surface surf = Tool.Surface(f1)!;
        if (surf.GetType() == typeof(TrimmedSurface))
        {
            surf = ((TrimmedSurface)surf).BasisSurface;
        }
        if (surf.GetType() == typeof(PlaneSurface))
        {
            addPCurve1 = false;
        }
        else if (surf is ElementarySurface)
        {
            isEl1 = true;
        }

        surf = Tool.Surface(f2)!;
        if (surf.GetType() == typeof(TrimmedSurface))
        {
            surf = ((TrimmedSurface)surf).BasisSurface;
        }
        if (surf.GetType() == typeof(PlaneSurface))
        {
            addPCurve2 = false;
        }
        else if (surf is ElementarySurface)
        {
            isEl2 = true;
        }

        if (l1.Extent() > 1 && (!isEl1 || !isEl2) && !refFace1.IsDefault)
        {
            // remove excess edges that are out of range
            Exploration.Vertices(refEdge, out Vertex aV1, out Vertex aV2);
            if (!aV1.IsSame(aV2)) // only if RefEdge is open
            {
                Surface refSurf1 = Tool.Surface(refFace1)!;
                Surface refSurf2 = Tool.Surface(refFace2)!;
                if (refSurf1.IsUClosed || refSurf1.IsVClosed || refSurf2.IsUClosed || refSurf2.IsVClosed)
                {
                    Edge minAngleEdge = new();
                    double minAngle = global::Kerf.Engine.Foundation.Precision.Infinite();
                    EdgeCurveAdaptor refBAcurve = new(refEdge);
                    Point3D refPnt = refBAcurve.Value((refBAcurve.FirstParameter() + refBAcurve.LastParameter()) / 2);

                    NCollection_List<Shape>.Iterator itl = new(l1);
                    for (; itl.More(); itl.Next())
                    {
                        Edge edge = ShapeCasts.Edge(itl.Value());

                        EdgeCurveAdaptor bAcurve = new(edge);
                        Point3D midPntOnEdge = bAcurve.Value((bAcurve.FirstParameter() + bAcurve.LastParameter()) / 2);
                        Vector3D refToMid = new(refPnt, midPntOnEdge);

                        CurvePointExtrema projector = new(refPnt, bAcurve);
                        if (projector.IsDone)
                        {
                            int imin = 0;
                            double minSqDist = global::Kerf.Engine.Foundation.Precision.Infinite();
                            for (int ind = 1; ind <= projector.ExtCount; ind++)
                            {
                                double sqDist = projector.SquareDistance(ind);
                                if (sqDist < minSqDist)
                                {
                                    minSqDist = sqDist;
                                    imin = ind;
                                }
                            }
                            if (imin != 0)
                            {
                                Point3D projectionOnEdge = projector.Point(imin).Value();
                                Vector3D refToProj = new(refPnt, projectionOnEdge);
                                double angle = refToProj.AngleRadiansTo(refToMid);
                                if (angle < minAngle)
                                {
                                    minAngle = angle;
                                    minAngleEdge = edge;
                                }
                            }
                        }
                    }

                    if (!minAngleEdge.IsDefault)
                    {
                        NCollection_List<Shape>.Iterator itlist1 = new(l1);
                        NCollection_List<Shape>.Iterator itlist2 = new(l2);

                        while (itlist1.More())
                        {
                            Shape edge = itlist1.Value();
                            if (edge.IsSame(minAngleEdge))
                            {
                                itlist1.Next();
                                itlist2.Next();
                            }
                            else
                            {
                                l1.Remove(itlist1);
                                l2.Remove(itlist2);
                            }
                        }
                    }
                } // if closed
            } // if (!aV1.IsSame(aV2))
        } // if (L1.Extent() > 1 && (!isEl1 || !isEl2) && !theRefFace1.IsNull())

        if (l1.Extent() > 1 && (!isEl1 || !isEl2))
        {
            NCollection_Sequence<Shape> eseq = new();
            NCollection_Sequence<Shape> edgesForConcat = new();

            if (trueEdges.Count != 0)
            {
                for (i = trueEdges.Count; i >= 1; i--)
                {
                    edgesForConcat.Append(trueEdges[i - 1]);
                }
                Edge assembledEdge = AssembleEdge(pDS, f1, f2, addPCurve1, addPCurve2, edgesForConcat);
                if (assembledEdge.IsDefault)
                {
                    for (i = trueEdges.Count; i >= 1; i--)
                    {
                        eseq.Append(trueEdges[i - 1]);
                    }
                }
                else
                {
                    eseq.Append(assembledEdge);
                }
            }
            else
            {
                NCollection_Sequence<Shape> wseq = new();
                NCollection_Sequence<Shape> edges = new();
                NCollection_List<Shape>.Iterator itl = new(l1);
                for (; itl.More(); itl.Next())
                {
                    edges.Append(itl.Value());
                }
                while (!edges.IsEmpty())
                {
                    Edge edge = ShapeCasts.Edge(edges.First());
                    Wire wire = new(), resWire = new();
                    bb.MakeWire(ref wire);
                    bb.Add(wire, edge);
                    NCollection_Sequence<int> candidates = new();
                    for (k = 1; k <= wseq.Length(); k++)
                    {
                        resWire = ShapeCasts.Wire(wseq[k]);
                        if (AreConnex(resWire, wire))
                        {
                            candidates.Append(1);
                            break;
                        }
                    }
                    if (candidates.IsEmpty())
                    {
                        wseq.Append(wire);
                        edges.Remove(1);
                    }
                    else
                    {
                        for (j = 2; j <= edges.Length(); j++)
                        {
                            edge = ShapeCasts.Edge(edges[j]);
                            wire.Nullify();
                            bb.MakeWire(ref wire);
                            bb.Add(wire, edge);
                            if (AreConnex(resWire, wire))
                            {
                                candidates.Append(j);
                            }
                        }
                        int minind = 1;
                        if (candidates.Length() > 1)
                        {
                            double minAngle = RealLast();
                            for (j = 1; j <= candidates.Length(); j++)
                            {
                                edge = ShapeCasts.Edge(edges[candidates[j]]);
                                double angle = AngleWireEdge(resWire, edge);
                                if (angle < minAngle)
                                {
                                    minAngle = angle;
                                    minind = j;
                                }
                            }
                        }
                        bb.Add(resWire, ShapeCasts.Edge(edges[candidates[minind]]));
                        wseq[k] = resWire;
                        edges.Remove(candidates[minind]);
                    }
                } // end of while (!edges.IsEmpty())

                for (i = 1; i <= wseq.Length(); i++)
                {
                    Wire wire = ShapeCasts.Wire(wseq[i]);
                    NCollection_Sequence<Shape> localEdgesForConcat = new();
                    if (wire.ClosedFlag)
                    {
                        Vertex startVertex = new();
                        Edge startEdge = new();
                        bool startFound = false;
                        NCollection_List<Shape> elist = new();

                        Iterator itw = new(wire);
                        for (; itw.More(); itw.Next())
                        {
                            Edge edge = ShapeCasts.Edge(itw.Value());
                            if (startFound)
                            {
                                elist.Append(edge);
                            }
                            else
                            {
                                Exploration.Vertices(edge, out Vertex v1, out Vertex v2);
                                if (!IsAutonomVertex(v1, pDS))
                                {
                                    startVertex = v2;
                                    startEdge = edge;
                                    startFound = true;
                                }
                                else if (!IsAutonomVertex(v2, pDS))
                                {
                                    startVertex = v1;
                                    startEdge = edge;
                                    startFound = true;
                                }
                                else
                                {
                                    elist.Append(edge);
                                }
                            }
                        } // end of for (; itw.More(); itw.Next())
                        if (!startFound)
                        {
                            itl.Initialize(elist);
                            startEdge = ShapeCasts.Edge(itl.Value());
                            elist.Remove(itl);
                            Exploration.Vertices(startEdge, out Vertex v1, out _);
                            startVertex = v1;
                        }
                        localEdgesForConcat.Append(startEdge);
                        while (!elist.IsEmpty())
                        {
                            for (itl.Initialize(elist); itl.More(); itl.Next())
                            {
                                Edge edge = ShapeCasts.Edge(itl.Value());
                                Exploration.Vertices(edge, out Vertex v1, out Vertex v2);
                                if (v1.IsSame(startVertex))
                                {
                                    startVertex = v2;
                                    localEdgesForConcat.Append(edge);
                                    elist.Remove(itl);
                                    break;
                                }
                                else if (v2.IsSame(startVertex))
                                {
                                    startVertex = v1;
                                    localEdgesForConcat.Append(edge);
                                    elist.Remove(itl);
                                    break;
                                }
                            }
                        } // end of while (!Elist.IsEmpty())
                    } // end of if (aWire.Closed())
                    else
                    {
                        WireExplorer wexp = new(wire);
                        for (; wexp.More(); wexp.Next())
                        {
                            localEdgesForConcat.Append(wexp.Current());
                        }
                    }

                    Edge assembledEdge = AssembleEdge(pDS, f1, f2, addPCurve1, addPCurve2, localEdgesForConcat);
                    if (assembledEdge.IsDefault)
                    {
                        for (j = localEdgesForConcat.Length(); j >= 1; j--)
                        {
                            eseq.Append(localEdgesForConcat[j]);
                        }
                    }
                    else
                    {
                        eseq.Append(assembledEdge);
                    }
                } // for (i = 1; i <= wseq.Length(); i++)
            } // end of else (when TrueEdges is empty)

            if (eseq.Length() < l1.Extent())
            {
                l1.Clear();
                l2.Clear();
                for (i = 1; i <= eseq.Length(); i++)
                {
                    Shape shape = eseq[i];
                    Edge edge = ShapeCasts.Edge(eseq[i]);
                    BrepLibrary.SameParameter(edge, sameParTol, true);
                    double edgeTol = Tool.Tolerance(edge);
                    // OCCT_DEBUG output left out.
                    if (edgeTol > 1.0e-2)
                    {
                        continue;
                    }

                    if (edgeTol >= 1.0e-4)
                    {
                        ReconstructPCurves(edge);
                        BrepLibrary.SameParameter(edge, sameParTol, true);
                        // OCCT_DEBUG output left out.
                    }

                    OrientSection(edge, f1, f2, out o1, out o2);
                    if (side == Out)
                    {
                        o1 = global::Kerf.Engine.Topology.TopAbs.Reverse(o1);
                        o2 = global::Kerf.Engine.Topology.TopAbs.Reverse(o2);
                    }

                    l1.Append(edge.Oriented(o1));
                    l2.Append(edge.Oriented(o2));
                }
            }
        } // end of if (L1.Extent() > 1)

        else
        {
            NCollection_List<Shape>.Iterator itl = new(l1);
            for (; itl.More(); itl.Next())
            {
                Edge edge = ShapeCasts.Edge(itl.Value());
                BrepLibrary.SameParameter(edge, sameParTol, true);
            }
        }
        return apart;
    }

    //=================================================================================================

    /// <summary>
    /// Finds whether the edges <paramref name="edges"/> (of the face <paramref name="f2"/>) lie on the face
    /// <paramref name="f1"/>: <paramref name="lInt1"/> and <paramref name="lInt2"/> receive the edges that do, updated
    /// (tolerance, pcurve on F1). True if all of them do.
    /// </summary>
    public static bool TryProject(in Face f1, in Face f2, NCollection_List<Shape> edges,
                                  NCollection_List<Shape> lInt1, NCollection_List<Shape> lInt2,
                                  Containment side, double tolConf)
    {
        // try to find if the edges <Edges> are laying on the face F1.
        lInt1.Clear();
        lInt2.Clear();
        NCollection_List<Shape>.Iterator it = new(edges);
        bool isOk = true;
        bool ok = true;
        Surface bouchon = Tool.Surface(f1)!;
        BrepBuilder b = new();

        for (; it.More(); it.Next())
        {
            Edge curE = ShapeCasts.Edge(it.Value());
            Curve3D? c = Tool.Curve(curE, out Placement L, out double f, out double l);
            if (c is null)
            {
                BrepLibrary.BuildCurve3d(curE, Tool.Tolerance(curE));
                c = Tool.Curve(curE, out L, out f, out l);
                if (c is null) // not 3d curve, can be degenerated, need to skip
                {
                    continue;
                }
            }
            c = new TrimmedCurve3D(c, f, l);
            if (!L.IsIdentity)
            {
                c.Transform(L.Transform);
            }
            isOk = IsOnSurface(c, bouchon, tolConf, out double tolReached);

            if (isOk)
            {
                b.UpdateEdge(curE, tolReached);
                BuildPCurves(curE, f1);
                OrientSection(curE, f1, f2, out Orientation o1, out Orientation o2);
                if (side == Out)
                {
                    o1 = global::Kerf.Engine.Topology.TopAbs.Reverse(o1);
                    o2 = global::Kerf.Engine.Topology.TopAbs.Reverse(o2);
                }
                lInt1.Append(curE.Oriented(o1));
                lInt2.Append(curE.Oriented(o2));
            }
            else
            {
                ok = false;
            }
        }
        return ok;
    }

    //=================================================================================================

    /// <summary>
    /// The sections of the surfaces of <paramref name="f1"/> and <paramref name="f2"/> (a trimmed plane taken
    /// untrimmed) as new edges: <paramref name="l1"/> receives them oriented on F1, <paramref name="l2"/> on F2.
    /// </summary>
    public static void InterOrExtent(in Face f1, in Face f2, NCollection_List<Shape> l1,
                                     NCollection_List<Shape> l2, Containment side)
    {
        Curve3D ci;
        l1.Clear();
        l2.Clear();
        Surface s1 = Tool.Surface(f1)!;
        Surface s2 = Tool.Surface(f2)!;

        if (s1.GetType() == typeof(TrimmedSurface))
        {
            TrimmedSurface rts;
            rts = (TrimmedSurface)s1;
            if (rts.BasisSurface.GetType() == typeof(PlaneSurface))
            {
                s1 = rts.BasisSurface;
            }
        }
        if (s2.GetType() == typeof(TrimmedSurface))
        {
            TrimmedSurface rts;
            rts = (TrimmedSurface)s2;
            if (rts.BasisSurface.GetType() == typeof(PlaneSurface))
            {
                s2 = rts.BasisSurface;
            }
        }

        IntSS inter = new(s1, s2, global::Kerf.Engine.Foundation.Precision.Confusion());

        if (inter.IsDone)
        {
            for (int i = 1; i <= inter.LineCount; i++)
            {
                ci = inter.Line(i);

                if (ToSmall(ci))
                {
                    continue;
                }
                Edge e = new LibraryMakeEdge(ci).InternalEdge();
                BuildPCurves(e, f1);
                BuildPCurves(e, f2);
                OrientSection(e, f1, f2, out Orientation o1, out Orientation o2);
                if (side == Out)
                {
                    o1 = global::Kerf.Engine.Topology.TopAbs.Reverse(o1);
                    o2 = global::Kerf.Engine.Topology.TopAbs.Reverse(o2);
                }
                l1.Append(e.Oriented(o1));
                l2.Append(e.Oriented(o2));
            }
        }
    }

    //=================================================================================================

    private static void ExtentEdge(in Face F, in Face ef, in Edge e, out Edge ne)
    {
        EdgeCurveAdaptor ce = new(e);
        CurveKind type = ce.GetType();
        Shape localEdge = e.EmptyCopied();
        ne = ShapeCasts.Edge(localEdge);
        //  NE = TopoDS::Edge(E.EmptyCopied());

        if (type == Line || type == Circle || type == Ellipse || type == Hyperbola
            || type == Parabola)
        {
            return;
        }
        // Extension en tangence jusqu'au bord de la surface.
        double pMax = 1.0e2;
        Surface s = Tool.Surface(F, out Placement L)!;

        s.ParameterBounds(out double umin, out double umax, out double vmin, out double vmax);
        umin = Max(umin, -pMax);
        vmin = Max(vmin, -pMax);
        umax = Min(umax, pMax);
        vmax = Min(vmax, pMax);

        Curve2D c2d = Tool.CurveOnSurface(e, F, out double f, out double l)!;

        // calcul point cible. ie point d'intersection du prolongement tangent et des bords.
        c2d.D1(ce.FirstParameter(), out Point2D p, out Vector2D tang);
        double tx, ty, tmin;
        tx = ty = global::Kerf.Engine.Foundation.Precision.Infinite();
        if (Math.Abs(tang.X) > global::Kerf.Engine.Foundation.Precision.Confusion())
        {
            tx = Min(Math.Abs((umax - p.X) / tang.X), Math.Abs((umin - p.X) / tang.X));
        }
        if (Math.Abs(tang.Y) > global::Kerf.Engine.Foundation.Precision.Confusion())
        {
            ty = Min(Math.Abs((vmax - p.Y) / tang.Y), Math.Abs((vmin - p.Y) / tang.Y));
        }
        tmin = Min(tx, ty);
        tang = tmin * tang;
        Point2D pf2d = new(p.X - tang.X, p.Y - tang.Y);

        c2d.D1(ce.LastParameter(), out p, out tang);
        tx = ty = global::Kerf.Engine.Foundation.Precision.Infinite();
        if (Math.Abs(tang.X) > global::Kerf.Engine.Foundation.Precision.Confusion())
        {
            tx = Min(Math.Abs((umax - p.X) / tang.X), Math.Abs((umin - p.X) / tang.X));
        }
        if (Math.Abs(tang.Y) > global::Kerf.Engine.Foundation.Precision.Confusion())
        {
            ty = Min(Math.Abs((vmax - p.Y) / tang.Y), Math.Abs((vmin - p.Y) / tang.Y));
        }
        tmin = Min(tx, ty);
        tang = tmin * tang;
        Point2D pl2d = new(p.X + tang.X, p.Y + tang.Y);

        Curve3D cc = Projections.To3d(c2d, new Plane3D(new CoordinateSystem(Constants.XOY())));
        Point3D pf = new(pf2d.X, pf2d.Y, 0.0);
        Point3D pl = new(pl2d.X, pl2d.Y, 0.0);

        BoundedCurve3D? extC = cc as BoundedCurve3D;
        if (extC is null)
        {
            return;
        }

        global::Kerf.Engine.Geometry.Library.GeomLib.ExtendCurveToPoint(ref extC, pf, 1, false);
        global::Kerf.Engine.Geometry.Library.GeomLib.ExtendCurveToPoint(ref extC, pl, 1, true);

        Curve2D cne2d = Projections.To2d(extC, new Plane3D(new CoordinateSystem(Constants.XOY())))!;

        // Construction de la nouvelle arrete;
        BrepBuilder b = new();
        b.MakeEdge(ref ne);
        //  B.UpdateEdge (NE,CNE2d,F,BRep_Tool::Tolerance(E));
        b.UpdateEdge(ne, cne2d, ef, Tool.Tolerance(e));
        b.Range(ne, cne2d.FirstParameter, cne2d.LastParameter);
        ne.Orient(e.Orientation);
    }

    //=================================================================================================

    private static bool ProjectVertexOnEdge(in Vertex v, in Edge e, double tolConf)
    {
        BrepBuilder b = new();
        double f, l;
        double u = 0.0;
        bool found = false;

        Point3D p = Tool.Pnt(v);
        EdgeCurveAdaptor c = new(e);
        f = c.FirstParameter();
        l = c.LastParameter();

        if (v.Orientation == Forward)
        {
            if (Math.Abs(f) < global::Kerf.Engine.Foundation.Precision.Infinite())
            {
                Point3D pf = c.Value(f);
                if (pf.IsEqual(p, tolConf))
                {
                    u = f;
                    found = true;
                }
            }
        }
        if (v.Orientation == Reversed)
        {
            if (!found && Math.Abs(l) < global::Kerf.Engine.Foundation.Precision.Infinite())
            {
                Point3D pl = c.Value(l);
                if (pl.IsEqual(p, tolConf))
                {
                    u = l;
                    found = true;
                }
            }
        }
        if (!found)
        {
            CurvePointExtrema proj = new(p, c);
            if (proj.IsDone && proj.ExtCount > 0)
            {
                double dist2, dist2Min = proj.SquareDistance(1);
                u = proj.Point(1).Parameter();
                for (int i = 2; i <= proj.ExtCount; i++)
                {
                    dist2 = proj.SquareDistance(i);
                    if (dist2 < dist2Min)
                    {
                        dist2Min = dist2;
                        u = proj.Point(i).Parameter();
                    }
                }
                found = true;
            }
        }

        // OCCT_DEBUG (AffichExtent) checks left out.
        if (found)
        {
            Shape localShape = e.Oriented(Forward);
            Edge ee = ShapeCasts.Edge(localShape);
            localShape = v.Oriented(Internal);
            //    TopoDS_Edge EE = TopoDS::Edge(E.Oriented(TopAbs_FORWARD));
            b.UpdateVertex(ShapeCasts.Vertex(localShape), u, ee, Tool.Tolerance(e));
        }
        return found;
    }

    //=================================================================================================

    /// <summary>
    /// The intersection vertices of the edges <paramref name="e1"/> and <paramref name="e2"/> on the face
    /// <paramref name="f"/> (new vertices with parameters on both edges), which <paramref name="lv"/> receives: only
    /// the nearest to E1's start and end where there are several.
    /// </summary>
    public static void Inter2d(in Face f, in Edge e1, in Edge e2, NCollection_List<Shape> lv,
                               double tol)
    {
        double tolConf = tol;
        BrepBuilder b = new();
        double[] fl1 = new double[2], fl2 = new double[2];
        lv.Clear();

        // Si l edge a ete etendu les pcurves ne sont pas forcement
        // a jour.
        BuildPCurves(e1, f);
        BuildPCurves(e2, f);

        // Construction des curves 3d si elles n existent pas
        // utile pour coder correctement les parametres des vertex
        // d intersection sur les edges.
        // TopLoc_Location L;
        // double   f,l;
        // occ::handle<Geom_Curve> C3d1 = BRep_Tool::Curve(E1,L,f,l);
        // if (C3d1.IsNull()) {
        //  BRepLib::BuildCurve3d(E1,BRep_Tool::Tolerance(E1));
        //}
        // occ::handle<Geom_Curve> C3d2 = BRep_Tool::Curve(E2,L,f,l);
        // if (C3d2.IsNull()) {
        //  BRepLib::BuildCurve3d(E2,BRep_Tool::Tolerance(E2));
        //}

        int nbPC1 = 1, nbPC2 = 1;
        if (Tool.IsClosed(e1, f))
        {
            nbPC1++;
        }
        if (Tool.IsClosed(e2, f))
        {
            nbPC2++;
        }

        Surface s = Tool.Surface(f)!;
        Curve2D? c1, c2;
        bool yaSol = false;
        int itry = 0;

        while (!yaSol && itry < 2)
        {
            for (int i = 1; i <= nbPC1; i++)
            {
                Shape localEdgeReversedE1 = e1.Reversed();
                if (i == 1)
                {
                    c1 = Tool.CurveOnSurface(e1, f, out fl1[0], out fl1[1]);
                }
                else
                {
                    c1 = Tool.CurveOnSurface(ShapeCasts.Edge(localEdgeReversedE1), f, out fl1[0], out fl1[1]);
                }
                for (int j = 1; j <= nbPC2; j++)
                {
                    Shape localEdge = e2.Reversed();
                    if (j == 1)
                    {
                        c2 = Tool.CurveOnSurface(e2, f, out fl2[0], out fl2[1]);
                    }
                    else
                    {
                        c2 = Tool.CurveOnSurface(ShapeCasts.Edge(localEdge), f, out fl2[0], out fl2[1]);
                    }
                    // OCCT_DEBUG: the check for missing pcurves (which returns) is left out.
                    double u1 = 0.0, u2 = 0.0;
                    Point2D p2d = new();
                    bool currentFind = false;
                    if (itry == 1)
                    {
                        fl1[0] = c1!.FirstParameter;
                        fl1[1] = c1.LastParameter;
                        fl2[0] = c2!.FirstParameter;
                        fl2[1] = c2.LastParameter;
                    }
                    CurveAdaptor2D ac1 = new(c1!, fl1[0], fl1[1]);
                    CurveAdaptor2D ac2 = new(c2!, fl2[0], fl2[1]);

                    if (itry == 0)
                    {
                        Point2D[] p1 = new Point2D[2], p2 = new Point2D[2];
                        p1[0] = c1!.Value(fl1[0]);
                        p1[1] = c1.Value(fl1[1]);
                        p2[0] = c2!.Value(fl2[0]);
                        p2[1] = c2.Value(fl2[1]);

                        int i1;
                        for (i1 = 0; i1 < 2; i1++)
                        {
                            for (int i2 = 0; i2 < 2; i2++)
                            {
                                if (Math.Abs(fl1[i1]) < global::Kerf.Engine.Foundation.Precision.Infinite() && Math.Abs(fl2[i2]) < global::Kerf.Engine.Foundation.Precision.Infinite())
                                {
                                    if (p1[i1].IsEqual(p2[i2], tolConf))
                                    {
                                        yaSol = true;
                                        currentFind = true;
                                        u1 = fl1[i1];
                                        u2 = fl2[i2];
                                        p2d = c1.Value(u1);
                                    }
                                }
                            }
                        }
                        if (!yaSol)
                        {
                            for (i1 = 0; i1 < 2; i1++)
                            {
                                ExtPC2d extr = new(p1[i1], ac2);
                                if (extr.IsDone && extr.ExtCount > 0)
                                {
                                    double dist2, dist2Min = extr.SquareDistance(1);
                                    int indexMin = 1;
                                    for (int ind = 2; ind <= extr.ExtCount; ind++)
                                    {
                                        dist2 = extr.SquareDistance(ind);
                                        if (dist2 < dist2Min)
                                        {
                                            dist2Min = dist2;
                                            indexMin = ind;
                                        }
                                    }
                                    if (dist2Min <= global::Kerf.Engine.Foundation.Precision.SquareConfusion())
                                    {
                                        yaSol = true;
                                        currentFind = true;
                                        p2d = p1[i1];
                                        u1 = fl1[i1];
                                        u2 = (extr.Point(indexMin)).Parameter();
                                        break;
                                    }
                                }
                            }
                        }
                        if (!yaSol)
                        {
                            for (int i2 = 0; i2 < 2; i2++)
                            {
                                ExtPC2d extr = new(p2[i2], ac1);
                                if (extr.IsDone && extr.ExtCount > 0)
                                {
                                    double dist2, dist2Min = extr.SquareDistance(1);
                                    int indexMin = 1;
                                    for (int ind = 2; ind <= extr.ExtCount; ind++)
                                    {
                                        dist2 = extr.SquareDistance(ind);
                                        if (dist2 < dist2Min)
                                        {
                                            dist2Min = dist2;
                                            indexMin = ind;
                                        }
                                    }
                                    if (dist2Min <= global::Kerf.Engine.Foundation.Precision.SquareConfusion())
                                    {
                                        yaSol = true;
                                        currentFind = true;
                                        p2d = p2[i2];
                                        u2 = fl2[i2];
                                        u1 = (extr.Point(indexMin)).Parameter();
                                        break;
                                    }
                                }
                            }
                        }
                    }

                    if (!yaSol)
                    {
                        GInter inter = new(ac1, ac2, tolConf, tolConf);

                        if (!inter.IsEmpty && inter.PointCount > 0)
                        {
                            yaSol = true;
                            currentFind = true;
                            u1 = inter.Point(1).ParamOnFirst();
                            u2 = inter.Point(1).ParamOnSecond();
                            p2d = inter.Point(1).Value();
                        }
                        else if (!inter.IsEmpty && inter.SegmentCount > 0)
                        {
                            yaSol = true;
                            currentFind = true;
                            IntersectionSegment2D seg = inter.Segment(1);
                            IntersectionPoint2D intP1 = seg.FirstPoint();
                            IntersectionPoint2D intP2 = seg.LastPoint();
                            double u1on1 = intP1.ParamOnFirst();
                            double u1on2 = intP2.ParamOnFirst();
                            double u2on1 = intP1.ParamOnSecond();
                            double u2on2 = intP2.ParamOnSecond();
                            // OCCT_DEBUG output left out.
                            u1 = (u1on1 + u1on2) / 2.0;
                            u2 = (u2on1 + u2on2) / 2.0;
                            Point2D p2d1 = c1!.Value(u1);
                            Point2D p2d2 = c2!.Value(u2);
                            p2d = p2d.WithX((p2d1.X + p2d2.X) / 2.0);
                            p2d = p2d.WithY((p2d1.Y + p2d2.Y) / 2.0);
                        }
                    }
                    if (currentFind)
                    {
                        Point3D p = s.Value(p2d.X, p2d.Y);
                        Vertex v = new LibraryMakeVertex(p).InternalVertex();
                        v.Orient(Internal);
                        Shape localEdgeOrientedE1 = e1.Oriented(Forward);
                        b.UpdateVertex(v, u1, ShapeCasts.Edge(localEdgeOrientedE1), tolConf);
                        localEdgeOrientedE1 = e2.Oriented(Forward);
                        b.UpdateVertex(v, u2, ShapeCasts.Edge(localEdgeOrientedE1), tolConf);
                        //	  B.UpdateVertex(V,U1,TopoDS::Edge(E1.Oriented(TopAbs_FORWARD)),TolConf);
                        //	  B.UpdateVertex(V,U2,TopoDS::Edge(E2.Oriented(TopAbs_FORWARD)),TolConf);
                        lv.Append(v);
                    }
                }
            }
            itry++;
        }

        if (lv.Extent() > 1)
        {
            //------------------------------------------------
            // garde seulement les vertex les plus proches du
            // debut et de la fin.
            //------------------------------------------------
            NCollection_List<Shape>.Iterator it = new(lv);
            Vertex vf = new(), vl = new();
            double uMin = global::Kerf.Engine.Foundation.Precision.Infinite();
            double uMax = -global::Kerf.Engine.Foundation.Precision.Infinite();
            double u;

            for (; it.More(); it.Next())
            {
                Vertex cv = ShapeCasts.Vertex(it.Value());
                Shape localEdge = e1.Oriented(Forward);
                u = Tool.Parameter(cv, ShapeCasts.Edge(localEdge));
                //      U = BRep_Tool::Parameter(CV,TopoDS::Edge(E1.Oriented(TopAbs_FORWARD)));
                if (u < uMin)
                {
                    vf = cv;
                    uMin = u;
                }
                if (u > uMax)
                {
                    vl = cv;
                    uMax = u;
                }
            }
            lv.Clear();
            lv.Append(vf);
            lv.Append(vl);
        }

        // OCCT_DEBUG output left out.
    }

    //=================================================================================================

    private static void SelectEdge(in Edge e,
                                   NCollection_List<Shape> lInt)
    {
        //------------------------------------------------------------
        // detrompeur sur les intersections sur les faces periodiques
        //------------------------------------------------------------
        NCollection_List<Shape>.Iterator it = new(lInt);
        double dU = 1.0e100;
        Edge ge = new();

        double tmp;
        Tool.Range(e, out double fst, out double lst);
        EdgeCurveAdaptor ad1 = new(e);

        Point3D pFirst = ad1.Value(fst);
        Point3D pLast = ad1.Value(lst);

        //----------------------------------------------------------------------
        // Selection de l edge qui couvre le plus le domaine de l edge initiale.
        //----------------------------------------------------------------------
        for (; it.More(); it.Next())
        {
            Edge ei = ShapeCasts.Edge(it.Value());

            Tool.Range(ei, out fst, out lst);
            EdgeCurveAdaptor ad2 = new(ei);
            Point3D p1 = ad2.Value(fst);
            Point3D p2 = ad2.Value(lst);

            tmp = p1.DistanceTo(pFirst) + p2.DistanceTo(pLast);
            if (tmp <= dU)
            {
                dU = tmp;
                ge = ei;
            }
        }
        lInt.Clear();
        lInt.Append(ge);
    }

    //=================================================================================================

    private static void MakeFace(Surface s, double Um, double um, double Vm, double vm, bool uclosed, bool vclosed,
                                 bool isVminDegen, bool isVmaxDegen, ref Face f)
    {
        double uMin = Um;
        double uMax = um;
        double vMin = Vm;
        double vMax = vm;

        // compute infinite flags
        bool umininf = global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(uMin);
        bool umaxinf = global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(uMax);
        bool vmininf = global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(vMin);
        bool vmaxinf = global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(vMax);

        // degenerated flags (for cones)
        bool vmindegen = isVminDegen, vmaxdegen = isVmaxDegen;
        Surface theSurf = s;
        if (s.GetType() == typeof(TrimmedSurface))
        {
            theSurf = ((TrimmedSurface)s).BasisSurface;
        }
        if (theSurf.GetType() == typeof(ConicalSurface))
        {
            ConicalSurface conicalS = (ConicalSurface)theSurf;
            Cone3D theCone = conicalS.Cone;
            Point3D theApex = theCone.Apex;
            global::Kerf.Engine.Geometry.ElSLib.Parameters(theCone, theApex, out double uapex, out double vapex);
            if (Math.Abs(vMin - vapex) <= global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                vmindegen = true;
            }
            if (Math.Abs(vMax - vapex) <= global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                vmaxdegen = true;
            }
        }

        // compute vertices
        BrepBuilder b = new();
        double tol = global::Kerf.Engine.Foundation.Precision.Confusion();

        Vertex v00 = new(), v10 = new(), v11 = new(), v01 = new();

        if (!umininf)
        {
            if (!vmininf)
            {
                b.MakeVertex(ref v00, s.Value(uMin, vMin), tol);
            }
            if (!vmaxinf)
            {
                b.MakeVertex(ref v01, s.Value(uMin, vMax), tol);
            }
        }
        if (!umaxinf)
        {
            if (!vmininf)
            {
                b.MakeVertex(ref v10, s.Value(uMax, vMin), tol);
            }
            if (!vmaxinf)
            {
                b.MakeVertex(ref v11, s.Value(uMax, vMax), tol);
            }
        }

        if (uclosed)
        {
            v10 = v00;
            v11 = v01;
        }

        if (vclosed)
        {
            v01 = v00;
            v11 = v10;
        }

        if (vmindegen)
        {
            v10 = v00;
        }
        if (vmaxdegen)
        {
            v11 = v01;
        }

        // make the lines
        LineCurve2D? lumin = null, lumax = null, lvmin = null, lvmax = null;
        if (!umininf)
        {
            lumin = new LineCurve2D(new Point2D(uMin, 0), new Direction2D(Direction2D.D.Y));
        }
        if (!umaxinf)
        {
            lumax = new LineCurve2D(new Point2D(uMax, 0), new Direction2D(Direction2D.D.Y));
        }
        if (!vmininf)
        {
            lvmin = new LineCurve2D(new Point2D(0, vMin), new Direction2D(Direction2D.D.X));
        }
        if (!vmaxinf)
        {
            lvmax = new LineCurve2D(new Point2D(0, vMax), new Direction2D(Direction2D.D.X));
        }

        Curve3D? cumin = null, cumax = null, cvmin = null, cvmax = null;
        double tolApex = 1.0e-5;
        // bool hasiso = ! S->IsKind(STANDARD_TYPE(Geom_OffsetSurface));
        bool hasiso = s is ElementarySurface;
        if (hasiso)
        {
            if (!umininf)
            {
                cumin = s.UIsoCurve(uMin);
            }
            if (!umaxinf)
            {
                cumax = s.UIsoCurve(uMax);
            }
            if (!vmininf)
            {
                cvmin = s.VIsoCurve(vMin);
                if (Gabarit(cvmin) <= tolApex)
                {
                    vmindegen = true;
                }
            }
            if (!vmaxinf)
            {
                cvmax = s.VIsoCurve(vMax);
                if (Gabarit(cvmax) <= tolApex)
                {
                    vmaxdegen = true;
                }
            }
        }

        // make the face
        b.MakeFace(ref f, s, tol);

        // make the edges
        Edge eumin = new(), eumax = new(), evmin = new(), evmax = new();

        if (!umininf)
        {
            if (hasiso)
            {
                b.MakeEdge(ref eumin, cumin, tol);
            }
            else
            {
                b.MakeEdge(ref eumin);
            }
            if (uclosed)
            {
                b.UpdateEdge(eumin, lumax, lumin, f, tol);
            }
            else
            {
                b.UpdateEdge(eumin, lumin, f, tol);
            }
            if (!vmininf)
            {
                v00.Orient(Forward);
                b.Add(eumin, v00);
            }
            if (!vmaxinf)
            {
                v01.Orient(Reversed);
                b.Add(eumin, v01);
            }
            b.Range(eumin, vMin, vMax);
        }

        if (!umaxinf)
        {
            if (uclosed)
            {
                eumax = eumin;
            }
            else
            {
                if (hasiso)
                {
                    b.MakeEdge(ref eumax, cumax, tol);
                }
                else
                {
                    b.MakeEdge(ref eumax);
                }
                b.UpdateEdge(eumax, lumax, f, tol);
                if (!vmininf)
                {
                    v10.Orient(Forward);
                    b.Add(eumax, v10);
                }
                if (!vmaxinf)
                {
                    v11.Orient(Reversed);
                    b.Add(eumax, v11);
                }
                b.Range(eumax, vMin, vMax);
            }
        }

        if (!vmininf)
        {
            if (hasiso && !vmindegen)
            {
                b.MakeEdge(ref evmin, cvmin, tol);
            }
            else
            {
                b.MakeEdge(ref evmin);
            }
            if (vclosed)
            {
                b.UpdateEdge(evmin, lvmin, lvmax, f, tol);
            }
            else
            {
                b.UpdateEdge(evmin, lvmin, f, tol);
            }
            if (!umininf)
            {
                v00.Orient(Forward);
                b.Add(evmin, v00);
            }
            if (!umaxinf)
            {
                v10.Orient(Reversed);
                b.Add(evmin, v10);
            }
            b.Range(evmin, uMin, uMax);
            if (vmindegen)
            {
                b.Degenerated(evmin, true);
            }
        }

        if (!vmaxinf)
        {
            if (vclosed)
            {
                evmax = evmin;
            }
            else
            {
                if (hasiso && !vmaxdegen)
                {
                    b.MakeEdge(ref evmax, cvmax, tol);
                }
                else
                {
                    b.MakeEdge(ref evmax);
                }
                b.UpdateEdge(evmax, lvmax, f, tol);
                if (!umininf)
                {
                    v01.Orient(Forward);
                    b.Add(evmax, v01);
                }
                if (!umaxinf)
                {
                    v11.Orient(Reversed);
                    b.Add(evmax, v11);
                }
                b.Range(evmax, uMin, uMax);
                if (vmaxdegen)
                {
                    b.Degenerated(evmax, true);
                }
            }
        }

        // make the wires and add them to the face
        eumin.Orient(Reversed);
        evmax.Orient(Reversed);

        Wire w = new();

        if (!umininf && !umaxinf && vmininf && vmaxinf)
        {
            // two wires in u
            b.MakeWire(ref w);
            b.Add(w, eumin);
            b.Add(f, w);
            b.MakeWire(ref w);
            b.Add(w, eumax);
            b.Add(f, w);
            f.Closed(uclosed);
        }

        else if (umininf && umaxinf && !vmininf && !vmaxinf)
        {
            // two wires in v
            b.MakeWire(ref w);
            b.Add(w, evmin);
            b.Add(f, w);
            b.MakeWire(ref w);
            b.Add(w, evmax);
            b.Add(f, w);
            f.Closed(vclosed);
        }

        else if (!umininf || !umaxinf || !vmininf || !vmaxinf)
        {
            // one wire
            b.MakeWire(ref w);
            if (!umininf)
            {
                b.Add(w, eumin);
            }
            if (!vmininf)
            {
                b.Add(w, evmin);
            }
            if (!umaxinf)
            {
                b.Add(w, eumax);
            }
            if (!vmaxinf)
            {
                b.Add(w, evmax);
            }
            b.Add(f, w);
            w.Closed(!umininf && !umaxinf && !vmininf && !vmaxinf);
            f.Closed(uclosed && vclosed);
        }
    }

    //=================================================================================================

    private static bool EnlargeGeometry(ref Surface s, ref double U1, ref double U2, ref double V1, ref double V2,
                                        ref bool isV1degen, ref bool isV2degen, double uf1, double uf2, double vf1,
                                        double vf2, double coeff, bool globalEnlargeU, bool globalEnlargeVfirst,
                                        bool globalEnlargeVlast, double lenBeforeUfirst, double lenAfterUlast,
                                        double lenBeforeVfirst, double lenAfterVlast, StraightBounds? straight = null)
    {
        const double tolApex = 1.0e-5;

        bool surfaceChange = false;
        if (s.GetType() == typeof(TrimmedSurface))
        {
            Surface bs = ((TrimmedSurface)s).BasisSurface;
            EnlargeGeometry(ref bs,
                            ref U1,
                            ref U2,
                            ref V1,
                            ref V2,
                            ref isV1degen,
                            ref isV2degen,
                            uf1,
                            uf2,
                            vf1,
                            vf2,
                            coeff,
                            globalEnlargeU,
                            globalEnlargeVfirst,
                            globalEnlargeVlast,
                            lenBeforeUfirst,
                            lenAfterUlast,
                            lenBeforeVfirst,
                            lenAfterVlast,
                            straight);
            if (!globalEnlargeVfirst)
            {
                V1 = vf1;
            }
            if (!globalEnlargeVlast)
            {
                V2 = vf2;
            }
            if (!globalEnlargeVfirst || !globalEnlargeVlast)
            {
                // Handle(Geom_RectangularTrimmedSurface)::DownCast (S)->SetTrim( U1, U2, V1, V2 );
                s = new TrimmedSurface(bs, U1, U2, V1, V2);
            }
            else
            {
                s = bs;
            }
            surfaceChange = true;
        }
        else if (straight is not null && ((s.GetType() == typeof(global::Kerf.Geometry.OffsetSurface) && straight.Any) || StraightAnalytic(s, straight)))
        {
            // Kerf (decision 2893): the offset face itself, or an analytic face curved across a bound where it meets another
            // face, carried on straight (the offset of a basis carried on straight is straight only where that is developable)
            surfaceChange = ExtendAllStraight(ref s, ref isV1degen, ref isV2degen, uf1, uf2, vf1, vf2, coeff, globalEnlargeU,
                                              globalEnlargeVfirst, globalEnlargeVlast, lenBeforeUfirst, lenAfterUlast,
                                              lenBeforeVfirst, lenAfterVlast, straight);
            s.ParameterBounds(out U1, out U2, out V1, out V2);
        }
        else if (s.GetType() == typeof(global::Kerf.Geometry.OffsetSurface))
        {
            Surface Surf = ((global::Kerf.Geometry.OffsetSurface)s).BasisSurface;
            surfaceChange = EnlargeGeometry(ref Surf,
                                            ref U1,
                                            ref U2,
                                            ref V1,
                                            ref V2,
                                            ref isV1degen,
                                            ref isV2degen,
                                            uf1,
                                            uf2,
                                            vf1,
                                            vf2,
                                            coeff,
                                            globalEnlargeU,
                                            globalEnlargeVfirst,
                                            globalEnlargeVlast,
                                            lenBeforeUfirst,
                                            lenAfterUlast,
                                            lenBeforeVfirst,
                                            lenAfterVlast);
            // Kerf: OCCT sets the basis surface of S in place, and S is the face's own (frozen) surface: the port
            // sets it on a copy, which S becomes (the face keeps its surface). Where the basis surface is unchanged,
            // OCCT's call changes nothing, and the port keeps S.
            if (!ReferenceEquals(Surf, ((global::Kerf.Geometry.OffsetSurface)s).BasisSurface))
            {
                s = ((global::Kerf.Geometry.OffsetSurface)s).WithBasisSurface(Surf);
            }
        }
        else if (s.GetType() == typeof(ExtrusionSurface) || s.GetType() == typeof(RevolutionSurface))
        {
            double du_first = 0.0, du_last = 0.0, dv_first = 0.0, dv_last = 0.0;
            Curve3D uiso, viso, uiso1, uiso2, viso1, viso2;
            bool enlargeU = globalEnlargeU, enlargeV = true;
            bool enlargeUfirst = enlargeU, enlargeUlast = enlargeU;
            bool enlargeVfirst = globalEnlargeVfirst, enlargeVlast = globalEnlargeVlast;
            s.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
            if (global::Kerf.Engine.Foundation.Precision.IsInfinite(u1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(u2))
            {
                du_first = du_last = uf2 - uf1;
                u1 = uf1 - du_first;
                u2 = uf2 + du_last;
                enlargeU = false;
            }
            else if (s.IsUClosed)
            {
                enlargeU = false;
            }
            else
            {
                viso = s.VIsoCurve(vf1);
                CurveAdaptor gac = new(viso);
                double du_default = AbscissaPoint.Length(gac) * coeff;
                du_first = (lenBeforeUfirst == -1) ? du_default : lenBeforeUfirst;
                du_last = (lenAfterUlast == -1) ? du_default : lenAfterUlast;
                uiso1 = s.UIsoCurve(uf1);
                uiso2 = s.UIsoCurve(uf2);
                if (Gabarit(uiso1) <= tolApex)
                {
                    enlargeUfirst = false;
                }
                if (Gabarit(uiso2) <= tolApex)
                {
                    enlargeUlast = false;
                }
            }
            if (global::Kerf.Engine.Foundation.Precision.IsInfinite(v1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(v2))
            {
                dv_first = dv_last = vf2 - vf1;
                v1 = vf1 - dv_first;
                v2 = vf2 + dv_last;
                enlargeV = false;
            }
            else if (s.IsVClosed)
            {
                enlargeV = false;
            }
            else
            {
                uiso = s.UIsoCurve(uf1);
                CurveAdaptor gac = new(uiso);
                double dv_default = AbscissaPoint.Length(gac) * coeff;
                dv_first = (lenBeforeVfirst == -1) ? dv_default : lenBeforeVfirst;
                dv_last = (lenAfterVlast == -1) ? dv_default : lenAfterVlast;
                viso1 = s.VIsoCurve(vf1);
                viso2 = s.VIsoCurve(vf2);
                if (Gabarit(viso1) <= tolApex)
                {
                    enlargeVfirst = false;
                    isV1degen = true;
                }
                if (Gabarit(viso2) <= tolApex)
                {
                    enlargeVlast = false;
                    isV2degen = true;
                }
            }
            Surface surf = new TrimmedSurface(s, u1, u2, v1, v2);
            if (straight is not null)
            {
                // Kerf (decision 2893): carried on straight, a line reaching its axis stops there
                dv_first = Min(dv_first, ShortOfTheAxis(s, false, false, vf1, uf1, uf2, vf1, vf2));
                dv_last = Min(dv_last, ShortOfTheAxis(s, false, true, vf2, uf1, uf2, vf1, vf2));
                du_first = Min(du_first, ShortOfTheAxis(s, true, false, uf1, uf1, uf2, vf1, vf2));
                du_last = Min(du_last, ShortOfTheAxis(s, true, true, uf2, uf1, uf2, vf1, vf2));
            }
            if (enlargeU)
            {
                if (enlargeUfirst && du_first != 0.0)
                {
                    Extend(ref surf, du_first, true, false, straight);
                }
                if (enlargeUlast && du_last != 0.0)
                {
                    Extend(ref surf, du_last, true, true, straight);
                }
            }
            if (enlargeV)
            {
                if (enlargeVfirst && dv_first != 0.0)
                {
                    Extend(ref surf, dv_first, false, false, straight);
                }
                if (enlargeVlast && dv_last != 0.0)
                {
                    Extend(ref surf, dv_last, false, true, straight);
                }
            }
            s = surf;
            if (straight is not null)
            {
                MarkPoles(s, ref isV1degen, ref isV2degen);
            }
            s.ParameterBounds(out U1, out U2, out V1, out V2);
            surfaceChange = true;
        }
        else if (s.GetType() == typeof(global::Kerf.Geometry.BezierSurface) || s.GetType() == typeof(global::Kerf.Geometry.BSplineSurface))
        {
            bool enlargeU = globalEnlargeU, enlargeV = true;
            bool enlargeUfirst = enlargeU, enlargeUlast = enlargeU;
            bool enlargeVfirst = globalEnlargeVfirst, enlargeVlast = globalEnlargeVlast;
            if (s.IsUClosed)
            {
                enlargeU = false;
            }
            if (s.IsVClosed)
            {
                enlargeV = false;
            }

            double duf = uf2 - uf1, dvf = vf2 - vf1;
            s.ParameterBounds(out double u1, out double u2, out double v1, out double v2);

            double du_first = 0.0, du_last = 0.0, dv_first = 0.0, dv_last = 0.0;
            Curve3D uiso1, uiso2, viso1, viso2;
            double gabarit_uiso1, gabarit_uiso2, gabarit_viso1, gabarit_viso2;

            uiso1 = s.UIsoCurve(u1);
            uiso2 = s.UIsoCurve(u2);
            viso1 = s.VIsoCurve(v1);
            viso2 = s.VIsoCurve(v2);
            gabarit_uiso1 = Gabarit(uiso1);
            gabarit_uiso2 = Gabarit(uiso2);
            gabarit_viso1 = Gabarit(viso1);
            gabarit_viso2 = Gabarit(viso2);
            if (gabarit_viso1 <= tolApex || gabarit_viso2 <= tolApex)
            {
                enlargeU = false;
            }
            if (gabarit_uiso1 <= tolApex || gabarit_uiso2 <= tolApex)
            {
                enlargeV = false;
            }

            CurveAdaptor gac = new();
            if (enlargeU)
            {
                gac.Load(viso1);
                double du_default = AbscissaPoint.Length(gac) * coeff;
                du_first = (lenBeforeUfirst == -1) ? du_default : lenBeforeUfirst;
                du_last = (lenAfterUlast == -1) ? du_default : lenAfterUlast;
                if (gabarit_uiso1 <= tolApex)
                {
                    enlargeUfirst = false;
                }
                if (gabarit_uiso2 <= tolApex)
                {
                    enlargeUlast = false;
                }
            }
            if (enlargeV)
            {
                gac.Load(uiso1);
                double dv_default = AbscissaPoint.Length(gac) * coeff;
                dv_first = (lenBeforeVfirst == -1) ? dv_default : lenBeforeVfirst;
                dv_last = (lenAfterVlast == -1) ? dv_default : lenAfterVlast;
                if (gabarit_viso1 <= tolApex)
                {
                    enlargeVfirst = false;
                    isV1degen = true;
                }
                if (gabarit_viso2 <= tolApex)
                {
                    enlargeVlast = false;
                    isV2degen = true;
                }
            }

            // Kerf: OCCT's ExtendSurfByLength changes a B-spline surface (here the face's own) in place; the
            // port's changes a copy (decision 245), so the face keeps its surface.
            Surface surf = s;
            if (straight is not null)
            {
                // Kerf (decision 2893): carried on straight, a line reaching its axis stops there
                dv_first = Min(dv_first, ShortOfTheAxis(s, false, false, vf1, uf1, uf2, vf1, vf2));
                dv_last = Min(dv_last, ShortOfTheAxis(s, false, true, vf2, uf1, uf2, vf1, vf2));
                du_first = Min(du_first, ShortOfTheAxis(s, true, false, uf1, uf1, uf2, vf1, vf2));
                du_last = Min(du_last, ShortOfTheAxis(s, true, true, uf2, uf1, uf2, vf1, vf2));
            }
            if (enlargeU)
            {
                if (enlargeUfirst && uf1 - u1 < duf && du_first != 0.0)
                {
                    Extend(ref surf, du_first, true, false, straight);
                }
                if (enlargeUlast && u2 - uf2 < duf && du_last != 0.0)
                {
                    Extend(ref surf, du_last, true, true, straight);
                }
            }
            if (enlargeV)
            {
                if (enlargeVfirst && vf1 - v1 < dvf && dv_first != 0.0)
                {
                    Extend(ref surf, dv_first, false, false, straight);
                }
                if (enlargeVlast && v2 - vf2 < dvf && dv_last != 0.0)
                {
                    Extend(ref surf, dv_last, false, true, straight);
                }
            }
            s = surf;
            if (straight is not null)
            {
                MarkPoles(s, ref isV1degen, ref isV2degen);
            }

            s.ParameterBounds(out U1, out U2, out V1, out V2);
            surfaceChange = true;
        }
        else
        {
            s.ParameterBounds(out double uu1, out double uu2, out double vv1, out double vv2);
            // Pas d extension au dela des bornes de la surface.
            U1 = Max(uu1, U1);
            V1 = Max(vv1, V1);
            U2 = Min(uu2, U2);
            V2 = Min(vv2, V2);
        }
        return surfaceChange;
    }

    // Kerf (decision 2893): the section edge as the exact iso of f1's or f2's surface (a B-spline or surface of revolution) its
    // curve on that face runs along, with the section's vertices and its curve on the other face projected; null where it
    // runs along no iso, or the iso isn't on the other face within a part in 1e7
    private static Edge? StraightSection(in Edge edge, in Face f1, in Face f2, SectionCurve bc)
    {
        Tool.Range(edge, out double first, out double last);
        foreach (var (face, other, pc) in new[] { (f1, f2, bc.Curve().FirstCurve2d()), (f2, f1, bc.Curve().SecondCurve2d()) })
        {
            if (pc is null)
            {
                continue;
            }
            Surface surface = Tool.Surface(face, out Placement placement)!;
            Surface basis = surface is TrimmedSurface t ? t.BasisSurface : surface;
            if (basis is not global::Kerf.Geometry.BSplineSurface && basis is not RevolutionSurface && basis is not global::Kerf.Geometry.OffsetSurface)
            {
                continue;
            }
            const int Samples = 9;
            var points = new Point2D[Samples];
            for (int k = 0; k < Samples; k++)
            {
                points[k] = pc.Value(first + (last - first) * k / (Samples - 1));
            }
            double spanU = points.Max(q => q.X) - points.Min(q => q.X), spanV = points.Max(q => q.Y) - points.Min(q => q.Y);
            bool alongU = spanV <= 1e-10 * (1 + Math.Abs(points[0].Y)) && spanU > 0;
            bool alongV = spanU <= 1e-10 * (1 + Math.Abs(points[0].X)) && spanV > 0;
            if (alongU == alongV)
            {
                continue;
            }
            double c = alongU ? points[0].Y : points[0].X;
            Curve3D? iso = basis is global::Kerf.Geometry.OffsetSurface os ? OffsetIso(os, alongU, c)
                : (alongU ? surface.VIsoCurve(c) : surface.UIsoCurve(c)) as global::Kerf.Geometry.BSplineCurve3D;
            if (iso is null)
            {
                continue;
            }
            Curve3D placed = placement.IsIdentity ? iso : (Curve3D)iso.Transformed(placement.Transform);
            double a1 = alongU ? points[0].X : points[0].Y, a2 = alongU ? points[^1].X : points[^1].Y;
            Exploration.Vertices(edge, out Vertex v1, out Vertex v2);
            if (a1 > a2)
            {
                (a1, a2) = (a2, a1);
                (v1, v2) = (v2, v1);
            }
            BrepBuilder b = new();
            Edge ne = new();
            b.MakeEdge(ref ne, placed, Tool.Tolerance(edge));
            b.Add(ne, v1.Oriented(Forward));
            b.Add(ne, v2.Oriented(Reversed));
            b.Range(ne, a1, a2);
            Curve2D line = alongU ? new LineCurve2D(new Point2D(0, c), new Direction2D(1, 0)) : new LineCurve2D(new Point2D(c, 0), new Direction2D(0, 1));
            b.UpdateEdge(ne, line, face, Tool.Tolerance(edge));
            AlgoTools2D.BuildPCurveForEdgeOnFace(ne, other);
            BrepLibrary.SameParameter(ne, global::Kerf.Engine.Foundation.Precision.Confusion());
            Point3D from = placed.Value(a1), to = placed.Value(a2);
            double size = Math.Max(1.0, from.DistanceTo(to));
            if (Tool.Tolerance(ne) <= Math.Max(Tool.Tolerance(edge), 1e-7 * size)
                && from.DistanceTo(Tool.Pnt(v1)) <= Tool.Tolerance(v1) + 1e-7 * size
                && to.DistanceTo(Tool.Pnt(v2)) <= Tool.Tolerance(v2) + 1e-7 * size)
            {
                return ne;
            }
        }
        return null;
    }

    // Kerf (decision 2898): the iso along u (alongU, at v = c) or v of an offset surface, exactly, where it is the offset of its
    // basis's iso in that iso's plane (an extrusion's section, a meridian): the basis's iso is a B-spline lying in a plane
    // and the surface's normal along it lies in that plane, so the offset's iso is that B-spline's offset curve (OCCT's
    // VIso and UIso approximate it, to 1e-6, and a section approximated along a C1 knot of the basis was 4.4e-5 out). Null
    // where it isn't so, checked against the surface's own points
    internal static Curve3D? OffsetIso(global::Kerf.Geometry.OffsetSurface os, bool alongU, double c)
    {
        Surface basis = os.BasisSurface;
        Curve3D? basisIso = alongU ? basis.VIsoCurve(c) : basis.UIsoCurve(c);
        if (basisIso is TrimmedCurve3D trimmed && trimmed.BasisCurve is global::Kerf.Geometry.BSplineCurve3D whole)
        {
            var segment = (global::Kerf.Geometry.BSplineCurve3D)whole.Copy();
            segment.Segment(trimmed.FirstParameter, trimmed.LastParameter);
            basisIso = segment;
        }
        if (basisIso is not global::Kerf.Geometry.BSplineCurve3D b)
        {
            return null;
        }
        double t1 = b.FirstParameter, t2 = b.LastParameter;
        // Not a closed iso: where it closes with a corner (a closed Bezier's ends, OCCT's bug5805_17) its offset doesn't close,
        // and the face's own edge there does
        if (b.Value(t1).DistanceTo(b.Value(t2)) <= 1e-7 * (1 + b.Value(t1).DistanceTo(b.Value(0.5 * (t1 + t2)))))
        {
            return null;
        }
        const int Samples = 17;
        var normals = new Vector3D[Samples];
        double size = 1.0;
        for (int k = 0; k < Samples; k++)
        {
            double t = t1 + (t2 - t1) * k / (Samples - 1);
            basis.D1(alongU ? t : c, alongU ? c : t, out Point3D p, out Vector3D du, out Vector3D dv);
            normals[k] = du.Cross(dv);
            size = Math.Max(size, Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z));
        }
        // The plane's normal: square to two of the normals that aren't parallel
        Vector3D? across = null;
        for (int k = 1; k < Samples && across is null; k++)
        {
            Vector3D x = normals[0].Cross(normals[k]);
            if (x.Magnitude > 1e-6 * normals[0].Magnitude * normals[k].Magnitude)
            {
                across = x / x.Magnitude;
            }
        }
        if (across is null)
        {
            return null;
        }
        foreach (double sign in new[] { 1.0, -1.0 })
        {
            Curve3D curve;
            try
            {
                curve = new OffsetCurve3D(b, os.Offset, new Direction3D(across.Value * sign));
            }
            catch (Exception caught) when (Refusal.IsFailure(caught))
            {
                return null;
            }
            bool same = true;
            for (int k = 0; k < Samples && same; k++)
            {
                double t = t1 + (t2 - t1) * (k + 0.37) / Samples;
                same = curve.Value(t).DistanceTo(os.Value(alongU ? t : c, alongU ? c : t)) <= 1e-10 * size;
            }
            if (!same)
            {
                continue;
            }
            // As a B-spline in the same parameter, to a part in 1e10 (C0 where the basis's speed jumps at its knots): an offset
            // curve's projection on a plane comes out as a 2D offset curve that checks as off its face
            foreach (Continuity order in new[] { Continuity.C1, Continuity.C0 })
            {
                var approx = new global::Kerf.Engine.Geometry.Conversion.ApproxCurve(new TrimmedCurve3D(curve, t1, t2), 1e-10 * size, order, 200, 14);
                if (approx.IsWithin && approx.Curve() is global::Kerf.Geometry.BSplineCurve3D spline
                    && Math.Abs(spline.FirstParameter - t1) <= 1e-12 * (1 + Math.Abs(t1)) && Math.Abs(spline.LastParameter - t2) <= 1e-12 * (1 + Math.Abs(t2)))
                {
                    return spline;
                }
            }
            return null;
        }
        return null;
    }

    // Kerf (decision 2893): ExtendSurfByLength (OCCT's continuation, keeping the surface's curvature), or, for a mitred
    // offset's faces, the straight continuation (the owner's decision 9)
    private static void Extend(ref Surface surf, double length, bool inU, bool after, StraightBounds? straight)
    {
        // Straight only past a bound where the face's offset parts from its neighbour's: elsewhere the continuation is never
        // read (the offsets overlap and meet within the faces), and OCCT's is kept
        if (straight is null || !(straight.At(inU, after) || (!inU && WholeTurn(surf))))
        {
            // Kerf (decision 2898): an offset surface (one carried on straight at another bound through its basis) is carried
            // on here as OCCT carries an offset face on, through its basis, as EnlargeGeometry does: OCCT's continuation of the
            // offset surface itself would first convert the whole of it to a B-spline, an approximation to 1e-4 unsaid (it
            // moved review 1's L5 6.2e-6, though this bound is never read)
            if (ExtendOffsetBasis(ref surf, length, inU, after))
            {
                return;
            }
            // (an offset surface on a basis carried on straight at another bound is bounded by its basis: trimmed to it)
            BoundedSurface bounded = surf as BoundedSurface ?? TrimmedToItsBounds(surf);
            global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfByLength(ref bounded, length, 1, inU, after);
            surf = bounded;
        }
        else
        {
            // (where it can't be carried on straight exactly, StraightNotExactException: the offset is refused, never carried on
            // round its own curve, by the engine called directly too: review 2's MUST 1)
            global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfStraight(ref surf, length, inU, after, straight.Tolerance);
        }
    }

    // An offset surface carried on past a bound as OCCT carries an offset face on: its basis, trimmed to its bounds, extended by
    // ExtendSurfByLength, offset again; false where surf isn't an offset surface
    private static bool ExtendOffsetBasis(ref Surface surf, double length, bool inU, bool after)
    {
        if ((surf is TrimmedSurface ts ? ts.BasisSurface : surf) is not global::Kerf.Geometry.OffsetSurface offset)
        {
            return false;
        }
        // (first straight through its basis, where that is exact: its basis keeps its degree and the offset is as cheap to
        // read as the base's, where OCCT's continuation raised a loft's degree and slowed its shell 1.5x, review 2's MUST 2)
        if (global::Kerf.Engine.Geometry.Library.GeomLib.TryExtendOffsetStraight(ref surf, length, inU, after))
        {
            return true;
        }
        surf.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        Surface inner = offset.BasisSurface is TrimmedSurface bt ? bt.BasisSurface : offset.BasisSurface;
        // (where the basis so carried on can't be offset, not C1 across the join, OCCT's continuation of the offset itself)
        try
        {
            BoundedSurface basis = new TrimmedSurface(inner, u1, u2, v1, v2);
            global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfByLength(ref basis, length, 1, inU, after);
            surf = offset.WithBasisSurface(basis);
            return true;
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return false;
        }
    }

    private static BoundedSurface TrimmedToItsBounds(Surface s)
    {
        s.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        return new TrimmedSurface(s, u1, u2, v1, v2);
    }

    // A whole turn of a surface (a surface of revolution, or trimmed to a whole period round): carried on along its meridian
    // as a surface of revolution at either end, as OCCT's continuation would approximate the turn as a B-spline, closed only
    // within its approximation
    private static bool WholeTurn(Surface s) => s is RevolutionSurface
        || (s is TrimmedSurface t && t.BasisSurface.IsUPeriodic && t is var tt && Bounds(tt) is var (u1, u2) && u2 - u1 >= t.BasisSurface.UPeriod * (1 - 1e-9));

    private static (double, double) Bounds(Surface s)
    {
        s.ParameterBounds(out double u1, out double u2, out _, out _);
        return (u1, u2);
    }

    // Kerf (decision 2893): whether an analytic face is carried on straight: curved across a bound of its parameters that
    // carries an edge where it meets another face (not tangent: a fillet keeps its own surface, which is all an offset
    // there reads)
    private static bool StraightAnalytic(Surface s, StraightBounds bounds) => s switch
    {
        CylindricalSurface or ConicalSurface => bounds.UFirst || bounds.ULast,
        SphericalSurface or ToroidalSurface => bounds.UFirst || bounds.ULast || bounds.VFirst || bounds.VLast,
        _ => false,
    };

    // Kerf (decision 2893): the face's surface over the face's parameters [uf1, uf2] x [vf1, vf2], carried on straight past
    // each bound it is enlarged at (not at a point), by the length given or the face's larger size there, and not across
    // the axis of a surface of revolution (a cone's, a sphere's or a torus's: the lines would cross there)
    private static bool ExtendAllStraight(ref Surface s, ref bool isV1degen, ref bool isV2degen, double uf1, double uf2,
                                          double vf1, double vf2, double coeff, bool enlargeU, bool enlargeVfirst,
                                          bool enlargeVlast, double lenBeforeUfirst, double lenAfterUlast,
                                          double lenBeforeVfirst, double lenAfterVlast, StraightBounds straight)
    {
        const double tolApex = 1.0e-5;
        double uMid = 0.5 * (uf1 + uf2), vMid = 0.5 * (vf1 + vf2);
        double acrossU = AbscissaPoint.Length(new CurveAdaptor(s.VIsoCurve(vMid), uf1, uf2));
        double acrossV = AbscissaPoint.Length(new CurveAdaptor(s.UIsoCurve(uMid), vf1, vf2));
        double size = Max(acrossU, acrossV);
        s.ParameterBounds(out double su1, out double su2, out double sv1, out double sv2);
        bool uWhole = (s.IsUPeriodic || s.IsUClosed) && uf2 - uf1 >= (s.IsUPeriodic ? s.UPeriod : su2 - su1) * (1 - 1e-9);
        bool vWhole = (s.IsVPeriodic || s.IsVClosed) && vf2 - vf1 >= (s.IsVPeriodic ? s.VPeriod : sv2 - sv1) * (1 - 1e-9);
        bool uFirst = enlargeU && !uWhole && Gabarit(new TrimmedCurve3D(s.UIsoCurve(uf1), vf1, vf2)) > tolApex;
        bool uLast = enlargeU && !uWhole && Gabarit(new TrimmedCurve3D(s.UIsoCurve(uf2), vf1, vf2)) > tolApex;
        enlargeVfirst &= !vWhole;
        enlargeVlast &= !vWhole;
        bool vFirstDegen = Gabarit(new TrimmedCurve3D(s.VIsoCurve(vf1), uf1, uf2)) <= tolApex;
        bool vLastDegen = Gabarit(new TrimmedCurve3D(s.VIsoCurve(vf2), uf1, uf2)) <= tolApex;
        isV1degen |= vFirstDegen;
        isV2degen |= vLastDegen;
        Surface original = s;
        // OCCT's length (a share of the face across), or, for a face narrow beside the offset, enough to reach the neighbour's
        // offset at the corner there: ten offsets, or, at a corner sharper than that reaches, d cot(α/2) past the edge for the
        // faces' interior angle α, taken twice over and an offset more for curvature; within the face's size. Not the face's
        // whole size, whose continuation, ten times longer on a loft cup's wall, made its offset surface's every evaluation
        // and integration slower (review 2's MUST 2); not ten offsets alone, short of a corner under 11.4° beside a short face
        // (review 3's SHOULD 1); and not less than ten offsets, which changed two of OCCT's corpus cases' continuations (an
        // ellipse's quarter revolved, C5 and F5) from built to refused
        double d = Math.Abs(straight.Offset);
        double Reach(bool inU, bool after) => straight.Corner(inU, after) is var c && double.IsFinite(c)
            ? Min(size, Max(10 * d, d * (2 * c + 1)))
            : Min(size, 10 * d);
        double Length(double given, bool inU, bool after, double at) =>
            Min(given == -1 ? Max(coeff * (inU ? acrossU : acrossV), straight.At(inU, after) ? Reach(inU, after) : 0) : given,
                ShortOfTheAxis(original, inU, after, at, uf1, uf2, vf1, vf2));
        Surface surf = new TrimmedSurface(original, uf1, uf2, vf1, vf2);
        // The bounds carried on straight first, so a surface curved round its axis is made a B-spline (or a whole turn a
        // surface of revolution) once; then the others, as OCCT carries them on
        var sides = new List<(bool InU, bool After, bool Wanted, double Given, double At)>
        {
            (true, false, uFirst, lenBeforeUfirst, uf1),
            (true, true, uLast, lenAfterUlast, uf2),
            (false, false, enlargeVfirst && !vFirstDegen, lenBeforeVfirst, vf1),
            (false, true, enlargeVlast && !vLastDegen, lenAfterVlast, vf2),
        };
        foreach (var side in sides.Where(x => x.Wanted).OrderBy(x => straight.At(x.InU, x.After) ? 0 : 1))
        {
            Extend(ref surf, Length(side.Given, side.InU, side.After, side.At), side.InU, side.After, straight);
        }
        s = surf;
        MarkPoles(s, ref isV1degen, ref isV2degen);
        return true;
    }

    // Kerf (decision 2893): a straight continuation that reaches its axis ends in a point there: a pole of the surface, made a
    // degenerate edge of the enlarged face, as the surface's own pole was
    private static void MarkPoles(Surface s, ref bool isV1degen, ref bool isV2degen)
    {
        const double tolApex = 1.0e-5;
        s.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(u1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(u2))
        {
            return;
        }
        if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(v1) && Gabarit(new TrimmedCurve3D(s.VIsoCurve(v1), u1, u2)) <= tolApex)
        {
            isV1degen = true;
        }
        if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(v2) && Gabarit(new TrimmedCurve3D(s.VIsoCurve(v2), u1, u2)) <= tolApex)
        {
            isV2degen = true;
        }
    }

    // How far the face's straight continuation past the bound at `at` may go: to where its first line reaches the axis of the
    // surface of revolution the face lies on (all of them at once for a surface of revolution: its tangent cone's apex,
    // where the continuation ends in a pole as the surface's own did), or no limit
    private static double ShortOfTheAxis(Surface s, bool inU, bool after, double at, double uf1, double uf2, double vf1, double vf2)
    {
        Surface basis = s is global::Kerf.Geometry.OffsetSurface o ? o.BasisSurface : s;
        Axis3D axis;
        switch (basis)
        {
            case ConicalSurface c:
                axis = c.Axis;
                break;
            case SphericalSurface sp:
                axis = sp.Axis;
                break;
            case ToroidalSurface t:
                axis = t.Axis;
                break;
            case RevolutionSurface r:
                axis = r.Axis;
                break;
            default:
                return double.MaxValue;
        }
        double limit = double.MaxValue;
        Vector3D a = new(axis.Direction);
        const int Rows = 9;
        for (int k = 0; k < Rows; k++)
        {
            double w = inU ? vf1 + (vf2 - vf1) * k / (Rows - 1) : uf1 + (uf2 - uf1) * k / (Rows - 1);
            s.D1(inU ? at : w, inU ? w : at, out Point3D p, out Vector3D du, out Vector3D dv);
            Vector3D t = inU ? du : dv;
            if (!(t.Magnitude > 0.0))
            {
                continue;
            }
            t /= t.Magnitude;
            if (!after)
            {
                t = -t;
            }
            Vector3D r = new(axis.Origin, p);
            r -= a * r.Dot(a);
            double radial = r.Magnitude;
            double towards = radial > 0.0 ? -t.Dot(r / radial) : 0.0;
            if (towards > 1e-12)
            {
                limit = Min(limit, radial / towards);
            }
        }
        return limit;
    }

    //=======================================================================
    // function : UpDatePCurve
    // purpose  :  Mise a jour des pcurves de F sur la surface de de BF.
    //            F and BF has to be FORWARD,
    //=======================================================================

    private static void UpdatePCurves(in Face F, in Face bf)
    {
        int i;
        BrepBuilder b = new();
        IndexedSet<Shape> emap = new(ShapeHasher.Instance);
        Curve2D? nullPCurve = null;

        Exploration.MapShapes(F, ShapeKind.Edge, emap);

        for (i = 1; i <= emap.Count; i++)
        {
            Edge ce = ShapeCasts.Edge(emap[i - 1]);
            ce.Orient(Forward);
            Curve2D? c2 = Tool.CurveOnSurface(ce, F, out double f, out double l);
            if (c2 is not null)
            {
                if (Tool.IsClosed(ce, F))
                {
                    ce.Reverse();
                    Curve2D? c2R = Tool.CurveOnSurface(ce, F, out f, out l);
                    b.UpdateEdge(ce, nullPCurve, nullPCurve, F, Tool.Tolerance(ce));
                    b.UpdateEdge(ce, c2, c2R, bf, Tool.Tolerance(ce));
                }
                else
                {
                    b.UpdateEdge(ce, nullPCurve, F, Tool.Tolerance(ce));
                    b.UpdateEdge(ce, c2, bf, Tool.Tolerance(ce));
                }

                b.Range(ce, f, l);
            }
        }
    }

    //=================================================================================================

    private static void CompactUVBounds(in Face f, out double uMin, out double uMax, out double vMin,
                                        out double vMax)
    {
        // Calcul serre pour que les bornes ne couvrent pas plus d une periode
        double n = 33;
        Box2d b = new();

        Explorer exp = new();
        for (exp.Init(f, ShapeKind.Edge); exp.More(); exp.Next())
        {
            Edge e = ShapeCasts.Edge(exp.Current());
            EdgeCurve2DAdaptor c = new(e, f);
            Tool.Range(e, out double u1, out double u2);
            Point2D p;
            double u = u1;
            double du = (u2 - u1) / (n - 1);
            for (int j = 1; j < n; j++)
            {
                c.D0(u, out p);
                u += du;
                b.Add(p);
            }
            c.D0(u2, out p);
            b.Add(p);
        }

        if (!b.IsVoid)
        {
            b.Get(out uMin, out vMin, out uMax, out vMax);
        }
        else
        {
            Tool.Surface(f)!.ParameterBounds(out uMin, out uMax, out vMin, out vMax);
        }
    }

    //=================================================================================================

    /// <summary>
    /// Kerf (decision 2895): whether carrying <paramref name="face"/> on past <paramref name="edge"/> as a mitred offset does
    /// (straight past the bounds of its parameters, along each iso's tangent there; its own surface within them) is its
    /// straight mitre: the face is flat, or straight across the edge (a cylinder's or cone's lines, a ruled face's), or the
    /// edge is an iso on a bound of the face's parameters and the iso across it is square to it there (so the face is carried
    /// on along its tangent square to the edge, which nothing in its parameters decides). At an opening's edge
    /// (<paramref name="atOpening"/>), not a surface of revolution carried on towards its axis there.
    /// </summary>
    public static bool CarriedOnStraight(in Face face, in Edge edge, bool atOpening = false)
    {
        Surface s = Tool.Surface(face, out _)!;
        Surface basis = s is TrimmedSurface t ? t.BasisSurface : s;
        if (basis is PlaneSurface)
        {
            return true;
        }
        Curve2D? pc = Tool.CurveOnSurface(edge, face, out double first, out double last);
        if (pc is null)
        {
            return true;
        }
        double uf1, uf2, vf1, vf2;
        if (s.IsUPeriodic || s.IsVPeriodic)
        {
            CompactUVBounds(face, out uf1, out uf2, out vf1, out vf2);
        }
        else
        {
            BrepTools.UVBounds(face, out uf1, out uf2, out vf1, out vf2);
        }
        const int Samples = 9;
        var uv = new Point2D[Samples];
        var du = new Vector3D[Samples];
        var dv = new Vector3D[Samples];
        bool straightU = true, straightV = true;
        var points = new Point3D[Samples];
        for (int k = 0; k < Samples; k++)
        {
            uv[k] = pc.Value(first + (last - first) * k / (Samples - 1));
            s.D2(uv[k].X, uv[k].Y, out points[k], out du[k], out dv[k], out Vector3D duu, out Vector3D dvv, out _);
            straightU &= Straight(du[k], duu);
            straightV &= Straight(dv[k], dvv);
        }
        double spanU = uv.Max(q => q.X) - uv.Min(q => q.X), spanV = uv.Max(q => q.Y) - uv.Min(q => q.Y);
        bool isoU = spanU <= 1e-9 * (1 + Math.Abs(uv[0].X)), isoV = spanV <= 1e-9 * (1 + Math.Abs(uv[0].Y));
        bool OnBound(double x, double b1, double b2, bool periodic, double period) =>
            Near(x, b1) || Near(x, b2)
            || (periodic && (Math.Abs(Math.IEEERemainder(x - b1, period)) <= 1e-9 * (1 + Math.Abs(b1))
                             || Math.Abs(Math.IEEERemainder(x - b2, period)) <= 1e-9 * (1 + Math.Abs(b2))));
        static bool Near(double x, double b) => Math.Abs(x - b) <= 1e-9 * (1 + Math.Abs(b));
        // Square: the iso across is square to the edge (the edge runs along the other iso)
        bool Square() => Enumerable.Range(0, Samples).All(k =>
            !(du[k].Magnitude > 0 && dv[k].Magnitude > 0) || Math.Abs(du[k].Dot(dv[k])) <= 1e-6 * du[k].Magnitude * dv[k].Magnitude);
        if (isoU && !isoV && OnBound(uv[0].X, uf1, uf2, s.IsUPeriodic, s.IsUPeriodic ? s.UPeriod : 0))
        {
            return straightU || (Square() && !(atOpening && TowardsItsAxis(du, Math.Abs(uv[0].X - uf2) < Math.Abs(uv[0].X - uf1))));
        }
        if (isoV && !isoU && OnBound(uv[0].Y, vf1, vf2, s.IsVPeriodic, s.IsVPeriodic ? s.VPeriod : 0))
        {
            return straightV || (Square() && !(atOpening && TowardsItsAxis(dv, Math.Abs(uv[0].Y - vf2) < Math.Abs(uv[0].Y - vf1))));
        }
        // Not on a bound: carried on along the face's own lines between the edge and the bound, so only where those are
        // straight and the edge crosses them
        return (straightV && Monotone(uv.Select(q => q.X)) && Ruled(basis, false))
               || (straightU && Monotone(uv.Select(q => q.Y)) && Ruled(basis, true));

        // A surface of revolution carried on past an opening's edge towards its axis (a bead's sphere above its equator, hollowed
        // inwards): its tangent cone, which the offset doesn't build there (decision 2895: the engine carries a wall on straight
        // only past the edges where faces part, and an opening's rim isn't one inwards; it built the sphere round itself, the
        // bead -1 2505.0673948 for the straight 2502.3466957), refused. Past an edge where faces part it is built, exactly
        bool TowardsItsAxis(Vector3D[] across, bool past)
        {
            Surface b = basis is global::Kerf.Geometry.OffsetSurface o ? o.BasisSurface : basis;
            b = b is TrimmedSurface bt ? bt.BasisSurface : b;
            Axis3D axis;
            switch (b)
            {
                case SphericalSurface sp:
                    axis = sp.Axis;
                    break;
                case ToroidalSurface to:
                    axis = to.Axis;
                    break;
                case RevolutionSurface rv when !SplineMeridian(rv):
                    axis = rv.Axis;
                    break;
                default:
                    return false;
            }
            Vector3D a = new(axis.Direction);
            for (int k = 0; k < Samples; k++)
            {
                Vector3D r = new(axis.Origin, points[k]);
                r -= a * r.Dot(a);
                if (!(r.Magnitude > 0) || !(across[k].Magnitude > 0))
                {
                    continue;
                }
                Vector3D outwards = across[k] * (past ? 1.0 : -1.0);
                if (-outwards.Dot(r) / (r.Magnitude * outwards.Magnitude) > 1e-9)
                {
                    return true;
                }
            }
            return false;
        }

        // A surface of revolution whose meridian is a spline is carried on towards its axis as a surface of revolution of its
        // meridian carried on, exactly (decision 2898)
        static bool SplineMeridian(RevolutionSurface r) =>
            (r.BasisCurve is TrimmedCurve3D t ? t.BasisCurve : r.BasisCurve) is global::Kerf.Geometry.BSplineCurve3D or global::Kerf.Geometry.BezierCurve3D;

        bool Straight(Vector3D d1, Vector3D d2) =>
            !(d1.Magnitude > 0) || d1.Cross(d2).Magnitude <= 1e-9 * d1.Magnitude * d1.Magnitude * d1.Magnitude;
        static bool Monotone(IEnumerable<double> xs)
        {
            double[] a = [.. xs];
            bool up = a.Zip(a.Skip(1)).All(p => p.Second > p.First), down = a.Zip(a.Skip(1)).All(p => p.Second < p.First);
            return up || down;
        }
        // The face's own surface is straight along that direction everywhere, not only at the edge
        static bool Ruled(Surface b, bool inU) => b switch
        {
            CylindricalSurface or ConicalSurface or ExtrusionSurface => !inU,
            global::Kerf.Geometry.BSplineSurface bs => (inU ? bs.UDegree : bs.VDegree) == 1,
            global::Kerf.Geometry.BezierSurface bz => (inU ? bz.UDegree : bz.VDegree) == 1,
            _ => false,
        };
    }

    /// <summary>
    /// Kerf (decision 2893): a mitred offset's faces are carried on straight past their bounds (the owner's decision 9), and
    /// these say at which bounds of its parameters a face meets another face at an edge that isn't tangent: where an
    /// analytic face (a cylinder or cone round its axis, a sphere, a torus) is curved across such a bound it is carried on
    /// straight there, as a B-spline, and elsewhere it keeps its own surface.
    /// </summary>
    public sealed record StraightBounds(bool UFirst, bool ULast, bool VFirst, bool VLast)
    {
        /// <summary>
        /// The offset's tolerance (decision 2898): a face carried on straight that has no exact B-spline is approximated within
        /// the confusion tolerance, else within this, said; nought: within the confusion tolerance only.
        /// </summary>
        public double Tolerance { get; init; }

        /// <summary>The offset's distance (decision 2898): how far a face carried on straight may need to reach, beyond OCCT's length.</summary>
        public double Offset { get; init; }

        /// <summary>
        /// The corners at the bounds (decision 2898), in the order U first, U last, V first, V last: how far past the bound,
        /// in offsets, the face must reach to meet its neighbour's offset (cot of half the faces' interior angle there, the
        /// most along the bound's edges; NaN where it couldn't be read; nought where no edge was read there).
        /// </summary>
        public double[] Corners { get; init; } = [double.NaN, double.NaN, double.NaN, double.NaN];

        /// <summary>Whether the bound after (or before) the face's parameters in U (or V) is carried on straight.</summary>
        public bool At(bool inU, bool after) => inU ? (after ? ULast : UFirst) : (after ? VLast : VFirst);

        /// <summary>The corner at the bound after (or before) the face's parameters in U (or V); see <see cref="Corners"/>.</summary>
        public double Corner(bool inU, bool after) => Corners[(inU ? 0 : 2) + (after ? 1 : 0)];

        /// <summary>Whether any bound is.</summary>
        public bool Any => UFirst || ULast || VFirst || VLast;
    }

    /// <summary>
    /// Kerf (decision 2893): the bounds of <paramref name="f"/>'s parameters (as <see cref="EnLargeFace"/> takes them) on
    /// which lies an edge of it that the analysis finds convex or concave, for <see cref="EnLargeFace"/>'s straight
    /// continuation.
    /// </summary>
    public static StraightBounds Straight(in Face f, Analyse analyse, double offset = 0, double tolerance = 0)
    {
        // Where the offset faces part: convex edges outwards, concave inwards (at the others they overlap, and meet within
        // the faces, so nothing need be carried on)
        TypeOfConcavity? parting = offset > 0 ? TypeOfConcavity.Convex : offset < 0 ? TypeOfConcavity.Concave : null;
        Surface s = Tool.Surface(f)!;
        double uf1, uf2, vf1, vf2;
        if (s.IsUPeriodic || s.IsVPeriodic)
        {
            CompactUVBounds(f, out uf1, out uf2, out vf1, out vf2);
        }
        else
        {
            BrepTools.UVBounds(f, out uf1, out uf2, out vf1, out vf2);
        }
        bool uFirst = false, uLast = false, vFirst = false, vLast = false;
        double[] corners = [0, 0, 0, 0];
        double tol = 1e3 * global::Kerf.Engine.Foundation.Precision.PConfusion();
        bool On(double x, double bound, bool periodic, double period) =>
            Math.Abs(x - bound) <= tol * (1 + Math.Abs(bound))
            || (periodic && Math.Abs(Math.IEEERemainder(x - bound, period)) <= tol * (1 + Math.Abs(bound)));
        for (Explorer explo = new(f, ShapeKind.Edge); explo.More(); explo.Next())
        {
            Edge e = ShapeCasts.Edge(explo.Current());
            if (Tool.Degenerated(e) || Tool.IsClosed(e, f))
            {
                continue;
            }
            // An edge the analysis didn't type (an opening's, where a wall meets the face left out) is met there too
            if (analyse.HasType(e) && analyse.Type(e) is var l
                && (l.IsEmpty() || l.First().Type() == TypeOfConcavity.Tangential || (parting is { } p && !l.Any(i => i.Type() == p))))
            {
                continue;
            }
            Curve2D? c = Tool.CurveOnSurface(e, f, out double first, out double last);
            if (c is null)
            {
                continue;
            }
            Point2D[] pts = [c.Value(first), c.Value(0.5 * (first + last)), c.Value(last)];
            bool onUFirst = pts.All(q => On(q.X, uf1, s.IsUPeriodic, s.IsUPeriodic ? s.UPeriod : 0));
            bool onULast = pts.All(q => On(q.X, uf2, s.IsUPeriodic, s.IsUPeriodic ? s.UPeriod : 0));
            bool onVFirst = pts.All(q => On(q.Y, vf1, s.IsVPeriodic, s.IsVPeriodic ? s.VPeriod : 0));
            bool onVLast = pts.All(q => On(q.Y, vf2, s.IsVPeriodic, s.IsVPeriodic ? s.VPeriod : 0));
            if (onUFirst || onULast || onVFirst || onVLast)
            {
                double corner = Corner(e, f, analyse);
                corners[0] = onUFirst ? Max(corners[0], corner) : corners[0];
                corners[1] = onULast ? Max(corners[1], corner) : corners[1];
                corners[2] = onVFirst ? Max(corners[2], corner) : corners[2];
                corners[3] = onVLast ? Max(corners[3], corner) : corners[3];
            }
            uFirst |= onUFirst;
            uLast |= onULast;
            vFirst |= onVFirst;
            vLast |= onVLast;
        }
        return new StraightBounds(uFirst, uLast, vFirst, vLast) { Tolerance = tolerance, Offset = offset, Corners = corners };
    }

    // Kerf (decision 2898): how far past an edge, in offsets, a face carried on straight must reach to meet its neighbour's
    // offset there: cot(α/2) for the faces' interior angle α at the edge (tan(φ/2) for the angle φ between their normals),
    // the most along the edge; NaN where the neighbour or the normals can't be read
    private static double Corner(in Edge e, in Face f, Analyse analyse)
    {
        if (!analyse.HasAncestor(e))
        {
            return double.NaN;
        }
        Face other = default;
        bool found = false;
        foreach (Shape a in analyse.Ancestors(e))
        {
            if (!a.IsSame(f))
            {
                other = ShapeCasts.Face(a);
                found = true;
            }
        }
        if (!found)
        {
            return double.NaN;
        }
        Surface s1 = Tool.Surface(f)!, s2 = Tool.Surface(other)!;
        Curve2D? c1 = Tool.CurveOnSurface(e, f, out double first, out double last);
        Curve2D? c2 = Tool.CurveOnSurface(e, other, out _, out _);
        if (c1 is null || c2 is null)
        {
            return double.NaN;
        }
        double most = 0;
        for (int k = 0; k <= 4; k++)
        {
            double t = first + (last - first) * (0.05 + 0.9 * k / 4);
            if (Normal(s1, c1.Value(t), f) is not { } n1 || Normal(s2, c2.Value(t), other) is not { } n2)
            {
                return double.NaN;
            }
            double cos = Math.Clamp(n1.Dot(n2), -1.0, 1.0);
            // tan(φ/2) = sqrt((1 - cos φ) / (1 + cos φ)), held to a thousand offsets for faces all but folded back
            most = Max(most, Math.Sqrt((1 - cos) / Max(1 + cos, 1e-6)));
        }
        return Min(most, 1e3);

        static Vector3D? Normal(Surface s, Point2D p, Face face)
        {
            s.D1(p.X, p.Y, out _, out Vector3D du, out Vector3D dv);
            Vector3D n = du.Cross(dv);
            if (!(n.Magnitude > 1e-12))
            {
                return null;
            }
            n = n.Normalized();
            return face.Orientation == Reversed ? n.Reversed() : n;
        }
    }

    /// <summary>
    /// Whether the surface of <paramref name="f"/> may be enlarged in U and at either end in V: not across the
    /// tangent (or degenerated) iso-line edges that bound the face.
    /// </summary>
    public static void CheckBounds(in Face f, Analyse analyse, out bool enlargeU,
                                   out bool enlargeVfirst, out bool enlargeVlast)
    {
        enlargeU = true;
        enlargeVfirst = true;
        enlargeVlast = true;

        int ubound = 0, vbound = 0;
        double ufirst = RealLast(), ulast = RealFirst();
        double vfirst = RealLast(), vlast = RealFirst();

        CompactUVBounds(f, out double uf1, out double uf2, out double vf1, out double vf2);

        Surface theSurf = Tool.Surface(f)!;
        if (theSurf.GetType() == typeof(TrimmedSurface))
        {
            theSurf = ((TrimmedSurface)theSurf).BasisSurface;
        }

        if (theSurf.GetType() == typeof(ExtrusionSurface)
            || theSurf.GetType() == typeof(RevolutionSurface)
            || theSurf.GetType() == typeof(global::Kerf.Geometry.BezierSurface) || theSurf.GetType() == typeof(global::Kerf.Geometry.BSplineSurface))
        {
            Explorer explo = new(f, ShapeKind.Edge);
            for (; explo.More(); explo.Next())
            {
                Edge edge = ShapeCasts.Edge(explo.Current());
                NCollection_List<OffsetInterval> l = analyse.Type(edge);
                if (!l.IsEmpty() || Tool.Degenerated(edge))
                {
                    // OCCT: L.First() on an empty list (a degenerated edge without intervals) is undefined in OCCT's
                    // release builds; the port throws Standard_NoSuchObject.
                    TypeOfConcavity ot = l.First().Type();
                    if (ot == TypeOfConcavity.Tangential || Tool.Degenerated(edge))
                    {
                        Curve2D curve = Tool.CurveOnSurface(edge, f, out double fpar, out double lpar)!;
                        if (curve.GetType() == typeof(TrimmedCurve2D))
                        {
                            curve = ((TrimmedCurve2D)curve).BasisCurve;
                        }

                        LineCurve2D? theLine = null;
                        if (curve.GetType() == typeof(LineCurve2D))
                        {
                            theLine = (LineCurve2D)curve;
                        }
                        else if (curve.GetType() == typeof(BezierCurve2D)
                                 || curve.GetType() == typeof(BSplineCurve2D))
                        {
                            // OCCT leaves these uninitialized (they are not read).
                            double newFpar = 0.0, newLpar = 0.0, deviation = 0.0;
                            theLine = CustomCurve2d.ConvertToLine2d(curve,
                                                                          fpar,
                                                                          lpar,
                                                                          global::Kerf.Engine.Foundation.Precision.Confusion(),
                                                                          ref newFpar,
                                                                          ref newLpar,
                                                                          ref deviation);
                        }

                        if (theLine is not null)
                        {
                            Direction2D theDir = theLine.Direction;
                            if (theDir.IsParallel(Constants.DX2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                            {
                                vbound++;
                                if (Tool.Degenerated(edge))
                                {
                                    if (Math.Abs(theLine.Origin.Y - vf1) <= global::Kerf.Engine.Foundation.Precision.Confusion())
                                    {
                                        enlargeVfirst = false;
                                    }
                                    else
                                    { // theLine->Location().Y() is near VF2
                                        enlargeVlast = false;
                                    }
                                }
                                else
                                {
                                    if (theLine.Origin.Y < vfirst)
                                    {
                                        vfirst = theLine.Origin.Y;
                                    }
                                    if (theLine.Origin.Y > vlast)
                                    {
                                        vlast = theLine.Origin.Y;
                                    }
                                }
                            }
                            else if (theDir.IsParallel(Constants.DY2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
                            {
                                ubound++;
                                if (theLine.Origin.X < ufirst)
                                {
                                    ufirst = theLine.Origin.X;
                                }
                                if (theLine.Origin.X > ulast)
                                {
                                    ulast = theLine.Origin.X;
                                }
                            }
                        }
                    }
                }
            }
        }

        if (ubound >= 2 || vbound >= 2)
        {
            if (ubound >= 2 && Math.Abs(uf1 - ufirst) <= global::Kerf.Engine.Foundation.Precision.Confusion()
                && Math.Abs(uf2 - ulast) <= global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                enlargeU = false;
            }
            if (vbound >= 2 && Math.Abs(vf1 - vfirst) <= global::Kerf.Engine.Foundation.Precision.Confusion()
                && Math.Abs(vf2 - vlast) <= global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                enlargeVfirst = false;
                enlargeVlast = false;
            }
        }
    }

    //=================================================================================================

    // Kerf: stands for OCCT's change in place of the surface theOld of the face F into theNew (see EnLargeFace):
    // F and the pcurves of its edges on theOld are put on theNew. Nothing is done where F or one of its edges is locked
    // (decision 1101): frozen with no working overlay here to take the write (a caller's face outside an operation
    // keeps its surface). Inside the offset's overlay a caller's face is changed as OCCT changes it, on its working
    // copy (OCC5805's thick solid, unit 10H5).
    private static void PutSurfaceInPlace(in Face f, Surface old, Surface theNew, in Placement l)
    {
        if (WorkingOverlay.IsLocked(f.TShape()!))
        {
            return;
        }
        IndexedSet<Shape> edges = new(ShapeHasher.Instance);
        Exploration.MapShapes(f, ShapeKind.Edge, edges);
        for (int i = 0; i < edges.Count; i++)
        {
            if (WorkingOverlay.IsLocked(edges[i].TShape()!))
            {
                return;
            }
        }
        BrepBuilder b = new();
        b.UpdateFace(f, theNew, l, Tool.Tolerance(f));
        for (int i = 0; i < edges.Count; i++)
        {
            Edge e = ShapeCasts.Edge(edges[i]);
            Placement loc = l.LeftDivided(e.Placement);
            BrepTEdge te = (BrepTEdge)e.TShape()!;
            for (NCollection_List<CurveRepresentation>.Iterator it = new(te.ChangeCurves()); it.More(); it.Next())
            {
                if (it.Value() is CurveOnSurfaceRepresentation cos && cos.IsCurveOnSurface(old, loc))
                {
                    cos.ReplaceSurface(theNew);
                }
            }
            te.Modified(true);
        }
    }

    // The surface under any trims and offsets: what EnlargeGeometry carries on, and whose closedness it reads (decision 3689)
    private static Surface DeepestBasis(Surface s)
    {
        while (true)
        {
            if (s is TrimmedSurface trimmed)
            {
                s = trimmed.BasisSurface;
            }
            else if (s is global::Kerf.Geometry.OffsetSurface offset)
            {
                s = offset.BasisSurface;
            }
            else
            {
                return s;
            }
        }
    }

    /// <summary>
    /// Makes in <paramref name="nf"/> a face on the surface of <paramref name="f"/> enlarged (or, if
    /// <paramref name="changeGeom"/> is false, on the surface itself, within its bounds). True if the surface was
    /// changed; then with <paramref name="upDatePCurve"/> the pcurves of F's edges move onto the new surface, which F
    /// receives. <paramref name="enlargeU"/>, <paramref name="enlargeVfirst"/> and <paramref name="enlargeVlast"/>
    /// allow or forbid the enlargement in U and at either end in V. With <paramref name="extensionMode"/> 1,
    /// potentially infinite surfaces are extended by the largest value and bounded ones by 25%; with 2, infinite
    /// surfaces by 10 times the face's size, bounded ones by 100%. The lengths, where not -1, set the enlargement at
    /// each side.
    /// </summary>
    public static bool EnLargeFace(in Face f, ref Face nf, bool changeGeom, bool upDatePCurve = false,
                                   bool enlargeU = true, bool enlargeVfirst = true, bool enlargeVlast = true,
                                   int extensionMode = 1, double lenBeforeUfirst = -1.0,
                                   double lenAfterUlast = -1.0, double lenBeforeVfirst = -1.0,
                                   double lenAfterVlast = -1.0, StraightBounds? straight = null)
    {
        bool canExtentSurface = changeGeom;
        bool updatePCurve = upDatePCurve;
        bool theEnlargeU = enlargeU;
        bool theEnlargeVfirst = enlargeVfirst;
        bool theEnlargeVlast = enlargeVlast;
        // Kerf (decision 2893): a face that closes on itself across a seam is never carried on across it. OCCT's
        // continuation of a whole turn (a surface approximated as a B-spline, closed only within its approximation)
        // runs on round the same turn; a straight one would leave it, and the face would no longer close.
        // Kerf (decision 3689): nor, carried on as OCCT carries it, where the seam is the face's but its surface doesn't
        // read closed (IsUClosed: a B-spline's end rows equal to 1e-7 and their weights to the last place, so a rational
        // one closed with its end rows' weights in another ratio, as a loft joined round its loop, or one closed only to
        // its edges' tolerance, as files bring). OCCT carries such a face on past its seam at both ends, and the enlarged
        // face overlaps itself there: its sections with its neighbours run through the overlap, and the shell came out
        // with crossing wires, a cap left out, or (outwards) the wrong solid. A surface that reads closed isn't carried on
        // round anyway (EnlargeGeometry), so nothing else changes
        BrepTools.DetectClosedness(f, out bool seamU, out bool seamV);
        if (straight is not null)
        {
            theEnlargeU &= !seamU;
            theEnlargeVfirst &= !seamV;
            theEnlargeVlast &= !seamV;
        }
        else if (seamU || seamV)
        {
            Surface basis = DeepestBasis(Tool.Surface(f, out _)!);
            theEnlargeU &= !(seamU && !basis.IsUPeriodic && !basis.IsUClosed);
            bool acrossV = seamV && !basis.IsVPeriodic && !basis.IsVClosed;
            theEnlargeVfirst &= !acrossV;
            theEnlargeVlast &= !acrossV;
        }

        //---------------------------
        // extension de la geometrie.
        //---------------------------
        Surface s = Tool.Surface(f, out Placement l)!;
        double uu1, vv1, uu2, vv2;
        bool uperiodic = false, vperiodic = false;
        bool isVV1degen = false, isVV2degen = false;
        double uf1, vf1, uf2, vf2;
        bool surfaceChange = false;

        if (s.IsUPeriodic || s.IsVPeriodic)
        {
            // Calcul serre pour que les bornes ne couvre pas plus d une periode
            CompactUVBounds(f, out uf1, out uf2, out vf1, out vf2);
        }
        else
        {
            BrepTools.UVBounds(f, out uf1, out uf2, out vf1, out vf2);
        }

        s.ParameterBounds(out double us1, out double us2, out double vs1, out double vs2);
        if (straight is not null)
        {
            // Kerf (decision 2893): a face whose curves' box isn't read (an edge of no extent at a pole carried on to its
            // axis) is bounded by its surface where that is bounded; not in a periodic direction, where the face's range
            // may run across the surface's seam (review 1's SHOULD 6: a cylinder's quarter centred on its seam was cut in half)
            if (!s.IsUPeriodic)
            {
                (uf1, uf2) = (Max(uf1, us1), Min(uf2, us2));
            }
            if (!s.IsVPeriodic)
            {
                (vf1, vf2) = (Max(vf1, vs1), Min(vf2, vs2));
            }
        }
        double coeff;
        if (extensionMode == 1)
        {
            uu1 = vv1 = -TheInfini;
            uu2 = vv2 = TheInfini;
            coeff = 0.25;
        }
        else
        {
            double faceDU = uf2 - uf1;
            double faceDV = vf2 - vf1;
            uu1 = uf1 - 10 * faceDU;
            uu2 = uf2 + 10 * faceDU;
            vv1 = vf1 - 10 * faceDV;
            vv2 = vf2 + 10 * faceDV;
            coeff = 1.0;
        }

        Surface faceSurface = s;
        if (canExtentSurface)
        {
            surfaceChange = EnlargeGeometry(ref s,
                                            ref uu1,
                                            ref uu2,
                                            ref vv1,
                                            ref vv2,
                                            ref isVV1degen,
                                            ref isVV2degen,
                                            uf1,
                                            uf2,
                                            vf1,
                                            vf2,
                                            coeff,
                                            theEnlargeU,
                                            theEnlargeVfirst,
                                            theEnlargeVlast,
                                            lenBeforeUfirst,
                                            lenAfterUlast,
                                            lenBeforeVfirst,
                                            lenAfterVlast,
                                            straight);
            // Kerf: on an offset surface OCCT sets the enlarged basis on the face's own surface in place, so F lies
            // on the enlarged surface from then on (its bounds grow; ExtentEdge and the callers read them). The port's
            // EnlargeGeometry gives a copy: on a working face it is put on F and its pcurves (decision 1101).
            if (faceSurface is global::Kerf.Geometry.OffsetSurface && s is global::Kerf.Geometry.OffsetSurface && !ReferenceEquals(s, faceSurface))
            {
                PutSurfaceInPlace(f, faceSurface, s, l);
            }
        }
        else
        {
            uu1 = Max(us1, uu1);
            uu2 = Min(uu2, us2);
            vv1 = Max(vs1, vv1);
            vv2 = Min(vs2, vv2);
        }

        if (s.IsUPeriodic)
        {
            uperiodic = true;
            double period = s.UPeriod;
            double delta = period - (uf2 - uf1);
            double alpha = 0.1;
            uu1 = uf1 - alpha * delta;
            uu2 = uf2 + alpha * delta;
            if ((uu2 - uu1) > period)
            {
                uu2 = uu1 + period;
            }
        }
        if (s.IsVPeriodic)
        {
            vperiodic = true;
            double period = s.VPeriod;
            double delta = period - (vf2 - vf1);
            double alpha = 0.1;
            vv1 = vf1 - alpha * delta;
            vv2 = vf2 + alpha * delta;
            if ((vv2 - vv1) > period)
            {
                vv2 = vv1 + period;
            }
        }

        // Special treatment for conical surfaces
        Surface theSurf = s;
        if (s.GetType() == typeof(TrimmedSurface))
        {
            theSurf = ((TrimmedSurface)s).BasisSurface;
        }
        if (theSurf.GetType() == typeof(ConicalSurface))
        {
            ConicalSurface conicalS = (ConicalSurface)theSurf;
            Cone3D theCone = conicalS.Cone;
            Point3D theApex = theCone.Apex;
            global::Kerf.Engine.Geometry.ElSLib.Parameters(theCone, theApex, out double uapex, out double vapex);
            if (vv1 < vapex && vapex < vv2)
            {
                // consider that VF1 and VF2 are on the same side from apex
                double tolApex = 1.0e-5;
                if (vapex - vf1 >= tolApex || vapex - vf2 >= tolApex)
                { // if (VF1 < Vapex || VF2 < Vapex)
                    vv2 = vapex;
                }
                else
                {
                    vv1 = vapex;
                }
            }
        }

        if (!theEnlargeU)
        {
            uu1 = uf1;
            uu2 = uf2;
        }
        if (!theEnlargeVfirst)
        {
            vv1 = vf1;
        }
        if (!theEnlargeVlast)
        {
            vv2 = vf2;
        }

        // Detect closedness in U and V directions
        BrepTools.DetectClosedness(f, out bool uclosed, out bool vclosed);
        if (uclosed && !uperiodic && (lenBeforeUfirst != 0.0 || lenAfterUlast != 0.0))
        {
            uclosed = false;
        }
        if (vclosed && !vperiodic && (lenBeforeVfirst != 0.0 && lenAfterVlast != 0.0))
        {
            vclosed = false;
        }

        MakeFace(s, uu1, uu2, vv1, vv2, uclosed, vclosed, isVV1degen, isVV2degen, ref nf);
        nf.Location(l);
        nf = ShapeCasts.Face(Kerf.Construction.LocalFrame.Settled(nf)); // Kerf (decision 87707): the place of the surface within the face isn't the face's
        /*
          if (S->DynamicType() == STANDARD_TYPE(Geom_RectangularTrimmedSurface)) {
            BRep_Builder B;
            //----------------------------------------------------------------
            // utile pour les bouchons on ne doit pas changer leur geometrie.
            // (Ce que fait BRepLib_MakeFace si S est restreinte).
            // On remet S et on update les pcurves.
            //----------------------------------------------------------------
            ...
          }
        */
        if (surfaceChange && updatePCurve)
        {
            Shape localFace = f.Oriented(Forward);
            UpdatePCurves(ShapeCasts.Face(localFace), nf);
            // UpdatePCurves(TopoDS::Face(F.Oriented(TopAbs_FORWARD)),BF);
            BrepBuilder bb = new();
            bb.UpdateFace(f, s, l, Tool.Tolerance(f));
        }

        nf.Orient(f.Orientation);
        return surfaceChange;
    }

    //=================================================================================================

    private static bool TryParameter(in Edge oe, in Vertex v, in Edge ne, double tolConf)
    {
        EdgeCurveAdaptor oc = new(oe);
        EdgeCurveAdaptor nc = new(ne);
        double of = oc.FirstParameter();
        double ol = oc.LastParameter();
        double nf = nc.FirstParameter();
        double nl = nc.LastParameter();
        double u = 0.0;
        Point3D p = Tool.Pnt(v);
        bool ok = false;

        if (p.DistanceTo(oc.Value(of)) < tolConf)
        {
            if (of > nf && of < nl && p.DistanceTo(nc.Value(of)) < tolConf)
            {
                ok = true;
                u = of;
            }
        }
        if (p.DistanceTo(oc.Value(ol)) < tolConf)
        {
            if (ol > nf && ol < nl && p.DistanceTo(nc.Value(ol)) < tolConf)
            {
                ok = true;
                u = ol;
            }
        }
        if (ok)
        {
            BrepBuilder b = new();
            Shape localShape = ne.Oriented(Forward);
            Edge ee = ShapeCasts.Edge(localShape);
            //    TopoDS_Edge EE = TopoDS::Edge(NE.Oriented(TopAbs_FORWARD));
            localShape = v.Oriented(Internal);
            b.UpdateVertex(ShapeCasts.Vertex(localShape), u, ne, Tool.Tolerance(ne));
            //    B.UpdateVertex(TopoDS::Vertex(V.Oriented(TopAbs_INTERNAL)),
            //		   U,NE,BRep_Tool::Tolerance(NE));
        }
        return ok;
    }

    //=================================================================================================

    /// <summary>
    /// Stores in <paramref name="mve"/>, for each vertex of <paramref name="s"/>, the edges of S incident to it (each
    /// edge once per vertex).
    /// </summary>
    public static void MapVertexEdges(in Shape s,
                                      Dictionary<Shape, NCollection_List<Shape>> mve)
    {
        Explorer exp = new();
        exp.Init(s.Oriented(Forward), ShapeKind.Edge);
        HashSet<Shape> dejaVu = new(ShapeHasher.Instance);
        for (; exp.More(); exp.Next())
        {
            Edge e = ShapeCasts.Edge(exp.Current());
            if (dejaVu.Add(e))
            {
                Exploration.Vertices(e, out Vertex v1, out Vertex v2);
                if (!mve.ContainsKey(v1))
                {
                    NCollection_List<Shape> empty = new();
                    mve[v1] = empty;
                }
                mve.GetValue(v1).Append(e);
                if (!v1.IsSame(v2))
                {
                    if (!mve.ContainsKey(v2))
                    {
                        NCollection_List<Shape> empty = new();
                        mve[v2] = empty;
                    }
                    mve.GetValue(v2).Append(e);
                }
            }
        }
    }

    //=================================================================================================

    /// <summary>
    /// Through the wire explorer, stores in <paramref name="nOnV1"/>, for an edge of <paramref name="w"/>, its
    /// neighbouring edge at its first vertex, and in <paramref name="nOnV2"/> its neighbour at its last vertex.
    /// </summary>
    public static void BuildNeighbour(in Wire w, in Face f,
                                      Dictionary<Shape, Shape> nOnV1,
                                      Dictionary<Shape, Shape> nOnV2)
    {
        Vertex v1, v2, vp1, vp2, fv1, fv2;
        Edge curE, firstE, precE;
        WireExplorer wexp = new();

        Shape localFace = f.Oriented(Forward);
        Shape localWire = w.Oriented(Forward);
        wexp.Init(ShapeCasts.Wire(localWire), ShapeCasts.Face(localFace));
        //  wexp.Init(TopoDS::Wire(W.Oriented(TopAbs_FORWARD)),
        //	    TopoDS::Face(F.Oriented(TopAbs_FORWARD)));
        curE = firstE = precE = wexp.Current();
        Exploration.Vertices(curE, out v1, out v2);
        fv1 = vp1 = v1;
        fv2 = vp2 = v2;
        wexp.Next();
        while (wexp.More())
        {
            curE = wexp.Current();
            Exploration.Vertices(curE, out v1, out v2);
            if (v1.IsSame(vp1))
            {
                nOnV1[precE] = curE;
                nOnV1[curE] = precE;
            }
            if (v1.IsSame(vp2))
            {
                nOnV2[precE] = curE;
                nOnV1[curE] = precE;
            }
            if (v2.IsSame(vp1))
            {
                nOnV1[precE] = curE;
                nOnV2[curE] = precE;
            }
            if (v2.IsSame(vp2))
            {
                nOnV2[precE] = curE;
                nOnV2[curE] = precE;
            }
            precE = curE;
            vp1 = v1;
            vp2 = v2;
            wexp.Next();
        }
        if (v1.IsSame(fv1))
        {
            nOnV1[firstE] = curE;
            nOnV1[curE] = firstE;
        }
        if (v1.IsSame(fv2))
        {
            nOnV2[firstE] = curE;
            nOnV1[curE] = firstE;
        }
        if (v2.IsSame(fv1))
        {
            nOnV1[firstE] = curE;
            nOnV2[curE] = firstE;
        }
        if (v2.IsSame(fv2))
        {
            nOnV2[firstE] = curE;
            nOnV2[curE] = firstE;
        }
    }

    //=================================================================================================

    /// <summary>
    /// Makes in <paramref name="nf"/> the face <paramref name="F"/> extended: its edges bound in
    /// <paramref name="toBuild"/> to a face are replaced by their sections with that face, their neighbours extended;
    /// <paramref name="constShapes"/> gives the edges and vertices to keep, and receives the new ones.
    /// </summary>
    public static void ExtentFace(in Face F, Dictionary<Shape, Shape> constShapes,
                                  Dictionary<Shape, Shape> toBuild, Containment side,
                                  double tolConf, ref Face nf, bool outwards = false)
    {
        Explorer exp = new(), exp2 = new();
        Dictionary<Shape, Shape> build = new(ShapeHasher.Instance);
        Dictionary<Shape, Shape> extent = new(ShapeHasher.Instance);
        Edge ne = new();
        BrepBuilder b = new();
        Face ef = new();

        // Construction de la boite englobante de la face a etendre et des bouchons pour
        // limiter les extensions.
        // Bnd_Box ContextBox;
        // BRepBndLib::Add(F,B);
        // TopTools_DataMapIteratorOfDataMapOfShape itTB(ToBuild);
        // for (; itTB.More(); itTB.Next()) {
        // BRepBndLib::Add(TopBuild.Value(), ContextBox);
        //}

        bool surfaceChange;
        surfaceChange = EnLargeFace(F, ref ef, true);

        Shape localShape = ef.EmptyCopied();
        nf = ShapeCasts.Face(localShape);
        //  NF = TopoDS::Face(EF.EmptyCopied());
        nf.Orient(Forward);

        if (surfaceChange)
        {
            //------------------------------------------------
            // Mise a jour des pcurves sur la surface de base.
            //------------------------------------------------
            Face fforward = F;
            fforward.Orient(Forward);
            IndexedSet<Shape> emap = new(ShapeHasher.Instance);
            Exploration.MapShapes(fforward, ShapeKind.Edge, emap);
            double f, l;
            for (int i = 0; i < emap.Count; i++)
            {
                Edge ce = ShapeCasts.Edge(emap[i]);
                ce.Orient(Forward);
                Edge ecs = new(); // patch
                Curve2D? c2 = Tool.CurveOnSurface(ce, fforward, out f, out l);
                if (c2 is not null)
                {
                    if (constShapes.ContainsKey(ce))
                    {
                        ecs = ShapeCasts.Edge(constShapes.GetValue(ce));
                        Tool.Range(ecs, out f, out l);
                    }
                    if (Tool.IsClosed(ce, fforward))
                    {
                        Shape localShapeReversedCE = ce.Reversed();
                        Curve2D? c2R = Tool.CurveOnSurface(ShapeCasts.Edge(localShapeReversedCE), fforward,
                                                                     out f, out l);
                        //	  occ::handle<Geom2d_Curve> C2R =
                        //	    BRep_Tool::CurveOnSurface(TopoDS::Edge(CE.Reversed()),F,f,l);
                        b.UpdateEdge(ce, c2, c2R, ef, Tool.Tolerance(ce));
                        if (!ecs.IsDefault)
                        {
                            b.UpdateEdge(ecs, c2, c2R, ef, Tool.Tolerance(ce));
                        }
                    }
                    else
                    {
                        b.UpdateEdge(ce, c2, ef, Tool.Tolerance(ce));
                        if (!ecs.IsDefault)
                        {
                            b.UpdateEdge(ecs, c2, ef, Tool.Tolerance(ce));
                        }
                    }
                    b.Range(ce, f, l);
                    if (!ecs.IsDefault)
                    {
                        b.Range(ecs, f, l);
                    }
                }
            }
        }

        for (exp.Init(F.Oriented(Forward), ShapeKind.Wire); exp.More(); exp.Next())
        {
            Wire w = ShapeCasts.Wire(exp.Current());
            Dictionary<Shape, NCollection_List<Shape>> mve = new(ShapeHasher.Instance); // Vertex -> Edges incidentes.
            Dictionary<Shape, Shape> nOnV1 = new(ShapeHasher.Instance);
            Dictionary<Shape, Shape> nOnV2 = new(ShapeHasher.Instance);

            MapVertexEdges(w, mve);
            BuildNeighbour(w, F, nOnV1, nOnV2);

            NCollection_List<Shape> lInt1 = new(), lInt2 = new();
            Face stopFace = new();
            //------------------------------------------------
            // Construction edges
            //------------------------------------------------
            for (exp2.Init(w.Oriented(Forward), ShapeKind.Edge); exp2.More(); exp2.Next())
            {
                Edge e = ShapeCasts.Edge(exp2.Current());
                if (constShapes.ContainsKey(e))
                {
                    toBuild.Remove(e);
                }
                if (toBuild.ContainsKey(e))
                {
                    NCollection_List<Shape> loe = new();
                    loe.Append(e);
                    if (TryProject(ShapeCasts.Face(toBuild.GetValue(e)), ef, loe, lInt2, lInt1, side, tolConf) && !lInt1.IsEmpty())
                    {
                        toBuild.Remove(e);
                    }
                }
            }

            for (exp2.Init(w.Oriented(Forward), ShapeKind.Edge); exp2.More(); exp2.Next())
            {
                Edge e = ShapeCasts.Edge(exp2.Current());
                if (constShapes.ContainsKey(e))
                {
                    toBuild.Remove(e);
                }
                if (toBuild.ContainsKey(e))
                {
                    Face cap = ShapeCasts.Face(toBuild.GetValue(e));
                    EnLargeFace(cap, ref stopFace, false);
                    Face nullFace = new();
                    Inter3D(ef, stopFace, lInt1, lInt2, side, e, nullFace, nullFace, cap: outwards ? cap : default);
                    // No intersection, it may happen for example for a chosen (non-offsetted) planar face and
                    // its neighbour offsetted cylindrical face, if the offset is directed so that
                    // the radius of the cylinder becomes smaller.
                    if (lInt1.IsEmpty())
                    {
                        continue;
                    }
                    if (lInt1.Extent() > 1)
                    {
                        // l intersection est en plusieurs edges (franchissement de couture)
                        SelectEdge(e, lInt1);
                    }
                    ne = ShapeCasts.Edge(lInt1.First());
                    BrepTEdge te = (BrepTEdge)ne.TShape()!;
                    te.Tolerance(te.Tolerance() * 10.0); //????
                    if (ne.Orientation == e.Orientation)
                    {
                        build[e] = ne.Oriented(Forward);
                    }
                    else
                    {
                        build[e] = ne.Oriented(Reversed);
                    }
                    Edge eOnV1 = ShapeCasts.Edge(nOnV1.GetValue(e));
                    if (!toBuild.ContainsKey(eOnV1) && !constShapes.ContainsKey(eOnV1) && !build.ContainsKey(eOnV1))
                    {
                        ExtentEdge(F, ef, eOnV1, out ne);
                        build[eOnV1] = ne.Oriented(Forward);
                    }
                    Edge eOnV2 = ShapeCasts.Edge(nOnV2.GetValue(e));
                    if (!toBuild.ContainsKey(eOnV2) && !constShapes.ContainsKey(eOnV2) && !build.ContainsKey(eOnV2))
                    {
                        ExtentEdge(F, ef, eOnV2, out ne);
                        build[eOnV2] = ne.Oriented(Forward);
                    }
                }
            }

            //------------------------------------------------
            // Construction Vertex.
            //------------------------------------------------
            NCollection_List<Shape> lv = new();
            double f, l;
            Vertex v1, v2;

            for (exp2.Init(w.Oriented(Forward), ShapeKind.Edge); exp2.More(); exp2.Next())
            {
                Edge e = ShapeCasts.Edge(exp2.Current());
                Exploration.Vertices(e, out v1, out v2);
                Tool.Range(e, out f, out l);
                Vertex v = new();
                if (build.ContainsKey(e))
                {
                    Edge neOnV1 = ShapeCasts.Edge(nOnV1.GetValue(e));
                    if (build.ContainsKey(neOnV1) && (toBuild.ContainsKey(e) || toBuild.ContainsKey(neOnV1)))
                    {
                        if (e.IsSame(neOnV1))
                        {
                            v = Exploration.FirstVertex(ShapeCasts.Edge(build.GetValue(e)));
                        }
                        else
                        {
                            //---------------
                            // intersection.
                            //---------------
                            if (!build.ContainsKey(v1))
                            {
                                Inter2d(ef, ShapeCasts.Edge(build.GetValue(e)), ShapeCasts.Edge(build.GetValue(neOnV1)), lv,
                                        /*TolConf*/ global::Kerf.Engine.Foundation.Precision.Confusion());

                                if (!lv.IsEmpty())
                                {
                                    if (build.GetValue(e).Orientation == Forward)
                                    {
                                        v = ShapeCasts.Vertex(lv.First());
                                    }
                                    else
                                    {
                                        v = ShapeCasts.Vertex(lv.Last());
                                    }
                                }
                                else
                                {
                                    return;
                                }
                            }
                            else
                            {
                                v = ShapeCasts.Vertex(build.GetValue(v1));
                                if (mve.GetValue(v1).Extent() > 2)
                                {
                                    v.Orient(Forward);
                                    if (build.GetValue(e).Orientation == Reversed)
                                    {
                                        v.Orient(Reversed);
                                    }

                                    ProjectVertexOnEdge(v, ShapeCasts.Edge(build.GetValue(e)), tolConf);
                                }
                            }
                        }
                    }
                    else
                    {
                        //------------
                        // projection
                        //------------
                        v = v1;
                        if (constShapes.ContainsKey(v1))
                        {
                            v = ShapeCasts.Vertex(constShapes.GetValue(v1));
                        }
                        v.Orient(Forward);
                        if (build.GetValue(e).Orientation == Reversed)
                        {
                            v.Orient(Reversed);
                        }
                        if (!TryParameter(e, v, ShapeCasts.Edge(build.GetValue(e)), tolConf))
                        {
                            ProjectVertexOnEdge(v, ShapeCasts.Edge(build.GetValue(e)), tolConf);
                        }
                    }

                    constShapes[v1] = v;
                    build[v1] = v;
                    Edge neOnV2 = ShapeCasts.Edge(nOnV2.GetValue(e));
                    if (build.ContainsKey(neOnV2) && (toBuild.ContainsKey(e) || toBuild.ContainsKey(neOnV2)))
                    {
                        if (e.IsSame(neOnV2))
                        {
                            v = Exploration.LastVertex(ShapeCasts.Edge(build.GetValue(e)));
                        }
                        else
                        {
                            //--------------
                            // intersection.
                            //---------------

                            if (!build.ContainsKey(v2))
                            {
                                Inter2d(ef, ShapeCasts.Edge(build.GetValue(e)), ShapeCasts.Edge(build.GetValue(neOnV2)), lv,
                                        /*TolConf*/ global::Kerf.Engine.Foundation.Precision.Confusion());

                                if (!lv.IsEmpty())
                                {
                                    if (build.GetValue(e).Orientation == Forward)
                                    {
                                        v = ShapeCasts.Vertex(lv.Last());
                                    }
                                    else
                                    {
                                        v = ShapeCasts.Vertex(lv.First());
                                    }
                                }
                                else
                                {
                                    return;
                                }
                            }
                            else
                            {
                                v = ShapeCasts.Vertex(build.GetValue(v2));
                                if (mve.GetValue(v2).Extent() > 2)
                                {
                                    v.Orient(Reversed);
                                    if (build.GetValue(e).Orientation == Reversed)
                                    {
                                        v.Orient(Forward);
                                    }

                                    ProjectVertexOnEdge(v, ShapeCasts.Edge(build.GetValue(e)), tolConf);
                                }
                            }
                        }
                    }
                    else
                    {
                        //------------
                        // projection
                        //------------
                        v = v2;
                        if (constShapes.ContainsKey(v2))
                        {
                            v = ShapeCasts.Vertex(constShapes.GetValue(v2));
                        }
                        v.Orient(Reversed);
                        if (build.GetValue(e).Orientation == Reversed)
                        {
                            v.Orient(Forward);
                        }
                        if (!TryParameter(e, v, ShapeCasts.Edge(build.GetValue(e)), tolConf))
                        {
                            ProjectVertexOnEdge(v, ShapeCasts.Edge(build.GetValue(e)), tolConf);
                        }
                    }
                    constShapes[v2] = v;
                    build[v2] = v;
                }
            }

            Wire nw = new();
            Vertex nv1, nv2;
            Orientation or;
            double u1, u2;
            double eps = global::Kerf.Engine.Foundation.Precision.Confusion();

            // OCCT_DEBUG: an unused location is left out.
            b.MakeWire(ref nw);

            //-----------------
            // Reconstruction.
            //-----------------
            for (exp2.Init(w.Oriented(Forward), ShapeKind.Edge); exp2.More(); exp2.Next())
            {
                Edge e = ShapeCasts.Edge(exp2.Current());
                Exploration.Vertices(e, out v1, out v2);
                if (build.ContainsKey(e))
                {
                    ne = ShapeCasts.Edge(build.GetValue(e));
                    Tool.Range(ne, out f, out l);
                    or = ne.Orientation;
                    //-----------------------------------------------------
                    // Copy pour virer les vertex deja sur la nouvelle edge.
                    //-----------------------------------------------------
                    nv1 = ShapeCasts.Vertex(constShapes.GetValue(v1));
                    nv2 = ShapeCasts.Vertex(constShapes.GetValue(v2));

                    Shape localVertexOrientedNV1 = nv1.Oriented(Internal);
                    Shape localEdge = ne.Oriented(Internal);

                    u1 = Tool.Parameter(ShapeCasts.Vertex(localVertexOrientedNV1), ShapeCasts.Edge(localEdge));
                    localVertexOrientedNV1 = nv2.Oriented(Internal);
                    localEdge = ne.Oriented(Forward);
                    u2 = Tool.Parameter(ShapeCasts.Vertex(localVertexOrientedNV1), ShapeCasts.Edge(localEdge));
                    //	U1 = BRep_Tool::Parameter
                    //	  (TopoDS::Vertex(NV1.Oriented(TopAbs_INTERNAL)),
                    //	   TopoDS::Edge  (NE .Oriented(TopAbs_FORWARD)));
                    //	U2 = BRep_Tool::Parameter
                    //	  (TopoDS::Vertex(NV2.Oriented(TopAbs_INTERNAL)),
                    //	   TopoDS::Edge  (NE.Oriented(TopAbs_FORWARD)));
                    localEdge = ne.EmptyCopied();
                    ne = ShapeCasts.Edge(localEdge);
                    ne.Orient(Forward);
                    if (nv1.IsSame(nv2))
                    {
                        //--------------
                        // edge ferme.
                        //--------------
                        if (or == Forward)
                        {
                            u1 = f;
                            u2 = l;
                        }
                        else
                        {
                            u1 = l;
                            u2 = f;
                        }
                        if (or == Forward)
                        {
                            if (u1 > u2)
                            {
                                if (Math.Abs(u1 - l) < eps)
                                {
                                    u1 = f;
                                }
                                if (Math.Abs(u2 - f) < eps)
                                {
                                    u2 = l;
                                }
                            }
                            Shape localVertex = nv1.Oriented(Forward);
                            b.Add(ne, ShapeCasts.Vertex(localVertex));
                            localVertex = nv2.Oriented(Reversed);
                            b.Add(ne, ShapeCasts.Vertex(localVertex));
                            //		B.Add (NE,TopoDS::Vertex(NV1.Oriented(TopAbs_FORWARD )));
                            //		B.Add (NE,TopoDS::Vertex(NV2.Oriented(TopAbs_REVERSED)));
                            b.Range(ne, u1, u2);
                            constShapes[e] = ne;
                            ne.Orient(e.Orientation);
                        }
                        else
                        {
                            if (u2 > u1)
                            {
                                if (Math.Abs(u2 - l) < eps)
                                {
                                    u2 = f;
                                }
                                if (Math.Abs(u1 - f) < eps)
                                {
                                    u1 = l;
                                }
                            }
                            Shape localVertex = nv2.Oriented(Forward);
                            b.Add(ne, ShapeCasts.Vertex(localVertex));
                            localVertex = nv1.Oriented(Reversed);
                            b.Add(ne, ShapeCasts.Vertex(localVertex));
                            //		B.Add (NE,TopoDS::Vertex(NV2.Oriented(TopAbs_FORWARD )));
                            //		B.Add (NE,TopoDS::Vertex(NV1.Oriented(TopAbs_REVERSED)));
                            b.Range(ne, u2, u1);
                            constShapes[e] = ne.Oriented(Reversed);
                            ne.Orient(global::Kerf.Engine.Topology.TopAbs.Reverse(e.Orientation));
                        }
                    }
                    else
                    {
                        //-------------------
                        // edge is not ferme.
                        //-------------------
                        if (or == Forward)
                        {
                            if (u1 > u2)
                            {
                                Shape localVertex = nv2.Oriented(Forward);
                                b.Add(ne, ShapeCasts.Vertex(localVertex));
                                localVertex = nv1.Oriented(Reversed);
                                b.Add(ne, ShapeCasts.Vertex(localVertex));
                                //		B.Add (NE,TopoDS::Vertex(NV2.Oriented(TopAbs_FORWARD )));
                                //		B.Add (NE,TopoDS::Vertex(NV1.Oriented(TopAbs_REVERSED)));
                                b.Range(ne, u2, u1);
                            }
                            else
                            {
                                Shape localVertex = nv1.Oriented(Forward);
                                b.Add(ne, ShapeCasts.Vertex(localVertex));
                                localVertex = nv2.Oriented(Reversed);
                                b.Add(ne, ShapeCasts.Vertex(localVertex));
                                //		  B.Add (NE,TopoDS::Vertex(NV1.Oriented(TopAbs_FORWARD )));
                                //		  B.Add (NE,TopoDS::Vertex(NV2.Oriented(TopAbs_REVERSED)));
                                b.Range(ne, u1, u2);
                            }
                            constShapes[e] = ne;
                            ne.Orient(e.Orientation);
                        }
                        else
                        {
                            if (u2 > u1)
                            {
                                Shape localVertex = nv1.Oriented(Forward);
                                b.Add(ne, ShapeCasts.Vertex(localVertex));
                                localVertex = nv2.Oriented(Reversed);
                                b.Add(ne, ShapeCasts.Vertex(localVertex));
                                //		B.Add (NE,TopoDS::Vertex(NV1.Oriented(TopAbs_FORWARD )));
                                //		B.Add (NE,TopoDS::Vertex(NV2.Oriented(TopAbs_REVERSED)));
                                b.Range(ne, u1, u2);
                                constShapes[e] = ne;
                                ne.Orient(e.Orientation);
                            }
                            else
                            {
                                Shape localVertex = nv2.Oriented(Forward);
                                b.Add(ne, ShapeCasts.Vertex(localVertex));
                                localVertex = nv1.Oriented(Reversed);
                                b.Add(ne, ShapeCasts.Vertex(localVertex));
                                //		  B.Add (NE,TopoDS::Vertex(NV2.Oriented(TopAbs_FORWARD )));
                                //		  B.Add (NE,TopoDS::Vertex(NV1.Oriented(TopAbs_REVERSED)));
                                b.Range(ne, u2, u1);
                                constShapes[e] = ne.Oriented(Reversed);
                                ne.Orient(global::Kerf.Engine.Topology.TopAbs.Reverse(e.Orientation));
                            }
                        }
                    }
                    build.Remove(e);
                } // Build.IsBound(E)
                else if (constShapes.ContainsKey(e))
                { // !Build.IsBound(E)
                    ne = ShapeCasts.Edge(constShapes.GetValue(e));
                    BuildPCurves(ne, nf);
                    or = ne.Orientation;
                    if (or == Reversed)
                    {
                        ne.Orient(global::Kerf.Engine.Topology.TopAbs.Reverse(e.Orientation));
                    }
                    else
                    {
                        ne.Orient(e.Orientation);
                    }
                }
                else
                {
                    ne = e;
                    constShapes[e] = ne.Oriented(Forward);
                }
                b.Add(nw, ne);
            }
            b.Add(nf, nw.Oriented(w.Orientation));
        }
        nf.Orient(F.Orientation);
        BrepTools.Update(nf); // Maj des UVPoints
    }

    //=================================================================================================

    /// <summary>
    /// Removes the invalid parts of an offset shape: the shells with free boundaries other than
    /// <paramref name="boundary"/>'s edges (the caps' free boundaries) are removed. Null if nothing is left.
    /// </summary>
    public static Shape Deboucle3D(in Shape s, HashSet<Shape> boundary)
    {
        Shape ss = new();
        switch (s.Type)
        {
            case ShapeKind.Shell:
            {
                // if the shell contains free borders that do not belong to the
                // free borders of caps (Boundary) it is removed.
                IndexedMap<Shape, NCollection_List<Shape>> map =
                    new(ShapeHasher.Instance);
                Exploration.MapShapesAndAncestors(s, ShapeKind.Edge, ShapeKind.Face, map);

                bool jeGarde = true;
                for (int i = 1; i <= map.Count && jeGarde; i++)
                {
                    NCollection_List<Shape> lf = map.ValueAt(i - 1);
                    if (lf.Extent() < 2)
                    {
                        Edge edge = ShapeCasts.Edge(map.KeyAt(i - 1));
                        if (edge.Orientation == Internal)
                        {
                            Face face = ShapeCasts.Face(lf.First());
                            if (face.Orientation != Internal)
                            {
                                continue;
                            }
                        }
                        if (!boundary.Contains(edge) && !Tool.Degenerated(edge))
                        {
                            jeGarde = false;
                        }
                    }
                }
                if (jeGarde)
                {
                    ss = s;
                }
            }
            break;

            case ShapeKind.Compound:
            case ShapeKind.Solid:
            {
                // iterate on sub-shapes and add non-empty.
                Iterator it = new(s);
                Shape subShape;
                int nbSub = 0;
                BrepBuilder b = new();
                if (s.Type == ShapeKind.Compound)
                {
                    Compound c = new();
                    b.MakeCompound(ref c);
                    ss = c;
                }
                else
                {
                    Solid so = new();
                    b.MakeSolid(ref so);
                    ss = so;
                }
                for (; it.More(); it.Next())
                {
                    Shape curS = it.Value();
                    subShape = Deboucle3D(curS, boundary);
                    if (!subShape.IsDefault)
                    {
                        b.Add(ss, subShape);
                        nbSub++;
                    }
                }
                if (nbSub == 0)
                {
                    ss = new Shape();
                }
            }
            break;

            default:
                break;
        }

        return ss;
    }

    //=================================================================================================

    private static bool IsInOut(FClass2d fc, CurveAdaptor2D ac, Containment s)
    {
        double def = 100 * global::Kerf.Engine.Foundation.Precision.Confusion();
        QuasiUniformDeflection qu = new(ac, def);

        for (int i = 1; i <= qu.PointCount; i++)
        {
            Point2D p = ac.Value(qu.Parameter(i));
            if (fc.Perform(p) != s)
            {
                return false;
            }
        }
        return true;
    }

    //=================================================================================================

    /// <summary>
    /// For a positive offset, reverses in <paramref name="asDes"/>'s descendants of the offset faces of
    /// <paramref name="si"/>'s faces the new edges (<paramref name="newEdges"/>) whose pcurves lie outside the
    /// initial face.
    /// </summary>
    public static void CorrectOrientation(in Shape si, IndexedSet<Shape> newEdges,
                                          AsDes asDes, ShapeImage initOffset, double offset)
    {
        Explorer exp = new();
        exp.Init(si, ShapeKind.Face);
        double f = 0.0, l = 0.0;

        for (; exp.More(); exp.Next())
        {
            Face fi = ShapeCasts.Face(exp.Current());
            NCollection_List<Shape> lof = initOffset.Image(fi);
            NCollection_List<Shape>.Iterator it = new(lof);
            for (; it.More(); it.Next())
            {
                Face of = ShapeCasts.Face(it.Value());
                NCollection_List<Shape> loe = asDes.ChangeDescendant(of);
                NCollection_List<Shape>.Iterator itE = new(loe);

                bool yaInt = false;
                for (; itE.More(); itE.Next())
                {
                    Edge oe = ShapeCasts.Edge(itE.Value());
                    if (newEdges.Contains(oe))
                    {
                        yaInt = true;
                        break;
                    }
                }
                if (yaInt)
                {
                    Shape localFace = fi.Oriented(Forward);
                    FClass2d fc = new(ShapeCasts.Face(localFace), global::Kerf.Engine.Foundation.Precision.Confusion());
                    //	BRepTopAdaptor_FClass2d FC (TopoDS::Face(FI.Oriented(TopAbs_FORWARD)),
                    //				    Precision::Confusion());
                    for (itE.Initialize(loe); itE.More(); itE.Next())
                    {
                        ref Shape oe = ref itE.ChangeValue();
                        if (newEdges.Contains(oe))
                        {
                            Curve2D? co2d = Tool.CurveOnSurface(ShapeCasts.Edge(oe), of, out f, out l);
                            CurveAdaptor2D ac = new(co2d!, f, l);

                            if (offset > 0)
                            {
                                if (IsInOut(fc, ac, Out))
                                {
                                    oe.Reverse();
                                }
                            }
                            //	    else {
                            //	      if (IsInOut(FC,AC,TopAbs_IN)) OE.Reverse();
                            //	    }
                        }
                    }
                }
            }
        }
    }

    //=================================================================================================

    /// <summary>
    /// Compares the normals of the planar faces <paramref name="face1"/> and <paramref name="face2"/>: true if
    /// both are planar and their normals agree within <paramref name="tolAng"/>.
    /// </summary>
    public static bool CheckPlanesNormals(in Face face1, in Face face2, double tolAng = 1.0e-8)
    {
        FaceSurfaceAdaptor bas1 = new(face1, false), bas2 = new(face2, false);
        if (bas1.GetType() != Plane || bas2.GetType() != Plane)
        {
            return false;
        }
        //
        Direction3D dn1 = bas1.Plane().CoordinateSystem.ZDirection;
        if (face1.Orientation == Reversed)
        {
            dn1 = dn1.Reversed();
        }
        //
        Direction3D dn2 = bas2.Plane().CoordinateSystem.ZDirection;
        if (face2.Orientation == Reversed)
        {
            dn2 = dn2.Reversed();
        }
        //
        double angle = dn1.AngleRadiansTo(dn2);
        return (angle < tolAng);
    }

    //=================================================================================================

    private static void PerformPlanes(in Face face1, in Face face2, Containment side,
                                      NCollection_List<Shape> l1, NCollection_List<Shape> l2)
    {
        l1.Clear();
        l2.Clear();
        // Intersect the planes using IntTools_FaceFace directly
        FaceFace ff = new();
        ff.SetParameters(true, true, true, global::Kerf.Engine.Foundation.Precision.Confusion());
        ff.Perform(face1, face2);
        //
        if (!ff.IsDone)
        {
            return;
        }
        //
        NCollection_Sequence<IntersectionCurve> sc = ff.InternalLines();
        if (sc.IsEmpty())
        {
            return;
        }
        //
        // In Plane/Plane intersection only one curve is always produced.
        // Make the edge from this section curve.
        Edge e = new();
        {
            BrepBuilder bb = new();
            IntersectionCurve ic = sc[1];
            Curve3D? c3D = ic.Curve();
            bb.MakeEdge(ref e, c3D, ic.Tolerance());
            // Get bounds of the curve
            double tf = 0.0, tl = 0.0;
            Point3D pf = new(), pl = new();
            ic.Bounds(ref tf, ref tl, ref pf, ref pl);
            // Make the bounding vertices
            Vertex vf = new(), vl = new();
            bb.MakeVertex(ref vf, pf, ic.Tolerance());
            bb.MakeVertex(ref vl, pl, ic.Tolerance());
            vl.Orient(Reversed);
            // Add vertices to the edge
            bb.Add(e, vf);
            bb.Add(e, vl);
            // Add 2D curves to the edge
            bb.UpdateEdge(e, ic.FirstCurve2d(), face1, ic.Tolerance());
            bb.UpdateEdge(e, ic.SecondCurve2d(), face2, ic.Tolerance());
            // Update range of the new edge
            bb.Range(e, tf, tl);
        }
        //
        // Orient section
        OrientSection(e, face1, face2, out Orientation o1, out Orientation o2);
        if (side == Out)
        {
            o1 = global::Kerf.Engine.Topology.TopAbs.Reverse(o1);
            o2 = global::Kerf.Engine.Topology.TopAbs.Reverse(o2);
        }
        //
        BrepLibrary.SameParameter(e, global::Kerf.Engine.Foundation.Precision.Confusion(), true);
        //
        // Add edge to result
        l1.Append(e.Oriented(o1));
        l2.Append(e.Oriented(o2));
    }

    //=======================================================================
    // function : IsInf
    // purpose  : Checks if the given value is close to infinite (TheInfini)
    //=======================================================================
    private static bool IsInf(double val)
    {
        return (val > TheInfini * 0.9);
    }

    private static void UpdateVertexTolerances(in Face face)
    {
        BrepBuilder bb = new();
        IndexedMap<Shape, NCollection_List<Shape>> vEmap = new(ShapeHasher.Instance);
        Exploration.MapShapesAndAncestors(face, ShapeKind.Vertex, ShapeKind.Edge, vEmap);

        for (int i = 0; i < vEmap.Count; i++)
        {
            Vertex vertex = ShapeCasts.Vertex(vEmap.KeyAt(i));
            NCollection_List<Shape> elist = vEmap.ValueAt(i);
            Point3D pntVtx = Tool.Pnt(vertex);
            NCollection_List<Shape>.Iterator itl = new(elist);
            for (; itl.More(); itl.Next())
            {
                Edge edge = ShapeCasts.Edge(itl.Value());
                Exploration.Vertices(edge, out Vertex v1, out Vertex v2);
                Tool.Range(edge, out double fpar, out double lpar);
                double param = (v1.IsSame(vertex)) ? fpar : lpar;
                if (!Tool.Degenerated(edge))
                {
                    EdgeCurveAdaptor bAcurve = new(edge);
                    Point3D pnt = bAcurve.Value(param);
                    double dist = pntVtx.DistanceTo(pnt);
                    bb.UpdateVertex(vertex, dist);
                    if (v1.IsSame(v2))
                    {
                        pnt = bAcurve.Value(lpar);
                        dist = pntVtx.DistanceTo(pnt);
                        bb.UpdateVertex(vertex, dist);
                    }
                }
                EdgeCurveAdaptor bAcurveonsurf = new(edge, face);
                {
                    Point3D pnt = bAcurveonsurf.Value(param);
                    double dist = pntVtx.DistanceTo(pnt);
                    bb.UpdateVertex(vertex, dist);
                    if (v1.IsSame(v2))
                    {
                        pnt = bAcurveonsurf.Value(lpar);
                        dist = pntVtx.DistanceTo(pnt);
                        bb.UpdateVertex(vertex, dist);
                    }
                }
            }
        }
    }
}
