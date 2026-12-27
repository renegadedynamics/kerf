// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepExtrema/BRepExtrema_DistanceSS.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepExtrema/BRepExtrema_DistanceSS.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1996-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Extrema;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Engine.Extrema.ExtAlgo;
using static Kerf.Engine.Extrema.ExtFlag;
using static Kerf.Geometry.Continuity;
using static Kerf.Topology.Containment;

namespace Kerf.Engine.Measurement.Distance;

/// <summary>
/// The minimum distance between two elementary shapes (vertex, edge or face), used by
/// <see cref="DistanceShapeShape"/>.
/// </summary>
/// <remarks>
/// A working object computed in its constructor. The supports of its solutions are the input shapes, or, for an
/// infinite edge or face facing a finite one, a trimmed copy built here and frozen (it is handed out as a support).
/// </remarks>
internal sealed class DistanceSS
{
    private readonly NCollection_Sequence<SolutionElem> _seqSolShape1 = new(); //!< Solutions on the first shape
    private readonly NCollection_Sequence<SolutionElem> _seqSolShape2 = new(); //!< Solutions on the second shape
    private double _dstRef; //!< The minimal distance found
    private bool _modif; //!< Flag indicating whether the solution was improved or not
    private readonly double _eps; //!< Deflection
    private readonly ExtFlag _flag; //!< Extrema flag indicating what solutions to look for
    private readonly ExtAlgo _algo; //!< Extrema algo to be used to look for solutions
    private double _boxDistance; // Kerf: the distance between the shapes' boxes
    private double _unproven = double.PositiveInfinity; // Kerf: see UnprovenBelow
    private double _provedFloor = double.PositiveInfinity; // Kerf: see ProvedFloor
    private double _onBoundary = double.PositiveInfinity; // Kerf: see OnBoundary
    private bool _coversFirst, _coversSecond; // Kerf: see CoversFirst
    private bool _whole; // Kerf: see Whole
    private double _scale; // Kerf: the largest coordinate of the pair's boxes, for the floors' rounding (decision 2852)
    private readonly DistanceWork? _work; // Kerf: what the computation's pairs share (decision 3072), or none

    /// <summary>
    /// Computes the distance between two shapes (face, edge or vertex), starting from the distance
    /// <paramref name="dstRef"/>; solutions within <paramref name="deflection"/> of the minimum are kept. The
    /// flag and the algorithm apply only to point-face extrema. Kerf (decision 3072): <paramref name="work"/>, where given,
    /// is what the computation's other pairs share with this one (a face's extrema, an edge's screw), which gives what this
    /// pair would make itself.
    /// </summary>
    public DistanceSS(in Shape s1,
                                  in Shape s2,
                                  in Box box1,
                                  in Box box2,
                                  double dstRef,
                                  double deflection = 1.0e-7, // Precision::Confusion()
                                  ExtFlag extFlag = ExtFlag_MINMAX,
                                  ExtAlgo extAlgo = ExtAlgo_Grad,
                                  DistanceWork? work = null)
    {
        _work = work;
        _dstRef = dstRef;
        _modif = false;
        _eps = deflection;
        _flag = extFlag;
        _algo = extAlgo;
        Perform(s1, s2, box1, box2);
    }

    /// <summary>True if the distance has been computed (improved), false otherwise.</summary>
    public bool IsDone => _modif;

    /// <summary>The distance value.</summary>
    public double DistValue() => _dstRef;

    /// <summary>
    /// Kerf (decision 2735): a bound below the distance to the parts of a face that couldn't be searched for a point
    /// nearer than the one found, or infinity where every face was searched (or needed none).
    /// </summary>
    public double UnprovenBelow => _unproven;

    /// <summary>
    /// Kerf (decision 2795): the least distance a proven search of this pair rules out no nearer than: the pair's
    /// distance found less what it was proved to (a closed form's tolerance, a search's share of the distance); infinity
    /// where no search ran (OCCT's closed forms, exact).
    /// </summary>
    public double ProvedFloor => _provedFloor;

    /// <summary>
    /// Kerf (decision 3473): the nearest foot that the classifier put on a face's boundary, whose distance isn't taken for the
    /// face's (the boundary's own is its edges'); infinity where there was none.
    /// </summary>
    public double OnBoundary => _onBoundary;

    /// <summary>
    /// Kerf (decision 2729): whether what was proved of the pair holds for every point of the first (second) shape, its
    /// boundary too: the pair set aside by its boxes' distance, or a search whose proof covers it (a whole sphere's).
    /// </summary>
    public bool CoversFirst => _coversFirst;

    /// <summary>As <see cref="CoversFirst"/>, for the second shape.</summary>
    public bool CoversSecond => _coversSecond;

    /// <summary>
    /// Kerf (decision 2949): the pair was proved over its faces' own regions, bounded by their pcurves, not their edges'
    /// curves (PairNearest.Outcome.Whole), so their edges' gaps from their pcurves needn't be added for it.
    /// </summary>
    public bool Whole => _whole;

    /// <summary>The solutions on the first shape (a copy).</summary>
    public IReadOnlyList<SolutionElem> Seq1Value() => ImmutableArrays.Own([.. _seqSolShape1]);

    /// <summary>The solutions on the second shape (a copy).</summary>
    public IReadOnlyList<SolutionElem> Seq2Value() => ImmutableArrays.Own([.. _seqSolShape2]);

    /// <summary>The solutions on the first shape, the object's own sequence (OCCT's const reference).</summary>
    internal NCollection_Sequence<SolutionElem> InternalSeq1Value() => _seqSolShape1;

    /// <summary>The solutions on the second shape, the object's own sequence (OCCT's const reference).</summary>
    internal NCollection_Sequence<SolutionElem> InternalSeq2Value() => _seqSolShape2;

    //=================================================================================================

    // Kerf (decision 2852): the largest coordinate a box reaches, how large the points its bounds are worked out from are
    private static double Extent(in Box box)
    {
        if (box.IsVoid)
        {
            return 0;
        }

        box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        return Math.Max(Math.Max(Math.Max(Math.Abs(x0), Math.Abs(x1)), Math.Max(Math.Abs(y0), Math.Abs(y1))), Math.Max(Math.Abs(z0), Math.Abs(z1)));
    }

    // Kerf (decision 2852): a floor taken into the proved floor, less what its bounds' rounding may have raised it by: the
    // bounds are worked out from points as large as the boxes' coordinates and from the distance, each within a few dozen
    // roundings of its exact value
    private void Credit(double floor, double distance) => _provedFloor = Math.Min(_provedFloor, floor - Rounding * (_scale + Math.Abs(distance)));

    // 256 roundings of a double (its machine epsilon, 2^-52)
    private const double Rounding = 256 * 2.220446049250313e-16;

    // Kerf (decision 2733): OCCT's (d < ref - eps) || |d - ref| < eps, which is d < ref + eps but for d = ref - eps exactly:
    // a point on a line 1e-7 past its first vertex, with the deflection 1e-7, lost its foot to the vertex's distance
    private static bool NoFurther(double d, double dstRef, double eps) => d < dstRef + eps;

    // Kerf (decision 3473)
    private void NoteBoundary(Containment side, double distance, bool undecided)
    {
        if (side == On)
        {
            _onBoundary = Math.Min(_onBoundary, distance);

            // Kerf (decision 3474): on the boundary only as its side couldn't be told, so the face may be as near as the foot
            if (undecided)
            {
                _unproven = Math.Min(_unproven, distance);
            }
        }
    }

    private static bool TRI_SOLUTION(NCollection_Sequence<SolutionElem> seqSol, in Point3D pt)
    {
        foreach (SolutionElem it in seqSol)
        {
            double dst = it.Point().DistanceTo(pt);
            if (dst <= global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                return false;
            }
        }
        return true;
    }

    //=================================================================================================

    private static void MIN_SOLUTION(NCollection_Sequence<SolutionElem> SeqSol1,
                                     NCollection_Sequence<SolutionElem> SeqSol2,
                                     double dstRef,
                                     double eps,
                                     NCollection_Sequence<SolutionElem> seqSol1,
                                     NCollection_Sequence<SolutionElem> seqSol2)
    {
        for (int it = 1; it <= SeqSol1.Length(); it++)
        {
            double dst1 = SeqSol1.Value(it).Dist();
            if (Math.Abs(dst1 - dstRef) < eps)
            {
                seqSol1.Append(SeqSol1.Value(it));
                seqSol2.Append(SeqSol2.Value(it));
            }
        }
    }

    //=================================================================================================

    private static void TRIM_INFINIT_EDGE(in Edge s1,
                                          in Edge s2,
                                          ref Edge aResEdge,
                                          ref bool bIsTrim1,
                                          ref bool bIsTrim2)
    {
        if (Tool.Degenerated(s1) || Tool.Degenerated(s2))
        {
            return;
        }

        aResEdge = s2;
        double first1, last1, first2, last2;
        Curve3D? pCurv1 = Tool.Curve(s1, out first1, out last1);
        Curve3D? pCurv2 = Tool.Curve(s2, out first2, out last2);

        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(first1) && global::Kerf.Engine.Foundation.Precision.IsInfinite(last1)
            && global::Kerf.Engine.Foundation.Precision.IsInfinite(first2) && global::Kerf.Engine.Foundation.Precision.IsInfinite(last2))
        {
            return;
        }

        double umin = 0.0, umax = 0.0;
        bool bUmin, bUmax;
        bUmin = bUmax = false;

        Curve3D? pCurv = null;
        if (pCurv1 is not null && (global::Kerf.Engine.Foundation.Precision.IsInfinite(first1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(last1)))
        {
            pCurv = pCurv1;
            bIsTrim1 = true;
            if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(first1))
            {
                bUmin = true;
                umin = first1;
            }
            else if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(last1))
            {
                bUmax = true;
                umax = last1;
            }
        }
        else if (pCurv2 is not null && (global::Kerf.Engine.Foundation.Precision.IsInfinite(first2) || global::Kerf.Engine.Foundation.Precision.IsInfinite(last2)))
        {
            pCurv = pCurv2;
            bIsTrim2 = true;
            if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(first2))
            {
                bUmin = true;
                umin = first2;
            }
            else if (!global::Kerf.Engine.Foundation.Precision.IsInfinite(last2))
            {
                bUmax = true;
                umax = last2;
            }
        }
        if (bIsTrim1 || bIsTrim2)
        {
            var edgeBox = new Box();
            if (bIsTrim1)
            {
                Bounds.Add(s2, ref edgeBox);
            }
            if (bIsTrim2)
            {
                Bounds.Add(s1, ref edgeBox);
            }
            edgeBox.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);

            var pnt0 = new Point3D(xmin, ymin, zmin);
            var pnt1 = new Point3D(xmin, ymax, zmin);
            var pnt2 = new Point3D(xmin, ymax, zmax);
            var pnt3 = new Point3D(xmin, ymin, zmax);
            var pnt4 = new Point3D(xmax, ymax, zmin);
            var pnt5 = new Point3D(xmax, ymax, zmax);
            var pnt6 = new Point3D(xmax, ymin, zmax);
            var pnt7 = new Point3D(xmax, ymin, zmin);

            Span<double> arrU = stackalloc double[8];
            var proj = new ProjectPointOnCurve(pnt0, pCurv!);
            /*szv:aProj.Perform(aPnt0);*/
            arrU[0] = proj.LowerDistanceParameter();
            proj.Perform(pnt1);
            arrU[1] = proj.LowerDistanceParameter();
            proj.Perform(pnt2);
            arrU[2] = proj.LowerDistanceParameter();
            proj.Perform(pnt3);
            arrU[3] = proj.LowerDistanceParameter();
            proj.Perform(pnt4);
            arrU[4] = proj.LowerDistanceParameter();
            proj.Perform(pnt5);
            arrU[5] = proj.LowerDistanceParameter();
            proj.Perform(pnt6);
            arrU[6] = proj.LowerDistanceParameter();
            proj.Perform(pnt7);
            arrU[7] = proj.LowerDistanceParameter();

            if (!bUmin)
            {
                umin = arrU[0];
            }

            if (!bUmax)
            {
                umax = arrU[0];
            }

            int i = 0;
            while (i < 8)
            {
                double u = arrU[i++];
                if (u < umin)
                {
                    umin = u;
                }
                else if (u > umax)
                {
                    umax = u;
                }
            }

            double tol = global::Kerf.Engine.Foundation.Precision.Confusion();
            if (bIsTrim1)
            {
                tol = Tool.Tolerance(s1);
            }
            else if (bIsTrim2)
            {
                tol = Tool.Tolerance(s2);
            }

            double epsU = new CurveAdaptor(pCurv!).Resolution(3.0 * tol);
            if (Math.Abs(umin - umax) < epsU)
            {
                umin -= epsU;
                umax += epsU;
            }

            Curve3D result = new TrimmedCurve3D(pCurv!, umin, umax);
            aResEdge = new MakeEdge(result).Edge();
        }
    }

    //=================================================================================================

    private static void TRIM_INFINIT_FACE(in Shape s1,
                                          in Shape s2,
                                          ref Face aResFace,
                                          out bool bIsInfinit)
    {
        bIsInfinit = false;

        ShapeKind type1 = s1.Type;
        ShapeKind type2 = s2.Type;

        Edge e;
        Face f;

        if (type1 == ShapeKind.Edge && type2 == ShapeKind.Face)
        {
            e = ShapeCasts.Edge(s1);
            if (Tool.Degenerated(e))
            {
                return;
            }
            f = ShapeCasts.Face(s2);
        }
        else if (type2 == ShapeKind.Edge && type1 == ShapeKind.Face)
        {
            e = ShapeCasts.Edge(s2);
            if (Tool.Degenerated(e))
            {
                return;
            }
            f = ShapeCasts.Face(s1);
        }
        else
        {
            bIsInfinit = false;
            return;
        }

        aResFace = f;
        Surface pSurf = Tool.Surface(f)!;

        bool bRestrict = Tool.NaturalRestriction(f);

        double u1, v1, u2, v2;
        double umin = RealLast(), umax = RealFirst(), vmin = RealLast(), vmax = RealFirst();
        bool bUmin, bUmax, bVmin, bVmax;
        bUmin = bUmax = bVmin = bVmax = false;
        bool bIsTrim = false;

        if (bRestrict)
        {
            pSurf.ParameterBounds(out u1, out u2, out v1, out v2);
            if (global::Kerf.Engine.Foundation.Precision.IsInfinite(u1))
            {
                bIsTrim = true;
            }
            else
            {
                umin = u1;
                bUmin = true;
            }

            if (global::Kerf.Engine.Foundation.Precision.IsInfinite(u2))
            {
                bIsTrim = true;
            }
            else
            {
                umax = u2;
                bUmax = true;
            }

            if (global::Kerf.Engine.Foundation.Precision.IsInfinite(v1))
            {
                bIsTrim = true;
            }
            else
            {
                vmin = v1;
                bVmin = true;
            }

            if (global::Kerf.Engine.Foundation.Precision.IsInfinite(v2))
            {
                bIsTrim = true;
            }
            else
            {
                vmax = v2;
                bVmax = true;
            }
        }
        else
        {
            BrepTools.UVBounds(f, out u1, out u2, out v1, out v2);
            if (global::Kerf.Engine.Foundation.Precision.IsInfinite(u1) && global::Kerf.Engine.Foundation.Precision.IsInfinite(u2) && global::Kerf.Engine.Foundation.Precision.IsInfinite(v1)
                && global::Kerf.Engine.Foundation.Precision.IsInfinite(v2))
            {
                bIsTrim = true;
            }
        }

        if (bIsTrim)
        {
            var edgeBox = new Box();
            Bounds.Add(e, ref edgeBox);

            if (edgeBox.IsWhole)
            {
                return;
            }

            edgeBox.Get(out double xmin, out double ymin, out double zmin, out double xmax, out double ymax, out double zmax);

            var pnt0 = new Point3D(xmin, ymin, zmin);
            var pnt1 = new Point3D(xmin, ymax, zmin);
            var pnt2 = new Point3D(xmin, ymax, zmax);
            var pnt3 = new Point3D(xmin, ymin, zmax);
            var pnt4 = new Point3D(xmax, ymax, zmin);
            var pnt5 = new Point3D(xmax, ymax, zmax);
            var pnt6 = new Point3D(xmax, ymin, zmax);
            var pnt7 = new Point3D(xmax, ymin, zmin);

            // OCCT reads arrU and arrV uninitialised where a projection fails; the port's are zero (occt-issues.md).
            Span<double> arrU = stackalloc double[8];
            Span<double> arrV = stackalloc double[8];
            var proj = new ProjectPointOnSurface(pnt0, pSurf);
            /*szv:aProj.Perform(aPnt0);*/
            if (proj.IsDone)
            {
                proj.LowerDistanceParameters(out arrU[0], out arrV[0]);
            }
            proj.Perform(pnt1);
            if (proj.IsDone)
            {
                proj.LowerDistanceParameters(out arrU[1], out arrV[1]);
            }
            proj.Perform(pnt2);
            if (proj.IsDone)
            {
                proj.LowerDistanceParameters(out arrU[2], out arrV[2]);
            }
            proj.Perform(pnt3);
            if (proj.IsDone)
            {
                proj.LowerDistanceParameters(out arrU[3], out arrV[3]);
            }
            proj.Perform(pnt4);
            if (proj.IsDone)
            {
                proj.LowerDistanceParameters(out arrU[4], out arrV[4]);
            }
            proj.Perform(pnt5);
            if (proj.IsDone)
            {
                proj.LowerDistanceParameters(out arrU[5], out arrV[5]);
            }
            proj.Perform(pnt6);
            if (proj.IsDone)
            {
                proj.LowerDistanceParameters(out arrU[6], out arrV[6]);
            }
            proj.Perform(pnt7);
            if (proj.IsDone)
            {
                proj.LowerDistanceParameters(out arrU[7], out arrV[7]);
            }

            if (!bUmin)
            {
                umin = arrU[0];
            }
            if (!bUmax)
            {
                umax = arrU[0];
            }
            if (!bVmin)
            {
                vmin = arrV[0];
            }
            if (!bVmax)
            {
                vmax = arrV[0];
            }

            int i = 0;
            while (i < 8)
            {
                double u = arrU[i];
                if (u < umin)
                {
                    umin = u;
                }
                else if (u > umax)
                {
                    umax = u;
                }

                double v = arrV[i];
                if (v < vmin)
                {
                    vmin = v;
                }
                else if (v > vmax)
                {
                    vmax = v;
                }

                i++;
            }

            var gas = new SurfaceAdaptor(pSurf);
            double tol = Tool.Tolerance(f);

            double epsU = gas.UResolution(3.0 * tol);
            if (Math.Abs(umin - umax) < epsU)
            {
                umin -= epsU;
                umax += epsU;
            }

            double epsV = gas.VResolution(3.0 * tol);
            if (Math.Abs(vmin - vmax) < epsV)
            {
                vmin -= epsV;
                vmax += epsV;
            }

            Surface result = new TrimmedSurface(pSurf, umin, umax, vmin, vmax);
            aResFace = new MakeFace(result, global::Kerf.Engine.Foundation.Precision.Confusion()).Face();

            bIsInfinit = true;
        }
        else
        {
            bIsInfinit = false;
        }
    }

    //=================================================================================================

    private static void PERFORM_C0(in Edge s1,
                                   in Edge s2,
                                   NCollection_Sequence<SolutionElem> seqSol1,
                                   NCollection_Sequence<SolutionElem> seqSol2,
                                   double dstRef,
                                   ref double mDstRef,
                                   double eps)
    {
        if (Tool.Degenerated(s1) || Tool.Degenerated(s2))
        {
            return;
        }

        int iE;
        for (iE = 0; iE < 2; iE++)
        {
            Edge e, eother;
            if (iE == 0)
            {
                e = s1;
                eother = s2;
            }
            else
            {
                e = s2;
                eother = s1;
            }

            double first, last;
            Curve3D? pCurv = Tool.Curve(e, out first, out last);

            double fOther, lOther;
            Curve3D? pCurvOther = Tool.Curve(eother, out fOther, out lOther);

            if (pCurv is null)
            {
                return;
            }

            if (pCurv.Continuity == C0)
            {
                double epsP = global::Kerf.Engine.Foundation.Precision.PConfusion();

                var adaptorCurve = new CurveAdaptor(pCurv, first, last);
                int nbIntervals = adaptorCurve.NbIntervals(C1);

                var arrInter = new NCollection_Array1<double>(1, 1 + nbIntervals);
                adaptorCurve.Intervals(arrInter, C1);

                var adaptorCurveOther = new CurveAdaptor(pCurvOther!, fOther, lOther);
                int nbIntervalsOther = adaptorCurveOther.NbIntervals(C1);
                var arrInterOther = new NCollection_Array1<double>(1, 1 + nbIntervalsOther);
                adaptorCurveOther.Intervals(arrInterOther, C1);

                double udeb, ufin;
                Tool.Range(eother, out udeb, out ufin);

                Point3D pt;
                int i, ii;
                for (i = 1; i <= arrInter.Length(); i++)
                {
                    double parameter = arrInter[i];
                    Point3D pnt = adaptorCurve.Value(parameter);
                    // a local vertex, never handed out: not frozen
                    Vertex v1 = new MakeVertex(pnt).InternalVertex();

                    var ext = new ExtPC(v1, eother);
                    int nbExtrema = ext.IsDone ? ext.ExtCount : 0;
                    if (nbExtrema > 0)
                    {
                        // Search minimum distance dstmin
                        double dstmin = ext.SquareDistance(1);
                        for (ii = 2; ii <= nbExtrema; ii++)
                        {
                            double sDst = ext.SquareDistance(ii);
                            if (sDst < dstmin)
                            {
                                dstmin = sDst;
                            }
                        }
                        dstmin = Math.Sqrt(dstmin);

                        if (NoFurther(dstmin, dstRef, eps))
                        {
                            for (ii = 1; ii <= nbExtrema; ii++)
                            {
                                if (Math.Abs(dstmin - Math.Sqrt(ext.SquareDistance(ii))) < eps)
                                {
                                    pt = ext.Point(ii);
                                    // Pt - point on the curve pCurvOther/Eother, but
                                    // if iE == 0 -> Eother correspond to edge S2
                                    // and to edge S1 in the opposite case.
                                    // Therefore we should search Pt through previous solution points on Other curve
                                    // (edge): if iE == 0 - on edge S2, namely through SeqSol2, else       - on edge S1,
                                    // namely through SeqSol1.
                                    bool triSolutionResult =
                                        (iE == 0) ? TRI_SOLUTION(seqSol2, pt) : TRI_SOLUTION(seqSol1, pt);
                                    if (triSolutionResult)
                                    {
                                        // Check if the parameter does not correspond to a vertex
                                        double t = ext.Parameter(ii);
                                        if ((Math.Abs(t - udeb) >= epsP) && (Math.Abs(t - ufin) > epsP))
                                        {
                                            if (mDstRef > dstmin)
                                            {
                                                mDstRef = dstmin;
                                            }
                                            var sol1 = new SolutionElem(dstmin, pnt, SupportType.IsOnEdge, e, parameter);
                                            var sol2 = new SolutionElem(dstmin, pt, SupportType.IsOnEdge, eother, t);
                                            seqSol1.Append(iE == 0 ? sol1 : sol2);
                                            seqSol2.Append(iE == 0 ? sol2 : sol1);
                                        }
                                    }
                                }
                            }
                        }
                    }
                    for (int i2 = 1; i2 <= arrInterOther.Length(); i2++)
                    {
                        double parameterOther = arrInterOther[i2];
                        Point3D pntOther = adaptorCurveOther.Value(parameterOther);
                        double dst = pnt.DistanceTo(pntOther);
                        if (NoFurther(dst, dstRef, eps))
                        {
                            if (mDstRef > dst)
                            {
                                mDstRef = dst;
                            }
                            var sol1 = new SolutionElem(dst, pnt, SupportType.IsOnEdge, e, parameter);
                            var sol2 = new SolutionElem(dst, pntOther, SupportType.IsOnEdge, eother, parameterOther);
                            seqSol1.Append(iE == 0 ? sol1 : sol2);
                            seqSol2.Append(iE == 0 ? sol2 : sol1);
                        }
                    }
                }
            }
        }
    }

    //=======================================================================
    // function : isOnBoundary
    // purpose  : Checks in 3d if the extrema point belongs to edge boundary
    //=======================================================================
    private static bool IsOnBoundary(in Edge edge, in Point3D sol, double param, double pTol)
    {
        for (var it = new Iterator(edge); it.More(); it.Next())
        {
            Vertex v = ShapeCasts.Vertex(it.Value());
            double vParam = Tool.Parameter(v, edge);
            if (Math.Abs(vParam - param) < pTol
                && Tool.Pnt(v).DistanceTo(sol) < Tool.Tolerance(v))
            {
                return true;
            }
        }
        return false;
    }

    //=================================================================================================

    private void Perform(in Shape s1, in Shape s2, in Box box1, in Box box2)
    {
        _seqSolShape1.Clear();
        _seqSolShape2.Clear();
        _modif = false;

        double bbDist = box1.Distance(box2);
        _boxDistance = bbDist;
        _scale = Math.Max(Extent(box1), Extent(box2));
        if (bbDist - _dstRef > _eps)
        {
            (_coversFirst, _coversSecond) = (true, true);
            // The Box-Box distance is greater than the start distance.
            // The solution cannot be improved further.
            return;
        }

        switch (s1.Type)
        {
            case ShapeKind.Vertex:
            {
                Vertex v1 = ShapeCasts.Vertex(s1);
                switch (s2.Type)
                {
                    case ShapeKind.Vertex:
                    {
                        Vertex v2 = ShapeCasts.Vertex(s2);
                        Perform(v1, v2, _seqSolShape1, _seqSolShape2);
                        break;
                    }
                    case ShapeKind.Edge:
                    {
                        Edge e2 = ShapeCasts.Edge(s2);
                        Perform(v1, e2, _seqSolShape1, _seqSolShape2);
                        break;
                    }
                    case ShapeKind.Face:
                    {
                        Face f2 = ShapeCasts.Face(s2);
                        Perform(v1, f2, _seqSolShape1, _seqSolShape2);
                        break;
                    }
                    default:
                        break;
                }
                break;
            }
            case ShapeKind.Edge:
            {
                Edge e1 = ShapeCasts.Edge(s1);
                switch (s2.Type)
                {
                    case ShapeKind.Vertex:
                    {
                        Vertex v2 = ShapeCasts.Vertex(s2);
                        Perform(v2, e1, _seqSolShape2, _seqSolShape1);
                        break;
                    }
                    case ShapeKind.Edge:
                    {
                        Edge e2 = ShapeCasts.Edge(s2);
                        var trimEdge = new Edge();
                        bool bIsTrim1 = false;
                        bool bIsTrim2 = false;
                        TRIM_INFINIT_EDGE(e1, e2, ref trimEdge, ref bIsTrim1, ref bIsTrim2);
                        if (bIsTrim1)
                        {
                            e1 = trimEdge;
                        }
                        if (bIsTrim2)
                        {
                            e2 = trimEdge;
                        }
                        Perform(e1, e2, _seqSolShape1, _seqSolShape2);
                        SearchPair(e1, e2, _seqSolShape1, _seqSolShape2);
                        break;
                    }
                    case ShapeKind.Face:
                    {
                        Face f2 = ShapeCasts.Face(s2);
                        var trimFace = new Face();
                        TRIM_INFINIT_FACE(e1, f2, ref trimFace, out bool bIsInfinit);
                        if (bIsInfinit)
                        {
                            f2 = trimFace;
                        }
                        Perform(e1, f2, _seqSolShape1, _seqSolShape2);
                        SearchPair(e1, f2, _seqSolShape1, _seqSolShape2);
                        break;
                    }
                    default:
                        break;
                }
                break;
            }
            case ShapeKind.Face:
            {
                Face f1 = ShapeCasts.Face(s1);
                switch (s2.Type)
                {
                    case ShapeKind.Vertex:
                    {
                        Vertex v2 = ShapeCasts.Vertex(s2);
                        Perform(v2, f1, _seqSolShape2, _seqSolShape1);
                        break;
                    }
                    case ShapeKind.Edge:
                    {
                        Edge e2 = ShapeCasts.Edge(s2);
                        var trimFace = new Face();
                        TRIM_INFINIT_FACE(f1, e2, ref trimFace, out bool bIsInfinit);
                        if (bIsInfinit)
                        {
                            f1 = trimFace;
                        }
                        Perform(e2, f1, _seqSolShape2, _seqSolShape1);
                        SearchPair(e2, f1, _seqSolShape2, _seqSolShape1);
                        break;
                    }
                    case ShapeKind.Face:
                    {
                        Face f2 = ShapeCasts.Face(s2);
                        Perform(f1, f2, _seqSolShape1, _seqSolShape2);
                        SearchPair(f1, f2, _seqSolShape1, _seqSolShape2);
                        break;
                    }
                    default:
                        break;
                }
                break;
            }
            default:
                break;
        }
    }

    //=================================================================================================

    /// <summary>The distance between two vertices.</summary>
    private void Perform(in Vertex s1,
                         in Vertex s2,
                         NCollection_Sequence<SolutionElem> seqSolShape1,
                         NCollection_Sequence<SolutionElem> seqSolShape2)
    {
        Point3D p1 = Tool.Pnt(s1);
        Point3D p2 = Tool.Pnt(s2);

        double dst = p1.DistanceTo(p2);
        if (NoFurther(dst, _dstRef, _eps))
        {
            if (_dstRef > dst)
            {
                _dstRef = dst;
            }
            _modif = true;
            var sol1 = new SolutionElem(dst, p1, SupportType.IsVertex, s1);
            var sol2 = new SolutionElem(dst, p2, SupportType.IsVertex, s2);
            seqSolShape1.Append(sol1);
            seqSolShape2.Append(sol2);
        }
    }

    //=================================================================================================

    /// <summary>The minimum distance between a vertex and an edge.</summary>
    private void Perform(in Vertex s1,
                         in Edge s2,
                         NCollection_Sequence<SolutionElem> seqSolShape1,
                         NCollection_Sequence<SolutionElem> seqSolShape2)
    {
        if (Tool.Degenerated(s2))
        {
            return;
        }

        var ext = new ExtPC(s1, s2);
        var feet = Feet(ext, s2, Tool.Pnt(s1));
        // Kerf (decisions 2795 and 2853): a point's extrema on a line or a circle are closed forms; on another curve they
        // are OCCT's sampled ones refined, so the edge is searched along for what it proves (a foot the extrema missed,
        // nearer by more than the deflection, kept), and keeps the share only where no bound holds for its curve
        if (new EdgeCurveAdaptor(s2).GetType() is not (CurveKind.Line or CurveKind.Circle))
        {
            double from = feet.Count > 0 ? feet.Min(f => f.Distance) : _dstRef + _eps;
            double tolerance = Math.Max(_eps, global::Kerf.Engine.Foundation.Precision.Confusion());
            double floor = double.NaN;
            if (PairNearest.PointFloor(Tool.Pnt(s1), s2, from, tolerance) is { } near)
            {
                floor = near.Floor;
                if (!double.IsNaN(near.T) && near.Distance < from - _eps)
                {
                    feet.Add((near.Distance, near.T, near.At));
                    from = near.Distance;
                }
            }
            else if (feet.Count > 0)
            {
                floor = from - Math.Max(_eps, PairNearest.Share * from);
            }

            // Kerf (decision 2750): and where the edge is a helix or on a helicoid, the screw's bound below it
            if (feet.Count > 0 && PairNearest.ScrewFloor(Tool.Pnt(s1), s2, from, _work) is { } screwed)
            {
                floor = double.IsNaN(floor) ? Math.Min(screwed, from) : Math.Max(floor, Math.Min(screwed, from));
            }

            if (!double.IsNaN(floor))
            {
                Credit(floor, from);
            }
        }

        int nbExtrema = feet.Count;
        if (nbExtrema > 0)
        {
            // Search minimum distance Dstmin
            int i;
            double dstmin = feet.Min(f => f.Distance);
            if (NoFurther(dstmin, _dstRef, _eps))
            {
                Point3D pt, p1 = Tool.Pnt(s1);
                double epsP = global::Kerf.Engine.Foundation.Precision.PConfusion();

                for (i = 0; i < nbExtrema; i++)
                {
                    if (Math.Abs(dstmin - feet[i].Distance) < _eps)
                    {
                        pt = feet[i].Point;
                        if (TRI_SOLUTION(seqSolShape2, pt))
                        {
                            // Check if the parameter does not correspond to a vertex
                            double t = feet[i].T;
                            if (!IsOnBoundary(s2, pt, t, epsP))
                            {
                                if (_dstRef > dstmin)
                                {
                                    _dstRef = dstmin;
                                }
                                _modif = true;
                                var sol1 = new SolutionElem(dstmin, p1, SupportType.IsVertex, s1);
                                var sol2 = new SolutionElem(dstmin, pt, SupportType.IsOnEdge, s2, t);
                                seqSolShape1.Append(sol1);
                                seqSolShape2.Append(sol2);
                            }
                        }
                    }
                }
            }
        }
    }

    // Kerf (decision 2733): the extrema of a point's distance to an edge, each foot refined by Newton's method within the
    // edge's run and kept only inside it. OCCT's extrema take a foot within their parameter tolerance of an end to be the
    // end (a point on a spline edge 5.7e-8 from its vertex measured 5.7e-8, not 0), and keep a line's foot past its end by
    // as much (a point 5e-8 beyond a line's end measured 0, its solution the vertex 5e-8 away). An end's own distance is
    // the vertices' pair's, measured before; a point within a vertex's tolerance isn't on the edge for this, as the
    // distance is the geometry's and the allowance (decision 2727) covers the tolerance's 1e-7
    private static List<(double Distance, double T, Point3D Point)> Feet(ExtPC ext, in Edge edge, in Point3D p)
    {
        var feet = new List<(double, double, Point3D)>();
        if (!ext.IsDone || ext.ExtCount == 0)
        {
            return feet;
        }

        var curve = new EdgeCurveAdaptor(edge);
        Tool.Range(edge, out double first, out double last);
        for (int i = 1; i <= ext.ExtCount; i++)
        {
            double t = ext.Parameter(i);
            Point3D at = ext.Point(i);
            double d = at.DistanceTo(p);
            for (int k = 0; k < 20; k++)
            {
                curve.D2(Math.Clamp(t, first, last), out Point3D c, out Vector3D d1, out Vector3D d2);
                var r = new Vector3D(p, c);
                double g = r.Dot(d1), h = d1.Dot(d1) + r.Dot(d2);
                if (!(h > 0))
                {
                    break;
                }

                double next = Math.Clamp(t - g / h, first, last);
                Point3D q = curve.Value(next);
                double dq = q.DistanceTo(p);
                if (!(dq < d))
                {
                    break;
                }

                (t, at, d) = (next, q, dq);
            }

            if (t >= first && t <= last)
            {
                feet.Add((d, t, at));
            }
        }

        return feet;
    }

    //=================================================================================================

    /// <summary>The minimum distance between a vertex and a face.</summary>
    private void Perform(in Vertex s1,
                         in Face s2,
                         NCollection_Sequence<SolutionElem> seqSolShape1,
                         NCollection_Sequence<SolutionElem> seqSolShape2)
    {
        // Kerf (decision 3072): the face's extrema the computation's pairs share, initialised once, performed for this vertex
        ExtPF ext;
        if (_work is not null)
        {
            ext = _work.Rent(s2, _flag, _algo);
            ext.Perform(s1, s2);
        }
        else
        {
            ext = new ExtPF(s1, s2, _flag, _algo, forDistance: true);
        }

        int nbExtrema = ext.IsDone ? ext.ExtCount : 0;
        if (nbExtrema > 0)
        {
            // Search minimum distance Dstmin
            int i;
            double dstmin = ext.SquareDistance(1);
            for (i = 2; i <= nbExtrema; i++)
            {
                double sDst = ext.SquareDistance(i);
                if (sDst < dstmin)
                {
                    dstmin = sDst;
                }
            }
            dstmin = Math.Sqrt(dstmin);
            if (NoFurther(dstmin, _dstRef, _eps))
            {
                double u, v;
                Point3D pt, p1 = Tool.Pnt(s1);
                FaceClassifier classifier = ext.Classifier;
                double tol = ext.BoundaryTolerance;

                for (i = 1; i <= nbExtrema; i++)
                {
                    if (Math.Abs(dstmin - Math.Sqrt(ext.SquareDistance(i))) < _eps)
                    {
                        pt = ext.Point(i);
                        if (TRI_SOLUTION(seqSolShape2, pt))
                        {
                            // Check if the parameter does not correspond to a vertex
                            ext.Parameter(i, out u, out v);
                            var puv = new Point2D(u, v);
                            classifier.Perform(s2, puv, tol);
                            NoteBoundary(classifier.State(), dstmin, classifier.IsUndecided);
                            if (classifier.State() == In)
                            {
                                if (_dstRef > dstmin)
                                {
                                    _dstRef = dstmin;
                                }
                                _modif = true;
                                var sol1 = new SolutionElem(dstmin, p1, SupportType.IsVertex, s1);
                                var sol2 = new SolutionElem(dstmin, pt, SupportType.IsInFace, s2, classifier.At.X, classifier.At.Y);
                                seqSolShape1.Append(sol1);
                                seqSolShape2.Append(sol2);
                            }
                        }
                    }
                }
            }
        }

        bool exact = ext.IsExact;
        _work?.Return(s2, ext);
        if (!exact)
        {
            SearchFace(s1, s2, seqSolShape1, seqSolShape2);
        }
    }

    // Kerf (decision 2719): where a pair's extrema weren't worked out in closed form, both shapes' parameters are searched
    // for a pair nearer than the distance found so far (to it, or to the vertices and edges before it, which bound its
    // boundaries'), and a pair found replaces the extrema's. What the search couldn't settle is kept as a bound.
    private void SearchPair(in Shape s1, in Shape s2, NCollection_Sequence<SolutionElem> seqSolShape1,
                            NCollection_Sequence<SolutionElem> seqSolShape2)
    {
        if (PairNearest.IsLeft(s1, s2))
        {
            // Kerf (decisions 2795 and 2853): OCCT's iterative extrema of two skew circles prove nothing, so where the
            // pair's box is near enough to matter both circles are searched for what that proves (and a pair nearer than
            // the iteration's kept); where the search doesn't settle the pair keeps the share, as before
            if (!(_boxDistance < _dstRef && PairNearest.IsIterativeLeft(s1, s2)))
            {
                return;
            }

            double within = Math.Max(_eps, global::Kerf.Engine.Foundation.Precision.Confusion());
            if (PairNearest.SearchCurves(ShapeCasts.Edge(s1), ShapeCasts.Edge(s2), _dstRef, within) is not { Proven: true } circles)
            {
                Credit(Math.Max(_boxDistance, _dstRef - Math.Max(_eps, PairNearest.Share * _dstRef)), _dstRef);
                return;
            }

            Keep(circles, s1, s2, seqSolShape1, seqSolShape2);
            Credit(PairNearest.FloorOf(circles, within), circles.Distance);
            return;
        }

        double tolerance = Math.Max(_eps, global::Kerf.Engine.Foundation.Precision.Confusion());
        PairNearest.Outcome outcome = PairNearest.Search(s1, s2, _dstRef, tolerance, _boxDistance);
        Keep(outcome, s1, s2, seqSolShape1, seqSolShape2);
        _onBoundary = Math.Min(_onBoundary, outcome.OnBoundary);
        if (outcome.Proven)
        {
            // Kerf (decision 2852): what the pair's proof shows, the share only where it shows nothing
            Credit(PairNearest.FloorOf(outcome, tolerance), outcome.Distance);

            // The pair's shapes in the tool's own order: a face–edge pair is searched edge first
            bool firstIsS1 = ReferenceEquals(seqSolShape1, _seqSolShape1);
            _coversFirst |= firstIsS1 ? outcome.CoversA : outcome.CoversB;
            _coversSecond |= firstIsS1 ? outcome.CoversB : outcome.CoversA;
            _whole |= outcome.Whole;
        }

        if (!outcome.Proven)
        {
            _unproven = Math.Min(_unproven, Math.Max(0, outcome.Lower));
        }

    }

    // A pair a search found nearer than the extrema's replaces them: the pair's solutions so far are the extrema's, all further
    private void Keep(in PairNearest.Outcome found, in Shape s1, in Shape s2, NCollection_Sequence<SolutionElem> seqSolShape1,
                      NCollection_Sequence<SolutionElem> seqSolShape2)
    {
        if (found.OnA is { } a && found.OnB is { } b && found.Distance < _dstRef - _eps)
        {
            seqSolShape1.Clear();
            seqSolShape2.Clear();
            _dstRef = found.Distance;
            _modif = true;
            seqSolShape1.Append(Solution(found.Distance, a, s1));
            seqSolShape2.Append(Solution(found.Distance, b, s2));
        }

        static SolutionElem Solution(double distance, PairNearest.Foot foot, in Shape shape) => shape.Type == ShapeKind.Edge
            ? new SolutionElem(distance, foot.Point, SupportType.IsOnEdge, ShapeCasts.Edge(shape), foot.U)
            : new SolutionElem(distance, foot.Point, SupportType.IsInFace, ShapeCasts.Face(shape), foot.U, foot.V);
    }

    // Kerf (decision 2735): where the extrema were sampled, the face is searched for a point nearer than the distance
    // found so far (to it, or to an edge or vertex before it, which bounds its boundary's), and a point found replaces the
    // extrema's. What the search couldn't settle is kept as a bound.
    private void SearchFace(in Vertex s1,
                            in Face s2,
                            NCollection_Sequence<SolutionElem> seqSolShape1,
                            NCollection_Sequence<SolutionElem> seqSolShape2)
    {
        Point3D p1 = Tool.Pnt(s1);
        double tolerance = Math.Max(_eps, global::Kerf.Engine.Foundation.Precision.Confusion());
        FaceNearest.Outcome outcome = FaceNearest.Search(s2, p1, _dstRef, tolerance, _boxDistance);
        _onBoundary = Math.Min(_onBoundary, outcome.OnBoundary);
        if (outcome.Nearest is { } foot && foot.Distance < _dstRef - _eps)
        {
            // This pair's solutions so far are the extrema's, all further than the foot
            seqSolShape1.Clear();
            seqSolShape2.Clear();
            _dstRef = foot.Distance;
            _modif = true;
            seqSolShape1.Append(new SolutionElem(foot.Distance, p1, SupportType.IsVertex, s1));
            seqSolShape2.Append(new SolutionElem(foot.Distance, foot.Point, SupportType.IsInFace, s2, foot.U, foot.V));
        }

        if (!outcome.Proven)
        {
            _unproven = Math.Min(_unproven, outcome.Lower);
        }
    }

    //=================================================================================================

    /// <summary>The minimum distance between two edges.</summary>
    private void Perform(in Edge s1,
                         in Edge s2,
                         NCollection_Sequence<SolutionElem> seqSolShape1,
                         NCollection_Sequence<SolutionElem> seqSolShape2)
    {
        if (Tool.Degenerated(s1) || Tool.Degenerated(s2))
        {
            return;
        }

        double dstRef = _dstRef;

        var ext = new DistanceExtCC(s1, s2);
        int nbExtrema = ext.IsDone ? (ext.IsParallel ? 0 : ext.ExtCount) : 0;
        if (nbExtrema > 0)
        {
            // Search minimum distance Dstmin
            int i;
            double dstmin = ext.SquareDistance(1);
            for (i = 2; i <= nbExtrema; i++)
            {
                double sDst = ext.SquareDistance(i);
                if (sDst < dstmin)
                {
                    dstmin = sDst;
                }
            }
            dstmin = Math.Sqrt(dstmin);
            if (NoFurther(dstmin, _dstRef, _eps))
            {
                Point3D pt1, pt2;
                double epsP = global::Kerf.Engine.Foundation.Precision.PConfusion();

                for (i = 1; i <= nbExtrema; i++)
                {
                    if (Math.Abs(dstmin - Math.Sqrt(ext.SquareDistance(i))) < _eps)
                    {
                        pt1 = ext.PointOnE1(i);
                        pt2 = ext.PointOnE2(i);
                        if (TRI_SOLUTION(seqSolShape1, pt1) || TRI_SOLUTION(seqSolShape2, pt2))
                        {
                            // Check if the parameters do not correspond to a vertex
                            double t1 = ext.ParameterOnE1(i);
                            double t2 = ext.ParameterOnE2(i);

                            if (!IsOnBoundary(s1, pt1, t1, epsP) && !IsOnBoundary(s2, pt2, t2, epsP))
                            {
                                if (_dstRef > dstmin)
                                {
                                    _dstRef = dstmin;
                                }
                                _modif = true;
                                var sol1 = new SolutionElem(dstmin, pt1, SupportType.IsOnEdge, s1, t1);
                                var sol2 = new SolutionElem(dstmin, pt2, SupportType.IsOnEdge, s2, t2);
                                seqSolShape1.Append(sol1);
                                seqSolShape2.Append(sol2);
                            }
                        }
                    }
                }
            }
        }

        var seqSolution1 = new NCollection_Sequence<SolutionElem>();
        var seqSolution2 = new NCollection_Sequence<SolutionElem>();

        PERFORM_C0(s1, s2, seqSolution1, seqSolution2, dstRef, ref _dstRef, _eps);

        var seqSol1 = new NCollection_Sequence<SolutionElem>();
        var seqSol2 = new NCollection_Sequence<SolutionElem>();

        if (seqSolution1.Length() > 0 && seqSolution2.Length() > 0)
        {
            MIN_SOLUTION(seqSolution1, seqSolution2, _dstRef, _eps, seqSol1, seqSol2);
        }

        if (!seqSol1.IsEmpty() && !seqSol2.IsEmpty())
        {
            for (int it = 1; it <= seqSol1.Length() && it <= seqSol2.Length(); it++)
            {
                Point3D pt1 = seqSol1.Value(it).Point();
                Point3D pt2 = seqSol2.Value(it).Point();
                if (TRI_SOLUTION(seqSolShape1, pt1) || TRI_SOLUTION(seqSolShape2, pt2))
                {
                    seqSolShape1.Append(seqSol1.Value(it));
                    seqSolShape2.Append(seqSol2.Value(it));
                    _modif = true;
                }
            }
        }
    }

    //=================================================================================================

    /// <summary>The minimum distance between an edge and a face.</summary>
    private void Perform(in Edge s1,
                         in Face s2,
                         NCollection_Sequence<SolutionElem> seqSolShape1,
                         NCollection_Sequence<SolutionElem> seqSolShape2)
    {
        if (Tool.Degenerated(s1))
        {
            return;
        }

        var classifier = FootSide.Classifier();

        var ext = new ExtCF(s1, s2);
        int nbExtrema = ext.IsDone ? (ext.IsParallel ? 0 : ext.ExtCount) : 0;
        if (nbExtrema > 0)
        {
            // Search minimum distance Dstmin
            int i;
            double dstmin = ext.SquareDistance(1);
            for (i = 2; i <= nbExtrema; i++)
            {
                double sDst = ext.SquareDistance(i);
                if (sDst < dstmin)
                {
                    dstmin = sDst;
                }
            }
            dstmin = Math.Sqrt(dstmin);
            if (NoFurther(dstmin, _dstRef, _eps))
            {
                double u, v;
                double tol = FootSide.Tolerance(s2);

                Point3D pt1, pt2;
                double epsP = global::Kerf.Engine.Foundation.Precision.PConfusion();

                for (i = 1; i <= nbExtrema; i++)
                {
                    if (Math.Abs(dstmin - Math.Sqrt(ext.SquareDistance(i))) < _eps)
                    {
                        pt1 = ext.PointOnEdge(i);
                        pt2 = ext.PointOnFace(i);
                        if (TRI_SOLUTION(seqSolShape1, pt1) || TRI_SOLUTION(seqSolShape2, pt2))
                        {
                            // Check if the parameter does not correspond to a vertex
                            double t1 = ext.ParameterOnEdge(i);
                            if (!IsOnBoundary(s1, pt1, t1, epsP))
                            {
                                ext.ParameterOnFace(i, out u, out v);
                                var puv = new Point2D(u, v);
                                classifier.Perform(s2, puv, tol);
                                NoteBoundary(classifier.State(), dstmin, classifier.IsUndecided);
                                if (classifier.State() == In)
                                {
                                    if (_dstRef > dstmin)
                                    {
                                        _dstRef = dstmin;
                                    }
                                    _modif = true;
                                    var sol1 = new SolutionElem(dstmin, pt1, SupportType.IsOnEdge, s1, t1);
                                    var sol2 = new SolutionElem(dstmin, pt2, SupportType.IsInFace, s2, classifier.At.X, classifier.At.Y);
                                    seqSolShape1.Append(sol1);
                                    seqSolShape2.Append(sol2);
                                }
                            }
                        }
                    }
                }
            }
        }

        double first, last;
        Curve3D? pCurv = Tool.Curve(s1, out first, out last);

        if (pCurv is null)
        {
            return;
        }

        if (pCurv.Continuity == C0)
        {
            var seqSolution1 = new NCollection_Sequence<SolutionElem>();
            var seqSolution2 = new NCollection_Sequence<SolutionElem>();

            var adaptorCurve = new CurveAdaptor(pCurv, first, last);
            int nbIntervals = adaptorCurve.NbIntervals(C1);

            var arrInter = new NCollection_Array1<double>(1, 1 + nbIntervals);
            adaptorCurve.Intervals(arrInter, C1);

            double u, v;
            double tol = FootSide.Tolerance(s2);

            // Kerf (decision 2745): one extrema of the face for every interval's end, as ExtPF is made to be used (initialised
            // with the face, then performed with each vertex); OCCT makes one for each end, whose sample grid of the face is
            // the same each time, and Perform sets the rest afresh, so each end gets the same, bit for bit
            var extPF = new ExtPF { ForDistance = true };
            extPF.Initialize(s2);

            int i;
            for (i = 1; i <= arrInter.Length(); i++)
            {
                double parameter = arrInter[i];
                Point3D pnt = adaptorCurve.Value(parameter);
                // a local vertex, never handed out: not frozen
                Vertex v1 = new MakeVertex(pnt).InternalVertex();

                extPF.Perform(v1, s2);
                int nbExtremaPF = extPF.IsDone ? extPF.ExtCount : 0;
                if (nbExtremaPF > 0)
                {
                    // Search minimum distance Dstmin
                    int ii;
                    double dstmin = extPF.SquareDistance(1);
                    for (ii = 2; ii <= nbExtremaPF; ii++)
                    {
                        double sDst = extPF.SquareDistance(ii);
                        if (sDst < dstmin)
                        {
                            dstmin = sDst;
                        }
                    }
                    dstmin = Math.Sqrt(dstmin);

                    if (NoFurther(dstmin, _dstRef, _eps))
                    {
                        for (ii = 1; ii <= nbExtremaPF; ii++)
                        {
                            if (Math.Abs(dstmin - Math.Sqrt(extPF.SquareDistance(ii))) < _eps)
                            {
                                // Check if the parameter does not correspond to a vertex
                                extPF.Parameter(ii, out u, out v);
                                var puv = new Point2D(u, v);
                                classifier.Perform(s2, puv, tol);
                                NoteBoundary(classifier.State(), dstmin, classifier.IsUndecided);
                                if (classifier.State() == In)
                                {
                                    if (_dstRef > dstmin)
                                    {
                                        _dstRef = dstmin;
                                    }
                                    _modif = true;
                                    var sol1 = new SolutionElem(dstmin, pnt, SupportType.IsOnEdge, s1, parameter);
                                    var sol2 = new SolutionElem(dstmin, extPF.Point(ii), SupportType.IsInFace, s2, classifier.At.X, classifier.At.Y);
                                    seqSolution1.Append(sol1);
                                    seqSolution2.Append(sol2);
                                }
                            }
                        }
                    }
                }
            }

            var seqSol1 = new NCollection_Sequence<SolutionElem>();
            var seqSol2 = new NCollection_Sequence<SolutionElem>();
            if (seqSolution1.Length() > 0 && seqSolution2.Length() > 0)
            {
                MIN_SOLUTION(seqSolution1, seqSolution2, _dstRef, _eps, seqSol1, seqSol2);
            }

            if (!seqSol1.IsEmpty() && !seqSol2.IsEmpty())
            {
                seqSolShape1.Append(seqSol1);
                seqSolShape2.Append(seqSol2);
            }
        }
    }

    //=================================================================================================

    /// <summary>The minimum distance between two faces.</summary>
    private void Perform(in Face s1,
                         in Face s2,
                         NCollection_Sequence<SolutionElem> seqSolShape1,
                         NCollection_Sequence<SolutionElem> seqSolShape2)
    {
        var ext = new ExtFF(s1, s2);
        int nbExtrema = ext.IsDone ? (ext.IsParallel ? 0 : ext.ExtCount) : 0;
        if (nbExtrema > 0)
        {
            // Search minimum distance Dstmin
            int i;
            double dstmin = ext.SquareDistance(1);
            for (i = 2; i <= nbExtrema; i++)
            {
                double sDst = ext.SquareDistance(i);
                if (sDst < dstmin)
                {
                    dstmin = sDst;
                }
            }
            dstmin = Math.Sqrt(dstmin);
            if (NoFurther(dstmin, _dstRef, _eps))
            {
                double tol1 = FootSide.Tolerance(s1);
                double tol2 = FootSide.Tolerance(s2);

                Point3D pt1, pt2;
                Point2D puv;
                double u1, v1, u2, v2;
                FaceClassifier classifier = FootSide.Classifier(), classifier2 = FootSide.Classifier();

                for (i = 1; i <= nbExtrema; i++)
                {
                    if (Math.Abs(dstmin - Math.Sqrt(ext.SquareDistance(i))) < _eps)
                    {
                        pt1 = ext.PointOnFace1(i);
                        pt2 = ext.PointOnFace2(i);
                        if (TRI_SOLUTION(seqSolShape1, pt1) || TRI_SOLUTION(seqSolShape2, pt2))
                        {
                            // Check if the parameter does not correspond to a vertex
                            ext.ParameterOnFace1(i, out u1, out v1);
                            puv = new Point2D(u1, v1);
                            classifier.Perform(s1, puv, tol1);
                            Containment side1 = classifier.State();
                            if (side1 == On)
                            {
                                ext.ParameterOnFace2(i, out u2, out v2);
                                classifier2.Perform(s2, new Point2D(u2, v2), tol2);
                                NoteBoundary(classifier2.State() == In ? On : classifier2.State(), dstmin, classifier.IsUndecided || classifier2.IsUndecided);
                            }
                            else if (side1 == In)
                            {
                                ext.ParameterOnFace2(i, out u2, out v2);
                                puv = new Point2D(u2, v2);
                                classifier2.Perform(s2, puv, tol2);
                                NoteBoundary(classifier2.State(), dstmin, classifier2.IsUndecided);
                                if (classifier2.State() == In)
                                {
                                    if (_dstRef > dstmin)
                                    {
                                        _dstRef = dstmin;
                                    }
                                    _modif = true;
                                    var sol1 = new SolutionElem(dstmin, pt1, SupportType.IsInFace, s1, classifier.At.X, classifier.At.Y);
                                    var sol2 = new SolutionElem(dstmin, pt2, SupportType.IsInFace, s2, classifier2.At.X, classifier2.At.Y);
                                    seqSolShape1.Append(sol1);
                                    seqSolShape2.Append(sol2);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
}
