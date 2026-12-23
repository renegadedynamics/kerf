// Port of: src/ModelingAlgorithms/TKFillet/ChFi3d/ChFi3d.hxx
// Port of: src/ModelingAlgorithms/TKFillet/ChFi3d/ChFi3d.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1993-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Legacy.Tools;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Properties;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Measurement;
using Kerf.Engine.Offsets;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Engine.Fillets.Builder_0;
using static Kerf.Geometry.Continuity;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Fillets;

/// <summary>The fillet package's functions: the concavity of the connection of two faces along an edge.</summary>
/// <remarks>
/// The whole of <c>ChFi3d.cxx</c> is ported (unit 7E, for <see cref="Analyse"/>): DefineConnectType,
/// IsTangentFaces, ConcaveSide, both NextSide, SameSide and the file's Correct2dPoint. They reach only
/// <c>ChFi3d_Coefficient</c> of the builders' free functions and <see cref="LegacyTool.Nt"/>, not the fillet
/// builder (plan 1.3).
/// </remarks>
internal static class ChFi3d
{
    //=================================================================================================

    /// <summary>Defines the type of concavity in the edge of connection of two faces.</summary>
    public static TypeOfConcavity DefineConnectType(in Edge e, in Face f1, in Face f2,
                                                           double sinTol, bool correctPoint)
    {
        Surface s1 = Tool.Surface(f1)!;
        Surface s2 = Tool.Surface(f2)!;
        //
        double f, l;
        Curve2D? c1 = Tool.CurveOnSurface(e, f1, out f, out l);
        // For the case of seam edge
        Edge ee = e;
        if (f1.IsSame(f2))
        {
            ee.Reverse();
        }
        Curve2D? c2 = Tool.CurveOnSurface(ee, f2, out f, out l);
        if (c1 is null || c2 is null)
        {
            return TypeOfConcavity.Other;
        }

        EdgeCurveAdaptor c = new(e);
        f = c.FirstParameter();
        l = c.LastParameter();
        //
        double parOnC = 0.5 * (f + l);
        Vector3D t1 = c.DN(parOnC, 1);
        if (t1.MagnitudeSquared <= Constants.Resolution())
        {
            parOnC = IntersectionTools.IntermediatePoint(f, l);
            t1 = c.DN(parOnC, 1);
        }
        if (t1.MagnitudeSquared > Constants.Resolution())
        {
            t1 = t1.Normalized();
        }

        if (BrepTools.OriEdgeInFace(e, f1) == Reversed)
        {
            t1 = t1.Reversed();
        }
        if (f1.Orientation == Reversed)
        {
            t1 = t1.Reversed();
        }

        Point2D p = c1.Value(parOnC);
        Point3D p3;
        Vector3D d1U, d1V;

        if (correctPoint)
        {
            Correct2dPoint(f1, ref p);
        }
        //
        s1.D1(p.X, p.Y, out p3, out d1U, out d1V);
        Vector3D dn1 = d1U.Cross(d1V);
        if (f1.Orientation == Reversed)
        {
            dn1 = dn1.Reversed();
        }

        p = c2.Value(parOnC);
        if (correctPoint)
        {
            Correct2dPoint(f2, ref p);
        }
        s2.D1(p.X, p.Y, out p3, out d1U, out d1V);
        Vector3D dn2 = d1U.Cross(d1V);
        if (f2.Orientation == Reversed)
        {
            dn2 = dn2.Reversed();
        }

        dn1 = dn1.Normalized();
        dn2 = dn2.Normalized();

        Vector3D proVec = dn1.Cross(dn2);
        double normProVec = proVec.Magnitude;
        if (normProVec < sinTol)
        {
            // plane
            if (dn1.Dot(dn2) > 0)
            {
                // Tangent
                return TypeOfConcavity.Tangential;
            }
            else
            {
                // Mixed not finished! (OCCT_DEBUG trace left out)
                return TypeOfConcavity.Convex;
            }
        }
        else
        {
            if (normProVec > Constants.Resolution())
            {
                proVec /= normProVec;
            }
            double prod = t1.Dot(proVec);
            if (prod > 0.0)
            {
                //
                return TypeOfConcavity.Convex;
            }
            else
            {
                // reenters
                return TypeOfConcavity.Concave;
            }
        }
    }

    //=================================================================================================

    /// <summary>True if <paramref name="edge"/> between <paramref name="face1"/> and <paramref name="face2"/> is tangent.</summary>
    public static bool IsTangentFaces(in Edge edge, in Face face1, in Face face2,
                                      Continuity order = G1)
    {
        if (order == G1 && Tool.Continuity(edge, face1, face2) != C0)
        {
            return true;
        }

        // Obtaining of two surfaces from adjacent faces (OCCT does it after the pcurves; either missing is a false).
        Surface? surf1 = Tool.Surface(face1);
        Surface? surf2 = Tool.Surface(face2);

        if (surf1 is null || surf2 is null)
        {
            return false;
        }

        // Two planes further apart in angle than the samples' tolerance: their normals are the same at every sample, so no
        // sample can be tangent, and OCCT's answer is false whatever the pcurves, the samples and the distances; given
        // without the adaptors and samples (unit 15F)
        if (order is G1 or G2 && PlanesApart(surf1, surf2))
        {
            return false;
        }

        double tolC0 = Max(0.001, 1.5 * Tool.Tolerance(edge));

        double first;
        double last;

        Curve2D? c2d1, c2d2;

        if (!face1.IsSame(face2) && Tool.IsClosed(edge, face1)
            && Tool.IsClosed(edge, face2))
        {
            // Find the edge in the face 1: this edge will have correct orientation
            Edge edgeInFace1 = new();
            Face aFace1 = face1;
            aFace1.Orient(Forward);
            Explorer explo = new(aFace1, ShapeKind.Edge);
            for (; explo.More(); explo.Next())
            {
                Edge anEdge = ShapeCasts.Edge(explo.Current());
                if (anEdge.IsSame(edge))
                {
                    edgeInFace1 = anEdge;
                    break;
                }
            }
            if (edgeInFace1.IsDefault)
            {
                return false;
            }

            c2d1 = Tool.CurveOnSurface(edgeInFace1, aFace1, out first, out last);
            Face aFace2 = face2;
            aFace2.Orient(Forward);
            edgeInFace1.Reverse();
            c2d2 = Tool.CurveOnSurface(edgeInFace1, aFace2, out first, out last);
        }
        else
        {
            // Obtaining of pcurves of edge on two faces.
            c2d1 = Tool.CurveOnSurface(edge, face1, out first, out last);
            // For the case of seam edge
            Edge ee = edge;
            if (face1.IsSame(face2))
            {
                ee.Reverse();
            }
            c2d2 = Tool.CurveOnSurface(ee, face2, out first, out last);
        }

        if (c2d1 is null || c2d2 is null)
        {
            return false;
        }

        // Computation of the number of samples on the edge.
        // (OCCT copies the adaptors into handles; the port makes them on the faces directly.)
        FaceSurfaceAdaptor bahs1 = new(face1);
        FaceSurfaceAdaptor bahs2 = new(face2);
        BrepTopolTool tool1 = new(bahs1);
        BrepTopolTool tool2 = new(bahs2);
        int nbSamples1 = tool1.NbSamples();
        int nbSamples2 = tool2.NbSamples();
        int nbSamples = Max(nbSamples1, nbSamples2);

        // Computation of the continuity.
        double par;
        double delta = (last - first) / (nbSamples - 1);
        int i, nbNotDone = 0;

        // Each sample analysed in the same object, with its local properties in the same two, each set afresh as a new one
        // would be (unit 19C): they were three new objects a sample
        var cont = new SurfaceContinuity(new SLProps(0, TangencyResolution), new SLProps(0, TangencyResolution),
                                         TangencyResolution, tolC0, 0.1, 0.1, TangencyAngle);
        for (i = 1, par = first; i <= nbSamples; i++, par += delta)
        {
            if (i == nbSamples)
            {
                par = last;
            }

            cont.AnalyseAt(c2d1, c2d2, par, surf1, surf2, order);
            if (!cont.IsDone)
            {
                if (order == C2 && cont.StatusError() == StatusErrorType.NullSecondDerivative)
                {
                    continue;
                }

                nbNotDone++;
                continue;
            }

            if (order == G1)
            {
                if (!cont.IsG1())
                {
                    return false;
                }
            }
            else if (!cont.IsG2())
            {
                return false;
            }
        }

        if (nbNotDone == nbSamples)
        {
            return false;
        }

        // Compare normals of tangent faces in the middle point
        double midPar = (first + last) / 2.0;
        Point2D uv1 = c2d1.Value(midPar);
        Point2D uv2 = c2d2.Value(midPar);
        Direction3D normal1 = new(), normal2 = new();
        LegacyTool.Nt(uv1, face1, ref normal1);
        LegacyTool.Nt(uv2, face2, ref normal2);
        double dot = normal1.Dot(normal2);
        return dot >= 0.0;
    }

    //=================================================================================================

    /// <summary>
    /// Whether ChFi3d takes <paramref name="edge"/> between <paramref name="face1"/> and <paramref name="face2"/> as smooth,
    /// so that it rounds nothing there and makes no contour of it: its stored continuity is G1 or more, or its faces are
    /// tangent within <see cref="SmoothAngle"/> all along it (upstream 3f3d32d9f3's <c>isRegularEdge</c>, with Kerf's angle;
    /// decision 2973).
    /// </summary>
    /// <remarks>
    /// The test that chooses the edges to round, and the one that says an edge asked for was rightly left out. OCCT 8.0.1
    /// chose with <see cref="IsTangentFaces(in Edge, in Face, in Face, Continuity)"/>, tangent within 0.1 radians, which left a
    /// corner that turns by less (5.7 degrees) unrounded; that test still decides how a contour runs on along tangent edges.
    /// </remarks>
    public static bool IsRegularEdge(in Edge edge, in Face face1, in Face face2) =>
        Tool.Continuity(edge, face1, face2) >= G1 || IsTangentFacesWithin(edge, face1, face2, SmoothAngle);

    /// <summary>
    /// The angle within which faces stored C0 are smooth for <see cref="IsRegularEdge"/>: 1e-6 radians, where upstream takes
    /// <c>Precision::Angular</c>, 1e-12. Faces made tangent by an intersection (a Boolean's, or Kerf's own fillet tools') meet
    /// within some 1e-7 radians, not 1e-12, and taking them as corners sent ChFi3d along them, where it failed (decision 2973).
    /// Left as it is, a corner of less than this differs from its fillet of radius r by r·θ²/8, under r·1.3e-13, and from its
    /// chamfer of length d by d·θ/2, under d·5e-7.
    /// </summary>
    internal const double SmoothAngle = 1e-6;

    /// <summary>
    /// Whether the faces are tangent (G1, their oriented normals within <paramref name="angularTolerance"/>) all along
    /// <paramref name="edge"/>, sampled as the surfaces' complexity asks and in every interval of the pcurves' and surfaces'
    /// continuity: upstream 3f3d32d9f3's five-argument <c>ChFi3d::IsTangentFaces</c> for G1, which ignores the stored
    /// continuity. Its G2 form needs upstream's rewrite of <c>LocalAnalysis_SurfaceContinuity</c>, not ported (decision 2973).
    /// </summary>
    public static bool IsTangentFacesWithin(in Edge edge, in Face face1, in Face face2, double angularTolerance)
    {
        if (!double.IsFinite(angularTolerance) || angularTolerance < 0.0 || angularTolerance >= Math.PI / 2.0 || edge.IsDefault || face1.IsDefault
            || face2.IsDefault || (face1.IsSame(face2) && !Tool.IsClosed(edge, face1)))
        {
            return false;
        }

        // Each surface representation can deviate from the common edge within its tolerance
        double tolC0 = 2.0 * Tool.Tolerance(edge);
        if (FacePCurves(edge, face1, face2) is not { } curves)
        {
            return false;
        }

        // Both representations must cover the same parameter range
        if (Math.Abs(curves.First1 - curves.First2) > Precision.PConfusion() || Math.Abs(curves.Last1 - curves.Last2) > Precision.PConfusion())
        {
            return false;
        }
        double first = Math.Max(curves.First1, curves.First2);
        double last = Math.Min(curves.Last1, curves.Last2);
        if (first >= last)
        {
            return false;
        }

        // The surfaces placed as their faces are (BRep_Tool::Surface with its location; upstream keeps a common rigid
        // placement, which gives the same normals)
        Surface? surf1 = Tool.Surface(face1);
        Surface? surf2 = Tool.Surface(face2);
        if (surf1 is null || surf2 is null)
        {
            return false;
        }

        var props1 = new global::Kerf.Engine.Geometry.Properties.SLProps(surf1, 1, Precision.Confusion());
        var props2 = new global::Kerf.Engine.Geometry.Properties.SLProps(surf2, 1, Precision.Confusion());
        double squareTolC0 = tolC0 * tolC0;
        double sinTolG1 = Math.Sin(angularTolerance);
        double squareSinTolG1 = sinTolG1 * sinTolG1;
        double orientation = (face1.Orientation == Reversed) == (face2.Orientation == Reversed) ? 1.0 : -1.0;
        Curve2D c2d1 = curves.Curve1, c2d2 = curves.Curve2;
        bool IsTangent(double parameter)
        {
            bool isEndPoint = parameter == first || parameter == last;
            Point2D uv1 = c2d1.Value(parameter);
            Point2D uv2 = c2d2.Value(parameter);
            props1.SetParameters(uv1.X, uv1.Y);
            props2.SetParameters(uv2.X, uv2.Y);
            // Positional continuity remains mandatory even at a singular endpoint
            if (!(props1.Value().DistanceSquaredTo(props2.Value()) <= squareTolC0))
            {
                return false;
            }
            if (!props1.IsNormalDefined || !props2.IsNormalDefined)
            {
                return isEndPoint;
            }
            // Cross products resolve tiny angles where cosine rounds to 1; the dot product tells aligned from opposed normals
            Vector3D normal1 = new(props1.Normal()), normal2 = new(props2.Normal());
            return orientation * normal1.Dot(normal2) > 0.0 && normal1.Cross(normal2).MagnitudeSquared <= squareSinTolG1;
        }

        // Reject the common non-tangent case before building interval and sampling tools. This point is skipped when
        // encountered again in the sample grid
        double middle = 0.5 * first + 0.5 * last;
        if (middle == first || middle == last || !IsTangent(middle))
        {
            return false;
        }

        // Split at internal continuity breaks; sampling is not a certified bound
        var parameters = new List<double>();
        AppendContinuityIntervals(c2d1, surf1, first, last, parameters);
        AppendContinuityIntervals(c2d2, surf2, first, last, parameters);
        parameters.Sort();

        int nbSamples = new BrepTopolTool(new FaceSurfaceAdaptor(face1)).NbSamples();
        if (!face1.IsSame(face2))
        {
            nbSamples = Math.Max(nbSamples, new BrepTopolTool(new FaceSurfaceAdaptor(face2)).NbSamples());
        }
        // Preserve the sampling density, with a midpoint in every interval
        nbSamples = Math.Max(3, nbSamples) | 1;
        for (int index = 0; index <= parameters.Count; index++)
        {
            double start = index == 0 ? first : parameters[index - 1];
            double end = index == parameters.Count ? last : parameters[index];
            if (start == end)
            {
                continue;
            }
            // A shared interval boundary has already been evaluated by its predecessor
            for (int sample = index == 0 ? 0 : 1; sample < nbSamples; sample++)
            {
                double ratio = (double)sample / (nbSamples - 1);
                double parameter = (1.0 - ratio) * start + ratio * end;
                if (parameter != middle && !IsTangent(parameter))
                {
                    return false;
                }
            }
        }
        return true;
    }

    // The pcurves of the common edge on its two faces and their ranges: for a seam of one face, its two; for an edge closed on
    // both, the first face's occurrence and its reverse, as the three-argument form takes them
    private static (Curve2D Curve1, Curve2D Curve2, double First1, double Last1, double First2, double Last2)? FacePCurves(in Edge edge, in Face face1, in Face face2)
    {
        Edge edge1 = edge, edge2 = edge;
        Face aFace1 = face1, aFace2 = face2;
        if (face1.IsSame(face2))
        {
            edge2.Reverse();
        }
        else if (Tool.IsClosed(edge, face1) && Tool.IsClosed(edge, face2))
        {
            aFace1.Orient(Forward);
            aFace2.Orient(Forward);
            edge1 = new Edge();
            for (Explorer edges = new(aFace1, ShapeKind.Edge); edges.More(); edges.Next())
            {
                if (edges.Current().IsSame(edge))
                {
                    edge1 = ShapeCasts.Edge(edges.Current());
                    break;
                }
            }
            if (edge1.IsDefault)
            {
                return null;
            }
            edge2 = edge1;
            edge2.Reverse();
        }
        Curve2D? curve1 = Tool.CurveOnSurface(edge1, aFace1, out double first1, out double last1);
        Curve2D? curve2 = Tool.CurveOnSurface(edge2, aFace2, out double first2, out double last2);
        return curve1 is null || curve2 is null ? null : (curve1, curve2, first1, last1, first2, last2);
    }

    // The internal continuity breaks of a pcurve and its supporting surface, inside the range. Kerf (decision 83402): every
    // knot of the one and crossing of the other's knot lines, not the breaks of CN alone: a spline smooth enough at its
    // knots is called CN whole, and a bend between two of its samples passed for tangent
    private static void AppendContinuityIntervals(Curve2D pcurve, Surface surface, double first, double last, List<double> parameters)
    {
        var along = new CurveAdaptor2D(pcurve, first, last);
        var under = new SurfaceAdaptor(surface);
        if (along.NbIntervals(KnotSpans.EveryKnot) == 1 && under.NbUIntervals(KnotSpans.EveryKnot) == 1 && under.NbVIntervals(KnotSpans.EveryKnot) == 1)
        {
            return;
        }
        NCollection_Array1<double> intervals = KnotSpans.Of(new CurveOnSurface(along, under));
        for (int i = intervals.Lower(); i <= intervals.Upper(); i++)
        {
            double parameter = intervals[i];
            if (parameter > first && parameter < last)
            {
                parameters.Add(parameter);
            }
        }
    }

    // The resolution and the angular tolerance of IsTangentFaces' samples
    private const double TangencyResolution = 0.001;
    private const double TangencyAngle = 0.1;

    // True if both surfaces are planes whose normals, as a sample of SurfaceContinuity computes them, are further apart
    // than TangencyAngle: a plane's derivatives, and so its normal, don't depend on the parameters
    private static bool PlanesApart(Surface surf1, Surface surf2)
    {
        if (surf1 is not PlaneSurface || surf2 is not PlaneSurface)
        {
            return false;
        }

        var props1 = new global::Kerf.Engine.Geometry.Properties.SLProps(surf1, 0.0, 0.0, 1, TangencyResolution);
        var props2 = new global::Kerf.Engine.Geometry.Properties.SLProps(surf2, 0.0, 0.0, 1, TangencyResolution);
        if (!props1.IsNormalDefined || !props2.IsNormalDefined)
        {
            return false;
        }

        // SurfaceContinuity's G1 angle: the angle between the normals, folded into [0, pi/2]
        double angle = props1.Normal().AngleRadiansTo(props2.Normal());
        if (angle > Math.PI / 2)
        {
            angle = Math.PI - angle;
        }

        return angle > TangencyAngle;
    }

    //=======================================================================
    // function : ConcaveSide
    // purpose  : calculate the concave face at the neighborhood of the border of
    //           2 faces.
    //=======================================================================

    /// <summary>
    /// Returns Reversed in <paramref name="or1"/> and (or) <paramref name="or2"/> if the concave edge defined by the
    /// interior of the faces of <paramref name="s1"/> and <paramref name="s2"/>, in the neighbourhood of their boundary
    /// <paramref name="e"/>, is opposite to the normal of their surface. The faces' orientations are not taken into
    /// account. Returns 0 if the calculation fails (tangency), otherwise the number of the choice of fillet or chamfer
    /// matching the orientations computed and the tangent to the guide line read on <paramref name="e"/>.
    /// </summary>
    public static int ConcaveSide(FaceSurfaceAdaptor s1, FaceSurfaceAdaptor s2, in Edge e,
                                  out Orientation or1, out Orientation or2)
    {
        int choixConge;
        or1 = or2 = Forward;
        EdgeCurveAdaptor ce = new(e);
        double first = ce.FirstParameter();
        double last = ce.LastParameter();
        double par = 0.691254 * first + 0.308746 * last;

        Point3D pt, pt1, pt2;
        Vector3D tgE, tgE1, tgE2, ns1, ns2, dint1, dint2;
        Face f1 = s1.Face();
        Face f2 = s2.Face();
        // F1.Orientation(TopAbs_FORWARD);
        // F2.Orientation(TopAbs_FORWARD);

        ce.D1(par, out pt, out tgE);
        tgE = tgE.Normalized();
        tgE2 = tgE1 = tgE;
        if (e.Orientation == Reversed)
        {
            tgE = tgE.Reversed();
        }

        Edge e1 = e, e2 = e;
        e1.Orient(Forward);
        e2.Orient(Forward);

        if (f1.IsSame(f2) && Tool.IsClosed(e, f1))
        {
            e2.Orient(Reversed);
            tgE2 = tgE2.Reversed();
        }
        else
        {
            Explorer exp = new();
            bool found = false;
            for (exp.Init(f1, ShapeKind.Edge); exp.More() && !found; exp.Next())
            {
                if (e.IsSame(ShapeCasts.Edge(exp.Current())))
                {
                    if (exp.Current().Orientation == Reversed)
                    {
                        tgE1 = tgE1.Reversed();
                    }
                    found = true;
                }
            }
            if (!found)
            {
                return 0;
            }
            found = false;
            for (exp.Init(f2, ShapeKind.Edge); exp.More() && !found; exp.Next())
            {
                if (e.IsSame(ShapeCasts.Edge(exp.Current())))
                {
                    if (exp.Current().Orientation == Reversed)
                    {
                        tgE2 = tgE2.Reversed();
                    }
                    found = true;
                }
            }
            if (!found)
            {
                return 0;
            }
        }
        EdgeCurve2DAdaptor pc1 = new(e1, f1);
        EdgeCurve2DAdaptor pc2 = new(e2, f2);
        Point2D p2d1, p2d2;
        Vector3D du1, dv1, du2, dv2;
        p2d1 = pc1.Value(par);
        p2d2 = pc2.Value(par);
        s1.D1(p2d1.X, p2d1.Y, out pt1, out du1, out dv1);
        ns1 = du1.Cross(dv1);
        ns1 = ns1.Normalized();
        if (f1.Orientation == Reversed)
        {
            ns1 = ns1.Reversed();
        }
        s2.D1(p2d2.X, p2d2.Y, out pt2, out du2, out dv2);
        ns2 = du2.Cross(dv2);
        ns2 = ns2.Normalized();
        if (f2.Orientation == Reversed)
        {
            ns2 = ns2.Reversed();
        }

        dint1 = ns1.Cross(tgE1);
        dint2 = ns2.Cross(tgE2);
        double ang = ns1.CrossMagnitude(ns2);
        if (ang > 0.0001 * M_PI)
        {
            double scal = ns2.Dot(dint1);
            if (scal <= 0.0)
            {
                ns2 = ns2.Reversed();
                or2 = Reversed;
            }
            scal = ns1.Dot(dint2);
            if (scal <= 0.0)
            {
                ns1 = ns1.Reversed();
                or1 = Reversed;
            }
        }
        else
        {
            // the faces are locally tangent - this is fake!
            if (dint1.Dot(dint2) < 0.0)
            {
                // This is a forgotten regularity
                Vector3D ddu, ddv, dduv;
                s1.D2(p2d1.X, p2d1.Y, out pt1, out du1, out dv1, out ddu, out ddv, out dduv);
                du1 += (du1.Dot(dint1) < 0) ? -ddu : ddu;
                dv1 += (dv1.Dot(dint1) < 0) ? -ddv : ddv;
                ns1 = du1.Cross(dv1);
                ns1 = ns1.Normalized();
                if (f1.Orientation == Reversed)
                {
                    ns1 = ns1.Reversed();
                }
                s2.D2(p2d2.X, p2d2.Y, out pt2, out du2, out dv2, out ddu, out ddv, out dduv);
                du2 += (du2.Dot(dint2) < 0) ? -ddu : ddu;
                dv2 += (dv2.Dot(dint2) < 0) ? -ddv : ddv;
                ns2 = du2.Cross(dv2);
                ns2 = ns2.Normalized();
                if (f2.Orientation == Reversed)
                {
                    ns2 = ns2.Reversed();
                }

                dint1 = ns1.Cross(tgE1);
                dint2 = ns2.Cross(tgE2);
                ang = ns1.CrossMagnitude(ns2);
                if (ang > 0.0001 * M_PI)
                {
                    double scal = ns2.Dot(dint1);
                    if (scal <= 0.0)
                    {
                        ns2 = ns2.Reversed();
                        or2 = Reversed;
                    }
                    scal = ns1.Dot(dint2);
                    if (scal <= 0.0)
                    {
                        ns1 = ns1.Reversed();
                        or1 = Reversed;
                    }
                }
                else
                {
                    // (OCCT_DEBUG trace "ConcaveSide : no concave face" left out)
                    // This 10 shows that the face at end is in the extension of one of two base faces
                    return 10;
                }
            }
            else
            {
                // here it turns back, the points are taken in faces
                // neither too close nor too far as much as possible.
                double u, v;
                ChFi3d_Coefficient(dint1, du1, dv1, out u, out v);
                p2d1 = p2d1.WithX(p2d1.X + u);
                p2d1 = p2d1.WithY(p2d1.Y + v);
                ChFi3d_Coefficient(dint1, du2, dv2, out u, out v);
                p2d2 = p2d2.WithX(p2d2.X + u);
                p2d2 = p2d2.WithY(p2d2.Y + v);
                s1.D1(p2d1.X, p2d1.Y, out pt1, out du1, out dv1);
                ns1 = du1.Cross(dv1);
                if (f1.Orientation == Reversed)
                {
                    ns1 = ns1.Reversed();
                }
                s2.D1(p2d2.X, p2d2.Y, out pt2, out du2, out dv2);
                ns2 = du2.Cross(dv2);
                if (f2.Orientation == Reversed)
                {
                    ns2 = ns2.Reversed();
                }
                Vector3D vref = new(pt1, pt2);
                if (ns1.Dot(vref) < 0.0)
                {
                    or1 = Reversed;
                }
                if (ns2.Dot(vref) > 0.0)
                {
                    or2 = Reversed;
                }
            }
        }

        if (or1 == Forward)
        {
            if (or2 == Forward)
            {
                choixConge = 1;
            }
            else
            {
                choixConge = 7;
            }
        }
        else
        {
            if (or2 == Forward)
            {
                choixConge = 3;
            }
            else
            {
                choixConge = 5;
            }
        }
        if ((ns1.Cross(ns2)).Dot(tgE) >= 0.0)
        {
            choixConge++;
        }
        return choixConge;
    }

    //=================================================================================================

    /// <summary>
    /// As <see cref="ConcaveSide"/>, with the orientations deduced from the result of <see cref="ConcaveSide"/> on the
    /// first pair of faces of the fillet or chamfer.
    /// </summary>
    public static int NextSide(ref Orientation or1, ref Orientation or2, Orientation orSave1,
                               Orientation orSave2, int choixSave)
    {
        if (or1 == Forward)
        {
            or1 = orSave1;
        }
        else
        {
            or1 = global::Kerf.Engine.Topology.TopAbs.Reverse(orSave1);
        }
        if (or2 == Forward)
        {
            or2 = orSave2;
        }
        else
        {
            or2 = global::Kerf.Engine.Topology.TopAbs.Reverse(orSave2);
        }

        int choixConge;
        if (or1 == Forward)
        {
            if (or2 == Forward)
            {
                choixConge = 1;
            }
            else
            {
                if (choixSave < 0)
                {
                    choixConge = 3;
                }
                else
                {
                    choixConge = 7;
                }
            }
        }
        else
        {
            if (or2 == Forward)
            {
                if (choixSave < 0)
                {
                    choixConge = 7;
                }
                else
                {
                    choixConge = 3;
                }
            }
            else
            {
                choixConge = 5;
            }
        }
        if (Math.Abs(choixSave) % 2 == 0)
        {
            choixConge++;
        }
        return choixConge;
    }

    //=================================================================================================

    /// <summary>As the other NextSide, on an edge only.</summary>
    public static void NextSide(ref Orientation or, Orientation orSave, Orientation orFace)
    {
        if (or == orFace)
        {
            or = orSave;
        }
        else
        {
            or = global::Kerf.Engine.Topology.TopAbs.Reverse(orSave);
        }
    }

    //=================================================================================================

    /// <summary>
    /// While processing a corner, true if two fillets or chamfers making a face have the same concave sides, false if
    /// opposite ones.
    /// </summary>
    public static bool SameSide(Orientation or, Orientation orSave1, Orientation orSave2,
                                Orientation orFace1, Orientation orFace2)
    {
        Orientation o1, o2;
        if (or == orFace1)
        {
            o1 = orSave1;
        }
        else
        {
            o1 = global::Kerf.Engine.Topology.TopAbs.Reverse(orSave1);
        }
        if (or == orFace2)
        {
            o2 = orSave2;
        }
        else
        {
            o2 = global::Kerf.Engine.Topology.TopAbs.Reverse(orSave2);
        }
        return (o1 == o2);
    }

    //=================================================================================================

    private static void Correct2dPoint(in Face f, ref Point2D p2d)
    {
        FaceSurfaceAdaptor bas = new(f, false);
        if (bas.GetType() < SurfaceKind.BezierSurface)
        {
            return;
        }
        //
        const double coeff = 0.01;
        double eps;
        double u1, u2, v1, v2;
        //
        bas.Initialize(f, true);
        u1 = bas.FirstUParameter();
        u2 = bas.LastUParameter();
        v1 = bas.FirstVParameter();
        v2 = bas.LastVParameter();
        if (!(global::Kerf.Engine.Foundation.Precision.IsInfinite(u1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(u2)))
        {
            eps = Max(coeff * (u2 - u1), global::Kerf.Engine.Foundation.Precision.PConfusion());
            if (Math.Abs(p2d.X - u1) < eps)
            {
                p2d = p2d.WithX(u1 + eps);
            }
            if (Math.Abs(p2d.X - u2) < eps)
            {
                p2d = p2d.WithX(u2 - eps);
            }
        }
        if (!(global::Kerf.Engine.Foundation.Precision.IsInfinite(v1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(v2)))
        {
            eps = Max(coeff * (v2 - v1), global::Kerf.Engine.Foundation.Precision.PConfusion());
            if (Math.Abs(p2d.Y - v1) < eps)
            {
                p2d = p2d.WithY(v1 + eps);
            }
            if (Math.Abs(p2d.Y - v2) < eps)
            {
                p2d = p2d.WithY(v2 - eps);
            }
        }
    }
}
