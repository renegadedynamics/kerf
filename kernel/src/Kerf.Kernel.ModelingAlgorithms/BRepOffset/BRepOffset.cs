// Port of: src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset.hxx
// Port of: src/ModelingAlgorithms/TKOffset/BRepOffset/BRepOffset.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1995-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Offsets;

/// <summary>Auxiliary tools for the offset algorithms.</summary>
internal static class BRepOffset
{
    // How far a normal may turn across a line of knots for the offsets of its two sides to meet: by the angle that parts them by the
    // confusion tolerance, and no less than what rounding makes of a smooth surface's
    private const double LeastTurn = 1e-9;

    /// <summary>
    /// Kerf (decision 189301): whether a surface that counts as only C0, by the multiplicity of its knots, is smooth all the same over the
    /// parameters given: its normal doesn't turn across any line of such knots there. A circle written as a quadratic spline (a revolved
    /// spline, a fillet's band, most of what a STEP file holds) has a double knot each quarter turn, and a cubic through points as three
    /// Béziers a triple one at each point, though both are smooth. The offset of such a surface is as whole as that of any C1 one.
    /// </summary>
    internal static bool SmoothAcross(Surface surface, double u0, double u1, double v0, double v1, double offset)
    {
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }
        double turn = Math.Max(LeastTurn, global::Kerf.Engine.Foundation.Precision.Confusion() / Math.Max(Math.Abs(offset), global::Kerf.Engine.Foundation.Precision.Confusion()));
        switch (surface)
        {
            case BSplineSurface spline:
                return !spline.IsUPeriodic && !spline.IsVPeriodic && Smooth(spline, inU: true) && Smooth(spline, inU: false);
            case SweptSurface { BasisCurve: BSplineCurve3D { IsPeriodic: false } curve } swept:
                return swept is ExtrusionSurface ? curve.IsG1(u0, u1, turn) : curve.IsG1(v0, v1, turn);
            default:
                return false;
        }

        // The normals either side of each such line of knots, at more points of each span along it than its degree
        bool Smooth(BSplineSurface s, bool inU)
        {
            (int degree, int along) = inU ? (s.UDegree, s.VDegree) : (s.VDegree, s.UDegree);
            IReadOnlyList<double> knots = inU ? s.UKnots : s.VKnots, others = inU ? s.VKnots : s.UKnots;
            IReadOnlyList<int> multiplicities = inU ? s.UMultiplicities : s.VMultiplicities;
            (double from, double to, double start, double end) = inU ? (u0, u1, v0, v1) : (v0, v1, u0, u1);
            double near = global::Kerf.Engine.Foundation.Precision.PConfusion();
            for (int k = 1; k + 1 < knots.Count; k++)
            {
                if (multiplicities[k] < degree || knots[k] <= from + near || knots[k] >= to - near)
                {
                    continue;
                }
                if (multiplicities[k] > degree)
                {
                    return false;
                }
                for (int span = 0; span + 1 < others.Count; span++)
                {
                    double a = Math.Max(others[span], start), b = Math.Min(others[span + 1], end);
                    int points = b > a ? 2 * along + 3 : 0;
                    for (int i = 0; i < points; i++)
                    {
                        double w = a + (b - a) * (i + 0.5) / points;
                        if (Normal(k, w, span + 1, before: true) is { } one && Normal(k, w, span + 1, before: false) is { } other
                            && !(one.Cross(other).Magnitude <= turn && one.Dot(other) > 0))
                        {
                            return false;
                        }
                    }
                }
            }
            return true;

            // The unit normal on one side of the line of knots, or null at a pole
            Vector3D? Normal(int k, double w, int span, bool before)
            {
                (int first, int last) = before ? (k, k + 1) : (k + 1, k + 2);
                Vector3D du, dv;
                if (inU)
                {
                    s.LocalD1(knots[k], w, first, last, span, span + 1, out _, out du, out dv);
                }
                else
                {
                    s.LocalD1(w, knots[k], span, span + 1, first, last, out _, out du, out dv);
                }
                Vector3D normal = du.Cross(dv);
                return normal.Magnitude > global::Kerf.Engine.Foundation.Precision.Confusion() * Math.Max(du.Magnitude, dv.Magnitude) ? normal / normal.Magnitude : null;
            }
        }
    }

    //=================================================================================================

    /// <summary>
    /// The surface offset from <paramref name="surface"/> by <paramref name="offset"/>: of its own type where possible
    /// (the offset of a plane is a plane), otherwise a Geom_OffsetSurface, made with <paramref name="allowC0"/>.
    /// </summary>
    public static Surface Surface(Surface surface, double offset, out OffsetStatus status,
                                       bool allowC0 = false)
    {
        double tol = global::Kerf.Engine.Foundation.Precision.Confusion();

        status = OffsetStatus.Good;
        Surface? result = null;

        Type theType = surface.GetType();

        if (theType == typeof(PlaneSurface))
        {
            PlaneSurface p = (PlaneSurface)surface;
            Vector3D t = new(p.CoordinateSystem.XDirection.Cross(p.CoordinateSystem.YDirection));
            t *= offset;
            result = p.Translated(t) as PlaneSurface;
        }
        else if (theType == typeof(CylindricalSurface))
        {
            CylindricalSurface c = (CylindricalSurface)surface;
            double radius = c.Radius;
            CoordinateSystem axis = c.CoordinateSystem;
            if (axis.IsRightHanded)
            {
                radius += offset;
            }
            else
            {
                radius -= offset;
            }
            if (radius >= tol)
            {
                result = new CylindricalSurface(axis, radius);
            }
            else if (radius <= -tol)
            {
                axis = axis.Rotated(new Axis3D(axis.Origin, axis.ZDirection), M_PI);
                result = new CylindricalSurface(axis, Math.Abs(radius));
                status = OffsetStatus.Reversed;
            }
            else
            {
                status = OffsetStatus.Degenerated;
            }
        }
        else if (theType == typeof(ConicalSurface))
        {
            ConicalSurface c = (ConicalSurface)surface;
            double alpha = c.SemiAngle.Radians;
            double radius = c.ReferenceRadius + offset * Math.Cos(alpha);
            CoordinateSystem axis = c.CoordinateSystem;
            if (radius >= 0.0)
            {
                Vector3D z = new(axis.ZDirection);
                z *= -offset * Math.Sin(alpha);
                axis = axis.Translated(z);
            }
            else
            {
                radius = -radius;
                Vector3D z = new(axis.ZDirection);
                z *= -offset * Math.Sin(alpha);
                axis = axis.Translated(z);
                axis = axis.Rotated(new Axis3D(axis.Origin, axis.ZDirection), M_PI);
                alpha = -alpha;
            }
            result = new ConicalSurface(axis, alpha, radius);
        }
        else if (theType == typeof(SphericalSurface))
        {
            SphericalSurface s = (SphericalSurface)surface;
            double radius = s.Radius;
            CoordinateSystem axis = s.CoordinateSystem;
            if (axis.IsRightHanded)
            {
                radius += offset;
            }
            else
            {
                radius -= offset;
            }
            if (radius >= tol)
            {
                result = new SphericalSurface(axis, radius);
            }
            else if (radius <= -tol)
            {
                axis = axis.Rotated(new Axis3D(axis.Origin, axis.ZDirection), M_PI);
                axis = axis.ZReversed();
                result = new SphericalSurface(axis, -radius);
                status = OffsetStatus.Reversed;
            }
            else
            {
                status = OffsetStatus.Degenerated;
            }
        }
        else if (theType == typeof(ToroidalSurface))
        {
            ToroidalSurface s = (ToroidalSurface)surface;
            double majorRadius = s.MajorRadius;
            double minorRadius = s.MinorRadius;
            CoordinateSystem axis = s.CoordinateSystem;
            if (minorRadius < majorRadius)
            { // A FINIR
                if (axis.IsRightHanded)
                {
                    minorRadius += offset;
                }
                else
                {
                    minorRadius -= offset;
                }
                if (minorRadius >= tol)
                {
                    result = new ToroidalSurface(axis, majorRadius, minorRadius);
                }
                else if (minorRadius <= -tol)
                {
                    status = OffsetStatus.Reversed;
                }
                else
                {
                    status = OffsetStatus.Degenerated;
                }
            }
        }
        else if (theType == typeof(RevolutionSurface))
        {
        }
        else if (theType == typeof(ExtrusionSurface))
        {
        }
        else if (theType == typeof(BSplineSurface))
        {
        }
        else if (theType == typeof(TrimmedSurface))
        {
            TrimmedSurface s = (TrimmedSurface)surface;
            s.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
            Surface off = global::Kerf.Engine.Offsets.BRepOffset.Surface(s.BasisSurface, offset, out status, allowC0);
            result = new TrimmedSurface(off, u1, u2, v1, v2);
        }
        else if (theType == typeof(OffsetSurface))
        {
        }

        if (result is null)
        {
            result = new OffsetSurface(surface, offset, allowC0);
        }

        return result;
    }

    //=================================================================================================

    /// <summary>
    /// Preprocesses a surface to be offset (a B-spline; OCCT plans Béziers and revolutions of them) by collapsing each
    /// singular side to a single point, so that the normal doesn't flip at the singularity. A side is singular if the
    /// face has a degenerated edge whose vertex holds (by its tolerance) every pole of that side, or if all its poles
    /// fit in a sphere of radius <paramref name="precision"/>. Returns the surface itself or a modified copy.
    /// </summary>
    public static Surface CollapseSingularities(Surface surface, in Face face,
                                                     double precision)
    {
        // check surface type to see if it can be processed
        Type type = surface.GetType();
        if (type != typeof(BSplineSurface))
        {
            // for the moment, only bspline surfaces are treated;
            // in the future, bezier surfaces and surfaces of revolution can be also handled
            return surface;
        }

        // find singularities (vertices of degenerated edges)
        NCollection_List<Point3D> degenPnt = new();
        NCollection_List<double> degenTol = new();
        for (Explorer exp = new(face, ShapeKind.Edge); exp.More(); exp.Next())
        {
            Edge edge = ShapeCasts.Edge(exp.Current());
            if (!Tool.Degenerated(edge))
            {
                continue;
            }
            Exploration.Vertices(edge, out Vertex v1, out Vertex v2);
            if (!v1.IsSame(v2))
            {
                continue;
            }

            degenPnt.Append(Tool.Pnt(v1));
            degenTol.Append(Tool.Tolerance(v1));
        }

        // iterate by sides of the surface
        if (type == typeof(BSplineSurface))
        {
            BSplineSurface bSpline = (BSplineSurface)surface;
            NCollection_Array2<Point3D> poles = bSpline.InternalPoles();

            BSplineSurface? copy = null;

            // iterate by sides: {U=0; V=0; U=1; V=1}
            int[] rowStart = [poles.LowerRow(), poles.LowerRow(), poles.UpperRow(), poles.LowerRow()];
            int[] colStart = [poles.LowerCol(), poles.LowerCol(), poles.LowerCol(), poles.UpperCol()];
            int[] rowStep = [0, 1, 0, 1];
            int[] colStep = [1, 0, 1, 0];
            int[] nbSteps = [poles.RowLength(), poles.ColLength(), poles.RowLength(), poles.ColLength()];
            for (int iSide = 0; iSide < 4; iSide++)
            {
                // compute center of gravity of side poles
                Xyz sum = new();
                for (int iPole = 0; iPole < nbSteps[iSide]; iPole++)
                {
                    sum += poles[rowStart[iSide] + iPole * rowStep[iSide], colStart[iSide] + iPole * colStep[iSide]]
                        .XYZ();
                }
                Point3D center = new(sum / nbSteps[iSide]);

                // determine if all poles of the side fit into:
                bool isCollapsed = true; // aCenter precisely (with gp::Resolution())
                bool isSingular = true;  // aCenter with thePrecision
                bool[] isDegenerated = new bool[degenPnt.Extent()]; // degenerated vertex
                for (int iDegen = 0; iDegen < isDegenerated.Length; ++iDegen)
                {
                    isDegenerated[iDegen] = true;
                }
                for (int iPole = 0; iPole < nbSteps[iSide]; iPole++)
                {
                    Point3D pole = poles[rowStart[iSide] + iPole * rowStep[iSide],
                                          colStart[iSide] + iPole * colStep[iSide]];

                    // distance from CG
                    double distCG = center.DistanceTo(pole);
                    if (distCG > Constants.Resolution())
                    {
                        isCollapsed = false;
                    }
                    if (distCG > precision)
                    {
                        isSingular = false;
                    }

                    // distances from degenerated points
                    NCollection_List<Point3D>.Iterator degPntIt = new(degenPnt);
                    NCollection_List<double>.Iterator degTolIt = new(degenTol);
                    for (int iDegen = 0; iDegen < isDegenerated.Length;
                         degPntIt.Next(), degTolIt.Next(), ++iDegen)
                    {
                        if (isDegenerated[iDegen] && degPntIt.Value().DistanceTo(pole) >= degTolIt.Value())
                        {
                            isDegenerated[iDegen] = false;
                        }
                    }
                }
                if (isCollapsed)
                {
                    continue; // already Ok, nothing to be done
                }

                // decide to collapse the side: either if it is singular with thePrecision,
                // or if it fits into one (and only one) degenerated point
                if (!isSingular)
                {
                    int nbFit = 0;
                    NCollection_List<Point3D>.Iterator degPntIt = new(degenPnt);
                    NCollection_List<double>.Iterator degTolIt = new(degenTol);
                    for (int iDegen = 0; iDegen < isDegenerated.Length; ++iDegen)
                    {
                        if (isDegenerated[iDegen])
                        {
                            // remove degenerated point as soon as it fits at least one side, to prevent total
                            // collapse
                            degenPnt.Remove(degPntIt);
                            degenTol.Remove(degTolIt);
                            nbFit++;
                        }
                        else
                        {
                            degPntIt.Next();
                            degTolIt.Next();
                        }
                    }

                    // if side fits more than one degenerated vertex, do not collapse it
                    // to be on the safe side
                    isSingular = (nbFit == 1);
                }

                // do collapse
                if (isSingular)
                {
                    if (copy is null)
                    {
                        copy = (BSplineSurface)surface.Copy();
                    }
                    for (int iPole = 0; iPole < nbSteps[iSide]; iPole++)
                    {
                        copy.SetPole(rowStart[iSide] + iPole * rowStep[iSide],
                                      colStart[iSide] + iPole * colStep[iSide],
                                      center);
                    }
                }
            }

            if (copy is not null)
            {
                return copy;
            }
        }

        return surface;
    }
}
