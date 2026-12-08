// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BSplineSurface.hxx
// Port of: src/ModelingData/TKGeomBase/GeomBndLib/GeomBndLib_BSplineSurface.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;

using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Bounds.Computation;

/// <summary>
/// Computes bounding box for a B-spline surface (Geom_BSplineSurface): the convex hull of the poles that influence
/// the patch (selected through the knots), grid sampling outside the surface's bounds, sampling + PSO/Powell
/// optimization for <c>BoxOptimal</c>.
/// </summary>
internal sealed class BSplineSurfaceBounds : SurfaceBounds.ISurfaceEvaluator
{
    private readonly BSplineSurface _geom;

    public BSplineSurfaceBounds(BSplineSurface surf)
    {
        _geom = surf;
    }

    public BSplineSurface Geometry() => _geom;

    /// <summary>Compute bounding box for full surface.</summary>
    public Box Box(double tol)
    {
        _geom.ParameterBounds(out double uMin, out double uMax, out double vMin, out double vMax);
        return Box(uMin, uMax, vMin, vMax, tol);
    }

    /// <summary>Compute bounding box for surface patch [theUMin, theUMax] x [theVMin, theVMax].</summary>
    public Box Box(double uMin, double uMax, double vMin, double vMax, double tol)
    {
        Box box = new();
        double pTol = global::Kerf.Engine.Foundation.Precision.Parametric(global::Kerf.Engine.Foundation.Precision.Confusion());

        // The hull of the poles acting over the patch. Kerf (K-40, decision 2846): a periodic direction's range is taken
        // wherever it lies, across the seam or past the stored period, by whole periods (PoleWindow). Kerf (decision 2683):
        // a non-periodic direction's range past its knots is the surface continued there, bounded by the continuation's own
        // poles beside the poles of the part inside the knots; OCCT samples a grid past the knots by more than the
        // parametric tolerance, which the surface bulges past, and within it takes the poles alone, which don't hold the
        // continuation's sliver
        List<Row> uRows = Rows(alongU: true, uMin, uMax, pTol);
        List<Row> vRows = Rows(alongU: false, vMin, vMax, pTol);
        NCollection_Array2<Point3D> poles = _geom.InternalPoles();
        bool rational = _geom.IsURational || _geom.IsVRational;
        // The poles of the part inside the knots, then each continuation's, by its end (Row.End: 0 inside, 1 low, 2 high)
        var sliver = new List<Point3D>[4];
        foreach (Row ur in uRows)
        {
            foreach (Row vr in vRows)
            {
                if (ur.Weights is null && vr.Weights is null)
                {
                    box.Add(poles[ur.First, vr.First]);
                    continue;
                }
                // A pole of a continuation: a combination of the surface's weighted poles
                double x = 0, y = 0, z = 0, w = 0;
                for (int a = 0; a < ur.Count; a++)
                {
                    double cu = ur.Weights is null ? 1 : ur.Weights[a];
                    for (int b = 0; b < vr.Count; b++)
                    {
                        double c = cu * (vr.Weights is null ? 1 : vr.Weights[b]);
                        int i = ur.First + a, j = vr.First + b;
                        double pw = rational ? _geom.Weight(i, j) : 1;
                        Point3D p = poles[i, j];
                        (x, y, z, w) = (x + c * pw * p.X, y + c * pw * p.Y, z + c * pw * p.Z, w + c * pw);
                    }
                }
                if (!(w > 0) || !double.IsFinite(x + y + z + w))
                {
                    // A continued weight not positive: the hull proves nothing, so the box is the whole space, never short
                    box.Open(BoxSides.Whole, BoxOpening.Fallback("a continuation past its knots through a zero of its weight, which no finite box holds"));
                    return box;
                }
                var pole = new Point3D(x / w, y / w, z / w);
                // A corner's pole belongs to both its ends' slivers
                if (ur.End != 0)
                {
                    (sliver[ur.End - 1] ??= []).Add(pole);
                }
                if (vr.End != 0)
                {
                    (sliver[vr.End + 1] ??= []).Add(pole);
                }
            }
        }
        // Each overhang on its knot where it is proved rounding that the box's growth holds (decision 2685), so a face read
        // from a file is bounded bit for bit as OCCT bounds it; otherwise its continuation's poles are in the box
        _geom.ParameterBounds(out double a1, out double a2, out double b1, out double b2);
        (double Knot, double Far, double Overhang)[] ends =
        [
            (a1, uMax, a1 - uMin), (a2, uMin, uMax - a2), (b1, vMax, b1 - vMin), (b2, vMin, vMax - b2),
        ];
        Box inside = box;
        bool[] kept = new bool[4];
        for (int e = 0; e < 4; e++)
        {
            kept[e] = sliver[e] is { } slice && !KnotContinuation.OnTheKnot(ends[e].Knot, ends[e].Far, ends[e].Overhang, inside, slice, tol);
        }
        foreach (Row ur in uRows)
        {
            foreach (Row vr in vRows)
            {
                if (ur.End == 0 && vr.End == 0)
                {
                    continue;
                }
                // A corner of a kept end and one on its knot is in the kept end's sliver, so kept
                if ((ur.End != 0 && kept[ur.End - 1]) || (vr.End != 0 && kept[vr.End + 1]))
                {
                    box.Add(Continued(ur, vr, poles, rational));
                }
            }
        }
        box.Enlarge(tol);
        return box;
    }

    // The pole of the bounding net at a pair of rows, one of them at least a continuation's
    private Point3D Continued(Row ur, Row vr, NCollection_Array2<Point3D> poles, bool rational)
    {
        double x = 0, y = 0, z = 0, w = 0;
        for (int a = 0; a < ur.Count; a++)
        {
            double cu = ur.Weights is null ? 1 : ur.Weights[a];
            for (int b = 0; b < vr.Count; b++)
            {
                double c = cu * (vr.Weights is null ? 1 : vr.Weights[b]);
                int i = ur.First + a, j = vr.First + b;
                double pw = rational ? _geom.Weight(i, j) : 1;
                Point3D p = poles[i, j];
                (x, y, z, w) = (x + c * pw * p.X, y + c * pw * p.Y, z + c * pw * p.Z, w + c * pw);
            }
        }
        return new Point3D(x / w, y / w, z / w);
    }

    // A pole of one direction's bounding net: a pole of the surface (Weights null, Count 1), or a pole of a continuation past
    // the knots, Weights giving the combination of Count poles from First, End saying which (1 the low end, 2 the high)
    private readonly record struct Row(int First, int Count, double[]? Weights, int End = 0);

    // The bounding net's poles of one direction over [from, to]: the poles acting over its part inside the knots, by
    // PoleWindow (wrapped round a periodic direction), and, past a non-periodic direction's knots, each end's continuation
    private List<Row> Rows(bool alongU, double from, double to, double pTol)
    {
        var rows = new List<Row>();
        bool periodic = alongU ? _geom.IsUPeriodic : _geom.IsVPeriodic;
        int degree = alongU ? _geom.UDegree : _geom.VDegree;
        int count = alongU ? _geom.UControlPointCount : _geom.VControlPointCount;
        NCollection_Array1<double> knots = alongU ? _geom.InternalUKnots() : _geom.InternalVKnots();
        // The surface's own bounds, the flat knots' [degree] and [pole count]: on unclamped knots (an end knot of multiplicity
        // below degree + 1) they lie inside the first and last knots, and past them the surface is its end span continued
        _geom.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        double first = alongU ? u1 : v1, last = alongU ? u2 : v2;
        double inFrom = periodic ? from : Math.Max(from, first), inTo = periodic ? to : Math.Min(to, last);
        if (inTo >= inFrom)
        {
            // Never null: the range given is inside a non-periodic direction's bounds
            PoleWindow window = PoleWindow.Of(knots, alongU ? _geom.InternalUMultiplicities() : _geom.InternalVMultiplicities(), degree,
                                              count, periodic, inFrom, inTo, pTol)!.Value;
            for (int i = window.First; i <= window.Last; i++)
            {
                rows.Add(new Row(window.Pole(i), 1, null));
            }
        }
        if (!periodic && (from < first || to > last))
        {
            IReadOnlyList<double> flat = alongU ? _geom.UKnotSequence : _geom.VKnotSequence;
            foreach (KnotContinuation.Overhang part in KnotContinuation.Of(degree, flat, count, from, to))
            {
                double[,] m = KnotContinuation.Weights(degree, flat, part);
                for (int i = 0; i <= degree; i++)
                {
                    var weights = new double[degree + 1];
                    for (int r = 0; r <= degree; r++)
                    {
                        weights[r] = m[i, r];
                    }
                    // Flat knot index Span holds poles Span − degree to Span, counted from 0; the surface's from 1
                    rows.Add(new Row(part.Span - degree + 1, degree + 1, weights, part.A < first ? 1 : 2));
                }
            }
        }
        return rows;
    }

    /// <summary>Compute precise bounding box for full surface.</summary>
    public Box BoxOptimal(double tol)
    {
        _geom.ParameterBounds(out double uMin, out double uMax, out double vMin, out double vMax);
        return BoxOptimal(uMin, uMax, vMin, vMax, tol);
    }

    /// <summary>Compute precise bounding box using numerical optimization.</summary>
    /// <remarks>OCCT's body is GeomBndLib_BezierSurface::BoxOptimal's text after the adaptor; it is shared.</remarks>
    public Box BoxOptimal(double uMin, double uMax, double vMin, double vMax, double tol)
    {
        SurfaceAdaptor gaSurf = new(_geom);
        return BezierSurfaceBounds.SurfaceBoxOptimal(gaSurf, uMin, uMax, vMin, vMax, tol);
    }
}
