// Port of: src/ModelingData/TKGeomBase/BndLib/BndLib.hxx
// Port of: src/ModelingData/TKGeomBase/BndLib/BndLib.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

using Kerf.Geometry;

namespace Kerf.Engine.Geometry.Bounds;

/// <summary>
/// Adds elementary geometric primitives of gp (lines, conics, elementary surfaces), optionally limited by parameter
/// values, to a bounding box. The gp objects are parameterised as the equivalent Geom and Geom2d objects.
/// </summary>
internal static class BndLib
{
    // Cosine of M_PI/8 (22.5 degrees) - used for 8-point polygon approximation.
    private const double THE_COS_PI8 = 0.92387953251128674;

    // Cosine (and sine) of M_PI/4 (45 degrees) - used for diagonal points.
    private const double THE_COS_PI4 = 0.70710678118654746;

    // X and Y multipliers for 8 polygon points at 45-degree intervals (0, 45, 90, ..., 315 degrees).
    // Point i corresponds to angle i * 45 degrees. Also the torus cross-section multipliers
    // (aRadiusMult and aZMult), which have the same values.
    private static ReadOnlySpan<double> XMult => [1.0, THE_COS_PI4, 0.0, -THE_COS_PI4, -1.0, -THE_COS_PI4, 0.0, THE_COS_PI4];

    private static ReadOnlySpan<double> YMult => [0.0, THE_COS_PI4, 1.0, THE_COS_PI4, 0.0, -THE_COS_PI4, -1.0, -THE_COS_PI4];

    // The anonymous-namespace template Compute<PointType, BndBoxType>, ported per instantiation (2D and 3D).

    /// <summary>
    /// Kerf (decision 12601): brings an angular range [u1, u2] (either order) more than a turn from zero to within half a
    /// turn of it, exactly (an IEEE remainder by the double 2π, the span kept), and widens it by the error that may make,
    /// so a box of the range so moved holds the arc at its true angles. The double 2π is 2.4e-16 short of 2π, so moving
    /// by k turns drifts by k times that; and an angle as large as the range's own is no place to find where an extreme
    /// falls (ElCLib.InPeriod's period, taken as (u1 + 2π) - u1, rounds at u1's size): unmoved, a torus over u in
    /// [1e12, 1e12 + 0.5] was boxed 1.9e-4 short, a 2D circle's arc there 0.051. Within a turn of zero nothing is moved,
    /// so such a box is OCCT's to the bit; past it the range grows by 8e-16 of the angle's size each way, many times the
    /// drift.
    /// </summary>
    internal static void ReduceForTurns(ref double u1, ref double u2)
    {
        double reach = Math.Max(Math.Abs(u1), Math.Abs(u2));
        if (!(reach > 2.0 * M_PI) || double.IsInfinity(reach))
        {
            return;
        }
        double span = u2 - u1;
        double err = 8e-16 * reach;
        u1 = Math.IEEERemainder(u1, 2.0 * M_PI);
        u2 = u1 + span;
        if (u2 < u1)
        {
            (u1, u2) = (u1 + err, u2 - err);
        }
        else
        {
            (u1, u2) = (u1 - err, u2 + err);
        }
    }

    private static void Compute(double p1, double p2, double ra, double rb,
                                in Point2D xd, in Point2D yd, in Point2D o, ref Box2d b)
    {
        ReduceForTurns(ref p1, ref p2);
        double teta1;
        double teta2;
        if (p2 < p1)
        {
            teta1 = p2;
            teta2 = p1;
        }
        else
        {
            teta1 = p1;
            teta2 = p2;
        }

        double delta = Math.Abs(teta2 - teta1);
        if (delta > 2.0 * M_PI)
        {
            teta1 = 0.0;
            teta2 = 2.0 * M_PI;
        }
        else
        {
            // Normalize aTeta1 to [0, 2*PI) range
            teta1 = teta1 % (2.0 * M_PI);
            if (teta1 < 0.0)
            {
                teta1 += 2.0 * M_PI;
            }
            teta2 = teta1 + delta;
        }

        // One places already both ends
        double cn1, sn1, cn2, sn2;
        cn1 = Math.Cos(teta1);
        sn1 = Math.Sin(teta1);
        cn2 = Math.Cos(teta2);
        sn2 = Math.Sin(teta2);
        b.Add(new Point2D(o.Coord() + ra * cn1 * xd.Coord() + rb * sn1 * yd.Coord()));
        b.Add(new Point2D(o.Coord() + ra * cn2 * xd.Coord() + rb * sn2 * yd.Coord()));

        double ram, rbm;
        if (delta > M_PI / 8.0)
        {
            // Main radiuses to take into account only 8 points (/cos(Pi/8.))
            ram = ra / THE_COS_PI8;
            rbm = rb / THE_COS_PI8;
        }
        else
        {
            // Main radiuses to take into account the arrow
            double tc = Math.Cos(delta / 2);
            ram = ra / tc;
            rbm = rb / tc;
        }
        b.Add(new Point2D(o.Coord() + ram * cn1 * xd.Coord() + rbm * sn1 * yd.Coord()));
        b.Add(new Point2D(o.Coord() + ram * cn2 * xd.Coord() + rbm * sn2 * yd.Coord()));

        int deb = (int)(teta1 / (M_PI / 4.0));
        int fin = (int)(teta2 / (M_PI / 4.0));
        deb++;

        if (deb > fin)
        {
            return;
        }

        // Add polygon points from aDeb to aFin, wrapping around using modulo 8.
        for (int i = deb; i <= fin; ++i)
        {
            int idx = i % 8;
            b.Add(new Point2D(o.Coord() + ram * XMult[idx] * xd.Coord()
                                  + rbm * YMult[idx] * yd.Coord()));
        }
    }

    // Internal, not private, so the oracle tests can bound a torus as OCCT 8.0.1 does when they give native an argument
    // its box sets (OcctBoxes, decision 12601)
    internal static void Compute(double p1, double p2, double ra, double rb,
                                 in Point3D xd, in Point3D yd, in Point3D o, ref Box b)
    {
        new ArcSweep(p1, p2).Add(ra, rb, xd, yd, o, ref b);
    }

    // Compute's arc split in two (Kerf, decision 12601): its range's angles and their sines and cosines, found once, then
    // the points for each radius, so a torus's corners swept over one range of u share the trigonometry. The arithmetic
    // is Compute's, operation for operation, so a circle's box is OCCT's to the bit
    private readonly struct ArcSweep
    {
        private readonly double _cn1, _sn1, _cn2, _sn2, _delta, _tc;
        private readonly int _deb, _fin;

        public ArcSweep(double p1, double p2)
        {
        ReduceForTurns(ref p1, ref p2);
            double teta1;
            double teta2;
            if (p2 < p1)
            {
                teta1 = p2;
                teta2 = p1;
            }
            else
            {
                teta1 = p1;
                teta2 = p2;
            }

            double delta = Math.Abs(teta2 - teta1);
            if (delta > 2.0 * M_PI)
            {
                teta1 = 0.0;
                teta2 = 2.0 * M_PI;
            }
            else
            {
                // Normalize aTeta1 to [0, 2*PI) range
                teta1 = teta1 % (2.0 * M_PI);
                if (teta1 < 0.0)
                {
                    teta1 += 2.0 * M_PI;
                }
                teta2 = teta1 + delta;
            }

            _cn1 = Math.Cos(teta1);
            _sn1 = Math.Sin(teta1);
            _cn2 = Math.Cos(teta2);
            _sn2 = Math.Sin(teta2);
            _delta = delta;
            _tc = delta > M_PI / 8.0 ? 0.0 : Math.Cos(delta / 2);
            _deb = (int)(teta1 / (M_PI / 4.0)) + 1;
            _fin = (int)(teta2 / (M_PI / 4.0));
        }

        public void Add(double ra, double rb, in Point3D xd, in Point3D yd, in Point3D o, ref Box b)
        {
            // One places already both ends
            b.Add(new Point3D(o.Coord() + ra * _cn1 * xd.Coord() + rb * _sn1 * yd.Coord()));
            b.Add(new Point3D(o.Coord() + ra * _cn2 * xd.Coord() + rb * _sn2 * yd.Coord()));

            double ram, rbm;
            if (_delta > M_PI / 8.0)
            {
                // Main radiuses to take into account only 8 points (/cos(Pi/8.))
                ram = ra / THE_COS_PI8;
                rbm = rb / THE_COS_PI8;
            }
            else
            {
                // Main radiuses to take into account the arrow
                ram = ra / _tc;
                rbm = rb / _tc;
            }
            b.Add(new Point3D(o.Coord() + ram * _cn1 * xd.Coord() + rbm * _sn1 * yd.Coord()));
            b.Add(new Point3D(o.Coord() + ram * _cn2 * xd.Coord() + rbm * _sn2 * yd.Coord()));

            if (_deb > _fin)
            {
                return;
            }

            // Add polygon points from aDeb to aFin, wrapping around using modulo 8.
            for (int i = _deb; i <= _fin; ++i)
            {
                int idx = i % 8;
                b.Add(new Point3D(o.Coord() + ram * XMult[idx] * xd.Coord()
                                    + rbm * YMult[idx] * yd.Coord()));
            }
        }
    }

    private static void OpenMin(in Direction3D v, ref Box b)
    {
        // OpenMin opens the box in the direction of decreasing parameter.
        // For a line P(t) = Origin + t*V, as t -> -Inf:
        //   - If V.X() > 0, x-coordinate -> -Inf, so open Xmin
        //   - If V.X() < 0, x-coordinate -> +Inf, so open Xmax
        if (v.IsParallel(Constants.DX(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            if (v.X > 0.0)
            {
                b.Open(BoxSides.XMin, BoxOpening.Unbounded);
            }
            else
            {
                b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            }
        }
        else if (v.IsParallel(Constants.DY(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            if (v.Y > 0.0)
            {
                b.Open(BoxSides.YMin, BoxOpening.Unbounded);
            }
            else
            {
                b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            }
        }
        else if (v.IsParallel(Constants.DZ(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            if (v.Z > 0.0)
            {
                b.Open(BoxSides.ZMin, BoxOpening.Unbounded);
            }
            else
            {
                b.Open(BoxSides.ZMax, BoxOpening.Unbounded);
            }
        }
        else
        {
            b.Open(BoxSides.XMin, BoxOpening.Unbounded);
            b.Open(BoxSides.YMin, BoxOpening.Unbounded);
            b.Open(BoxSides.ZMin, BoxOpening.Unbounded);
        }
    }

    private static void OpenMax(in Direction3D v, ref Box b)
    {
        // OpenMax opens the box in the direction of increasing parameter.
        // For a line P(t) = Origin + t*V, as t -> +Inf:
        //   - If V.X() > 0, x-coordinate -> +Inf, so open Xmax
        //   - If V.X() < 0, x-coordinate -> -Inf, so open Xmin
        if (v.IsParallel(Constants.DX(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            if (v.X > 0.0)
            {
                b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            }
            else
            {
                b.Open(BoxSides.XMin, BoxOpening.Unbounded);
            }
        }
        else if (v.IsParallel(Constants.DY(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            if (v.Y > 0.0)
            {
                b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            }
            else
            {
                b.Open(BoxSides.YMin, BoxOpening.Unbounded);
            }
        }
        else if (v.IsParallel(Constants.DZ(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            if (v.Z > 0.0)
            {
                b.Open(BoxSides.ZMax, BoxOpening.Unbounded);
            }
            else
            {
                b.Open(BoxSides.ZMin, BoxOpening.Unbounded);
            }
        }
        else
        {
            b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            b.Open(BoxSides.ZMax, BoxOpening.Unbounded);
        }
    }

    private static void OpenMinMax(in Direction3D v, ref Box b)
    {
        if (v.IsParallel(Constants.DX(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            b.Open(BoxSides.XMin, BoxOpening.Unbounded);
        }
        else if (v.IsParallel(Constants.DY(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            b.Open(BoxSides.YMin, BoxOpening.Unbounded);
        }
        else if (v.IsParallel(Constants.DZ(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            b.Open(BoxSides.ZMax, BoxOpening.Unbounded);
            b.Open(BoxSides.ZMin, BoxOpening.Unbounded);
        }
        else
        {
            b.Open(BoxSides.XMin, BoxOpening.Unbounded);
            b.Open(BoxSides.YMin, BoxOpening.Unbounded);
            b.Open(BoxSides.ZMin, BoxOpening.Unbounded);
            b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            b.Open(BoxSides.ZMax, BoxOpening.Unbounded);
        }
    }

    private static void OpenMin(in Direction2D v, ref Box2d b)
    {
        // OpenMin opens the box in the direction of decreasing parameter.
        // For a line P(t) = Origin + t*V, as t -> -Inf:
        //   - If V.X() > 0, x-coordinate -> -Inf, so open Xmin
        //   - If V.X() < 0, x-coordinate -> +Inf, so open Xmax
        if (v.IsParallel(Constants.DX2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            if (v.X > 0.0)
            {
                b.Open(BoxSides.XMin, BoxOpening.Unbounded);
            }
            else
            {
                b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            }
        }
        else if (v.IsParallel(Constants.DY2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            if (v.Y > 0.0)
            {
                b.Open(BoxSides.YMin, BoxOpening.Unbounded);
            }
            else
            {
                b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            }
        }
        else
        {
            b.Open(BoxSides.XMin, BoxOpening.Unbounded);
            b.Open(BoxSides.YMin, BoxOpening.Unbounded);
        }
    }

    private static void OpenMax(in Direction2D v, ref Box2d b)
    {
        // OpenMax opens the box in the direction of increasing parameter.
        // For a line P(t) = Origin + t*V, as t -> +Inf:
        //   - If V.X() > 0, x-coordinate -> +Inf, so open Xmax
        //   - If V.X() < 0, x-coordinate -> -Inf, so open Xmin
        if (v.IsParallel(Constants.DX2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            if (v.X > 0.0)
            {
                b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            }
            else
            {
                b.Open(BoxSides.XMin, BoxOpening.Unbounded);
            }
        }
        else if (v.IsParallel(Constants.DY2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            if (v.Y > 0.0)
            {
                b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            }
            else
            {
                b.Open(BoxSides.YMin, BoxOpening.Unbounded);
            }
        }
        else
        {
            b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            b.Open(BoxSides.YMax, BoxOpening.Unbounded);
        }
    }

    private static void OpenMinMax(in Direction2D v, ref Box2d b)
    {
        if (v.IsParallel(Constants.DX2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            b.Open(BoxSides.XMin, BoxOpening.Unbounded);
        }
        else if (v.IsParallel(Constants.DY2d(), global::Kerf.Engine.Foundation.Precision.Angular()))
        {
            b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            b.Open(BoxSides.YMin, BoxOpening.Unbounded);
        }
        else
        {
            b.Open(BoxSides.XMin, BoxOpening.Unbounded);
            b.Open(BoxSides.YMin, BoxOpening.Unbounded);
            b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            b.Open(BoxSides.YMax, BoxOpening.Unbounded);
        }
    }

    /// <summary>
    /// Adds the segment of the line L limited by the parameter values P1 and P2 to B, then enlarges B by Tol.
    /// P1 and P2 may be infinite.
    /// </summary>
    /// <exception cref="FailureException">P1 and P2 are both negative infinite, or both positive infinite.</exception>
    public static void Add(in Line3D l, double p1, double p2, double tol, ref Box b)
    {
        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p1))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                OpenMinMax(l.Direction, ref b);
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(0.0, l));
            }
            else
            {
                OpenMin(l.Direction, ref b);
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, l));
            }
        }
        else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p1))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                OpenMinMax(l.Direction, ref b);
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(0.0, l));
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else
            {
                OpenMax(l.Direction, ref b);
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, l));
            }
        }
        else
        {
            b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p1, l));
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                OpenMin(l.Direction, ref b);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                OpenMax(l.Direction, ref b);
            }
            else
            {
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, l));
            }
        }
        b.Enlarge(tol);
    }

    /// <summary>The 2D twin of <see cref="Add(in Line3D, double, double, double, ref Box)"/>.</summary>
    public static void Add(in Line2D l, double p1, double p2, double tol, ref Box2d b)
    {
        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p1))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                OpenMinMax(l.Direction, ref b);
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(0.0, l));
            }
            else
            {
                OpenMin(l.Direction, ref b);
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, l));
            }
        }
        else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p1))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                OpenMinMax(l.Direction, ref b);
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(0.0, l));
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else
            {
                OpenMax(l.Direction, ref b);
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, l));
            }
        }
        else
        {
            b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p1, l));
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                OpenMin(l.Direction, ref b);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                OpenMax(l.Direction, ref b);
            }
            else
            {
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, l));
            }
        }
        b.Enlarge(tol);
    }

    /// <summary>Adds the whole circle C to B, then enlarges B by Tol.</summary>
    public static void Add(in Circle3D c, double tol, ref Box b)
    {
        double u1 = 0.0, u2 = 2.0 * M_PI;
        Add(c, u1, u2, tol, ref b);
    }

    /// <summary>Adds the arc [U1, U2] of the circle C to B, then enlarges B by Tol. U2 - U1 can be in [0, 2*pi].</summary>
    public static void Add(in Circle3D c, double u1, double u2, double Tol, ref Box b)
    {
        ReduceForTurns(ref u1, ref u2);
        double period = 2.0 * M_PI - Epsilon(2.0 * M_PI);

        double utrim1 = u1, utrim2 = u2;
        if (u2 - u1 > period)
        {
            utrim1 = 0.0;
            utrim2 = 2.0 * M_PI;
        }
        else
        {
            double tol = Epsilon(1.0);
            global::Kerf.Engine.Geometry.ElCLib.AdjustPeriodic(0.0, 2.0 * M_PI, tol, ref utrim1, ref utrim2);
        }
        double r = c.Radius;
        Xyz o = c.Location.XYZ();
        Xyz xd = c.XAxis.Direction.XYZ();
        Xyz yd = c.YAxis.Direction.XYZ();
        Frame3D pos = c.Position;
        //
        double tt;
        double xmin, xmax, txmin, txmax;
        if (Math.Abs(xd.X()) > Constants.Resolution())
        {
            txmin = Math.Atan(yd.X() / xd.X());
            txmin = global::Kerf.Engine.Geometry.ElCLib.InPeriod(txmin, 0.0, 2.0 * M_PI);
        }
        else
        {
            txmin = M_PI / 2.0;
        }
        txmax = txmin <= M_PI ? txmin + M_PI : txmin - M_PI;
        xmin = r * Math.Cos(txmin) * xd.X() + r * Math.Sin(txmin) * yd.X() + o.X();
        xmax = r * Math.Cos(txmax) * xd.X() + r * Math.Sin(txmax) * yd.X() + o.X();
        if (xmin > xmax)
        {
            tt = xmin;
            xmin = xmax;
            xmax = tt;
            tt = txmin;
            txmin = txmax;
            txmax = tt;
        }
        //
        double ymin, ymax, tymin, tymax;
        if (Math.Abs(xd.Y()) > Constants.Resolution())
        {
            tymin = Math.Atan(yd.Y() / xd.Y());
            tymin = global::Kerf.Engine.Geometry.ElCLib.InPeriod(tymin, 0.0, 2.0 * M_PI);
        }
        else
        {
            tymin = M_PI / 2.0;
        }
        tymax = tymin <= M_PI ? tymin + M_PI : tymin - M_PI;
        ymin = r * Math.Cos(tymin) * xd.Y() + r * Math.Sin(tymin) * yd.Y() + o.Y();
        ymax = r * Math.Cos(tymax) * xd.Y() + r * Math.Sin(tymax) * yd.Y() + o.Y();
        if (ymin > ymax)
        {
            tt = ymin;
            ymin = ymax;
            ymax = tt;
            tt = tymin;
            tymin = tymax;
            tymax = tt;
        }
        //
        double zmin, zmax, tzmin, tzmax;
        if (Math.Abs(xd.Z()) > Constants.Resolution())
        {
            tzmin = Math.Atan(yd.Z() / xd.Z());
            tzmin = global::Kerf.Engine.Geometry.ElCLib.InPeriod(tzmin, 0.0, 2.0 * M_PI);
        }
        else
        {
            tzmin = M_PI / 2.0;
        }
        tzmax = tzmin <= M_PI ? tzmin + M_PI : tzmin - M_PI;
        zmin = r * Math.Cos(tzmin) * xd.Z() + r * Math.Sin(tzmin) * yd.Z() + o.Z();
        zmax = r * Math.Cos(tzmax) * xd.Z() + r * Math.Sin(tzmax) * yd.Z() + o.Z();
        if (zmin > zmax)
        {
            tt = zmin;
            zmin = zmax;
            zmax = tt;
            tt = tzmin;
            tzmin = tzmax;
            tzmax = tt;
        }
        //
        if (utrim2 - utrim1 >= period)
        {
            b.Update(xmin, ymin, zmin, xmax, ymax, zmax);
        }
        else
        {
            Point3D p = global::Kerf.Engine.Geometry.ElCLib.CircleValue(utrim1, pos, r);
            b.Add(p);
            p = global::Kerf.Engine.Geometry.ElCLib.CircleValue(utrim2, pos, r);
            b.Add(p);
            double Xmin, Ymin, Zmin, Xmax, Ymax, Zmax;
            b.FinitePart().Get(out Xmin, out Ymin, out Zmin, out Xmax, out Ymax, out Zmax);
            double gap = b.GetGap();
            Xmin += gap;
            Ymin += gap;
            Zmin += gap;
            Xmax -= gap;
            Ymax -= gap;
            Zmax -= gap;
            //
            txmin = global::Kerf.Engine.Geometry.ElCLib.InPeriod(txmin, utrim1, utrim1 + 2.0 * M_PI);
            if (txmin >= utrim1 && txmin <= utrim2)
            {
                Xmin = Min(xmin, Xmin);
            }
            txmax = global::Kerf.Engine.Geometry.ElCLib.InPeriod(txmax, utrim1, utrim1 + 2.0 * M_PI);
            if (txmax >= utrim1 && txmax <= utrim2)
            {
                Xmax = Max(xmax, Xmax);
            }
            //
            tymin = global::Kerf.Engine.Geometry.ElCLib.InPeriod(tymin, utrim1, utrim1 + 2.0 * M_PI);
            if (tymin >= utrim1 && tymin <= utrim2)
            {
                Ymin = Min(ymin, Ymin);
            }
            tymax = global::Kerf.Engine.Geometry.ElCLib.InPeriod(tymax, utrim1, utrim1 + 2.0 * M_PI);
            if (tymax >= utrim1 && tymax <= utrim2)
            {
                Ymax = Max(ymax, Ymax);
            }
            //
            tzmin = global::Kerf.Engine.Geometry.ElCLib.InPeriod(tzmin, utrim1, utrim1 + 2.0 * M_PI);
            if (tzmin >= utrim1 && tzmin <= utrim2)
            {
                Zmin = Min(zmin, Zmin);
            }
            tzmax = global::Kerf.Engine.Geometry.ElCLib.InPeriod(tzmax, utrim1, utrim1 + 2.0 * M_PI);
            if (tzmax >= utrim1 && tzmax <= utrim2)
            {
                Zmax = Max(zmax, Zmax);
            }
            //
            b.Update(Xmin, Ymin, Zmin, Xmax, Ymax, Zmax);
        }
        //
        b.Enlarge(Tol);
    }

    /// <summary>Adds the whole 2D circle C to B, then enlarges B by Tol.</summary>
    public static void Add(in Circle2D c, double tol, ref Box2d b)
    {
        double r = c.Radius;
        Xy o = c.Location.XY();
        Xy xd = c.XAxis.Direction.XY();
        Xy yd = c.YAxis.Direction.XY();
        b.Add(new Point2D(o - r * xd - r * yd));
        b.Add(new Point2D(o - r * xd + r * yd));
        b.Add(new Point2D(o + r * xd - r * yd));
        b.Add(new Point2D(o + r * xd + r * yd));
        b.Enlarge(tol);
    }

    /// <summary>Adds the arc [P1, P2] of the 2D circle C to B, then enlarges B by Tol. P2 - P1 can be in [0, 2*pi].</summary>
    public static void Add(in Circle2D c, double p1, double p2, double tol, ref Box2d b)
    {
        Compute(p1,
                p2,
                c.Radius,
                c.Radius,
                new Point2D(c.XAxis.Direction.XY()),
                new Point2D(c.YAxis.Direction.XY()),
                c.Location,
                ref b);
        b.Enlarge(tol);
    }

    /// <summary>Adds the whole ellipse C to B, then enlarges B by Tol.</summary>
    public static void Add(in Ellipse3D c, double tol, ref Box b)
    {
        double u1 = 0.0, u2 = 2.0 * M_PI;
        Add(c, u1, u2, tol, ref b);
    }

    /// <summary>Adds the arc [U1, U2] of the ellipse C to B, then enlarges B by Tol. U2 - U1 can be in [0, 2*pi].</summary>
    public static void Add(in Ellipse3D c, double u1, double u2, double Tol, ref Box b)
    {
        ReduceForTurns(ref u1, ref u2);
        double period = 2.0 * M_PI - Epsilon(2.0 * M_PI);

        double utrim1 = u1, utrim2 = u2;
        if (u2 - u1 > period)
        {
            utrim1 = 0.0;
            utrim2 = 2.0 * M_PI;
        }
        else
        {
            double tol = Epsilon(1.0);
            global::Kerf.Engine.Geometry.ElCLib.AdjustPeriodic(0.0, 2.0 * M_PI, tol, ref utrim1, ref utrim2);
        }
        double majR = c.MajorRadius;
        double minR = c.MinorRadius;
        Xyz o = c.Location.XYZ();
        Xyz xd = c.XAxis.Direction.XYZ();
        Xyz yd = c.YAxis.Direction.XYZ();
        Frame3D pos = c.Position;
        //
        double tt;
        double xmin, xmax, txmin, txmax;
        if (Math.Abs(xd.X()) > Constants.Resolution())
        {
            txmin = Math.Atan((minR * yd.X()) / (majR * xd.X()));
            txmin = global::Kerf.Engine.Geometry.ElCLib.InPeriod(txmin, 0.0, 2.0 * M_PI);
        }
        else
        {
            txmin = M_PI / 2.0;
        }
        txmax = txmin <= M_PI ? txmin + M_PI : txmin - M_PI;
        xmin = majR * Math.Cos(txmin) * xd.X() + minR * Math.Sin(txmin) * yd.X() + o.X();
        xmax = majR * Math.Cos(txmax) * xd.X() + minR * Math.Sin(txmax) * yd.X() + o.X();
        if (xmin > xmax)
        {
            tt = xmin;
            xmin = xmax;
            xmax = tt;
            tt = txmin;
            txmin = txmax;
            txmax = tt;
        }
        //
        double ymin, ymax, tymin, tymax;
        if (Math.Abs(xd.Y()) > Constants.Resolution())
        {
            tymin = Math.Atan((minR * yd.Y()) / (majR * xd.Y()));
            tymin = global::Kerf.Engine.Geometry.ElCLib.InPeriod(tymin, 0.0, 2.0 * M_PI);
        }
        else
        {
            tymin = M_PI / 2.0;
        }
        tymax = tymin <= M_PI ? tymin + M_PI : tymin - M_PI;
        ymin = majR * Math.Cos(tymin) * xd.Y() + minR * Math.Sin(tymin) * yd.Y() + o.Y();
        ymax = majR * Math.Cos(tymax) * xd.Y() + minR * Math.Sin(tymax) * yd.Y() + o.Y();
        if (ymin > ymax)
        {
            tt = ymin;
            ymin = ymax;
            ymax = tt;
            tt = tymin;
            tymin = tymax;
            tymax = tt;
        }
        //
        double zmin, zmax, tzmin, tzmax;
        if (Math.Abs(xd.Z()) > Constants.Resolution())
        {
            tzmin = Math.Atan((minR * yd.Z()) / (majR * xd.Z()));
            tzmin = global::Kerf.Engine.Geometry.ElCLib.InPeriod(tzmin, 0.0, 2.0 * M_PI);
        }
        else
        {
            tzmin = M_PI / 2.0;
        }
        tzmax = tzmin <= M_PI ? tzmin + M_PI : tzmin - M_PI;
        zmin = majR * Math.Cos(tzmin) * xd.Z() + minR * Math.Sin(tzmin) * yd.Z() + o.Z();
        zmax = majR * Math.Cos(tzmax) * xd.Z() + minR * Math.Sin(tzmax) * yd.Z() + o.Z();
        if (zmin > zmax)
        {
            tt = zmin;
            zmin = zmax;
            zmax = tt;
            tt = tzmin;
            tzmin = tzmax;
            tzmax = tt;
        }
        //
        if (utrim2 - utrim1 >= period)
        {
            b.Update(xmin, ymin, zmin, xmax, ymax, zmax);
        }
        else
        {
            Point3D p = global::Kerf.Engine.Geometry.ElCLib.EllipseValue(utrim1, pos, majR, minR);
            b.Add(p);
            p = global::Kerf.Engine.Geometry.ElCLib.EllipseValue(utrim2, pos, majR, minR);
            b.Add(p);
            double Xmin, Ymin, Zmin, Xmax, Ymax, Zmax;
            b.FinitePart().Get(out Xmin, out Ymin, out Zmin, out Xmax, out Ymax, out Zmax);
            double gap = b.GetGap();
            Xmin += gap;
            Ymin += gap;
            Zmin += gap;
            Xmax -= gap;
            Ymax -= gap;
            Zmax -= gap;
            //
            txmin = global::Kerf.Engine.Geometry.ElCLib.InPeriod(txmin, utrim1, utrim1 + 2.0 * M_PI);
            if (txmin >= utrim1 && txmin <= utrim2)
            {
                Xmin = Min(xmin, Xmin);
            }
            txmax = global::Kerf.Engine.Geometry.ElCLib.InPeriod(txmax, utrim1, utrim1 + 2.0 * M_PI);
            if (txmax >= utrim1 && txmax <= utrim2)
            {
                Xmax = Max(xmax, Xmax);
            }
            //
            tymin = global::Kerf.Engine.Geometry.ElCLib.InPeriod(tymin, utrim1, utrim1 + 2.0 * M_PI);
            if (tymin >= utrim1 && tymin <= utrim2)
            {
                Ymin = Min(ymin, Ymin);
            }
            tymax = global::Kerf.Engine.Geometry.ElCLib.InPeriod(tymax, utrim1, utrim1 + 2.0 * M_PI);
            if (tymax >= utrim1 && tymax <= utrim2)
            {
                Ymax = Max(ymax, Ymax);
            }
            //
            tzmin = global::Kerf.Engine.Geometry.ElCLib.InPeriod(tzmin, utrim1, utrim1 + 2.0 * M_PI);
            if (tzmin >= utrim1 && tzmin <= utrim2)
            {
                Zmin = Min(zmin, Zmin);
            }
            tzmax = global::Kerf.Engine.Geometry.ElCLib.InPeriod(tzmax, utrim1, utrim1 + 2.0 * M_PI);
            if (tzmax >= utrim1 && tzmax <= utrim2)
            {
                Zmax = Max(zmax, Zmax);
            }
            //
            b.Update(Xmin, Ymin, Zmin, Xmax, Ymax, Zmax);
        }
        //
        b.Enlarge(Tol);
    }

    /// <summary>Adds the whole 2D ellipse C to B, then enlarges B by Tol.</summary>
    public static void Add(in Ellipse2D c, double tol, ref Box2d b)
    {
        double ra = c.MajorRadius;
        double rb = c.MinorRadius;
        Xy xd = c.XAxis.Direction.XY();
        Xy yd = c.YAxis.Direction.XY();
        Xy o = c.Location.XY();
        b.Add(new Point2D(o + ra * xd + rb * yd));
        b.Add(new Point2D(o - ra * xd + rb * yd));
        b.Add(new Point2D(o - ra * xd - rb * yd));
        b.Add(new Point2D(o + ra * xd - rb * yd));
        b.Enlarge(tol);
    }

    /// <summary>Adds the arc [P1, P2] of the 2D ellipse C to B, then enlarges B by Tol. P2 - P1 can be in [0, 2*pi].</summary>
    public static void Add(in Ellipse2D c, double p1, double p2, double tol, ref Box2d b)
    {
        Compute(p1,
                p2,
                c.MajorRadius,
                c.MinorRadius,
                new Point2D(c.XAxis.Direction.XY()),
                new Point2D(c.YAxis.Direction.XY()),
                c.Location,
                ref b);
        b.Enlarge(tol);
    }

    /// <summary>
    /// Adds the arc [P1, P2] of the parabola P to B, then enlarges B by Tol. P1 and P2 may be infinite.
    /// </summary>
    /// <exception cref="FailureException">P1 and P2 are both negative infinite, or both positive infinite.</exception>
    public static void Add(in Parabola3D p, double p1, double p2, double tol, ref Box b)
    {
        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p1))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                b.Open(BoxSides.XMax, BoxOpening.Unbounded);
                b.Open(BoxSides.YMax, BoxOpening.Unbounded);
                b.Open(BoxSides.ZMax, BoxOpening.Unbounded);
            }
            else
            {
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, p));
            }
            b.Open(BoxSides.XMin, BoxOpening.Unbounded);
            b.Open(BoxSides.YMin, BoxOpening.Unbounded);
            b.Open(BoxSides.ZMin, BoxOpening.Unbounded);
        }
        else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p1))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                b.Open(BoxSides.XMin, BoxOpening.Unbounded);
                b.Open(BoxSides.YMin, BoxOpening.Unbounded);
                b.Open(BoxSides.ZMin, BoxOpening.Unbounded);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else
            {
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, p));
            }
            b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            b.Open(BoxSides.ZMax, BoxOpening.Unbounded);
        }
        else
        {
            b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p1, p));
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                b.Open(BoxSides.XMin, BoxOpening.Unbounded);
                b.Open(BoxSides.YMin, BoxOpening.Unbounded);
                b.Open(BoxSides.ZMin, BoxOpening.Unbounded);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                b.Open(BoxSides.XMax, BoxOpening.Unbounded);
                b.Open(BoxSides.YMax, BoxOpening.Unbounded);
                b.Open(BoxSides.ZMax, BoxOpening.Unbounded);
            }
            else
            {
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, p));
                // each coordinate's extremum, where OCCT added only the vertex (decision 1429)
                Computation.ParabolaBounds.AddCoordinateExtrema(p, p1, p2, ref b);
            }
        }
        b.Enlarge(tol);
    }

    /// <summary>The 2D twin of <see cref="Add(in Parabola3D, double, double, double, ref Box)"/>.</summary>
    public static void Add(in Parabola2D p, double p1, double p2, double tol, ref Box2d b)
    {
        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p1))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                b.Open(BoxSides.XMax, BoxOpening.Unbounded);
                b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            }
            else
            {
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, p));
            }
            b.Open(BoxSides.XMin, BoxOpening.Unbounded);
            b.Open(BoxSides.YMin, BoxOpening.Unbounded);
        }
        else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p1))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                b.Open(BoxSides.XMin, BoxOpening.Unbounded);
                b.Open(BoxSides.YMin, BoxOpening.Unbounded);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else
            {
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, p));
            }
            b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            b.Open(BoxSides.YMax, BoxOpening.Unbounded);
        }
        else
        {
            b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p1, p));
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                b.Open(BoxSides.XMin, BoxOpening.Unbounded);
                b.Open(BoxSides.YMin, BoxOpening.Unbounded);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                b.Open(BoxSides.XMax, BoxOpening.Unbounded);
                b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            }
            else
            {
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, p));
                // each coordinate's extremum, where OCCT added only the vertex (decision 1429)
                Computation.Parabola2dBounds.AddCoordinateExtrema(p, p1, p2, ref b);
            }
        }
        b.Enlarge(tol);
    }

    /// <summary>
    /// Adds the arc [P1, P2] of the branch of the hyperbola H to B, then enlarges B by Tol. P1 and P2 may be infinite.
    /// </summary>
    /// <exception cref="FailureException">P1 and P2 are both negative infinite, or both positive infinite.</exception>
    public static void Add(in Hyperbola3D h, double p1, double p2, double tol, ref Box b)
    {
        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p1))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                b.Open(BoxSides.XMax, BoxOpening.Unbounded);
                b.Open(BoxSides.YMax, BoxOpening.Unbounded);
                b.Open(BoxSides.ZMax, BoxOpening.Unbounded);
            }
            else
            {
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, h));
            }
            b.Open(BoxSides.XMin, BoxOpening.Unbounded);
            b.Open(BoxSides.YMin, BoxOpening.Unbounded);
            b.Open(BoxSides.ZMin, BoxOpening.Unbounded);
        }
        else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p1))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                b.Open(BoxSides.XMin, BoxOpening.Unbounded);
                b.Open(BoxSides.YMin, BoxOpening.Unbounded);
                b.Open(BoxSides.ZMin, BoxOpening.Unbounded);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else
            {
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, h));
            }
            b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            b.Open(BoxSides.ZMax, BoxOpening.Unbounded);
        }
        else
        {
            b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p1, h));
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                b.Open(BoxSides.XMin, BoxOpening.Unbounded);
                b.Open(BoxSides.YMin, BoxOpening.Unbounded);
                b.Open(BoxSides.ZMin, BoxOpening.Unbounded);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                b.Open(BoxSides.XMax, BoxOpening.Unbounded);
                b.Open(BoxSides.YMax, BoxOpening.Unbounded);
                b.Open(BoxSides.ZMax, BoxOpening.Unbounded);
            }
            else
            {
                ComputeBox(h, p1, p2, ref b);
            }
        }
        b.Enlarge(tol);
    }

    /// <summary>
    /// Adds the arc [P1, P2] of the branch of the 2D hyperbola H to B, then enlarges B by Tol. P1 and P2 may be
    /// infinite.
    /// </summary>
    /// <exception cref="FailureException">P1 and P2 are both negative infinite, or both positive infinite.</exception>
    public static void Add(in Hyperbola2D h, double p1, double p2, double tol, ref Box2d b)
    {
        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p1))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                b.Open(BoxSides.XMax, BoxOpening.Unbounded);
                b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            }
            else
            {
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, h));
            }
            b.Open(BoxSides.XMin, BoxOpening.Unbounded);
            b.Open(BoxSides.YMin, BoxOpening.Unbounded);
        }
        else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p1))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                b.Open(BoxSides.XMin, BoxOpening.Unbounded);
                b.Open(BoxSides.YMin, BoxOpening.Unbounded);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else
            {
                b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p2, h));
            }
            b.Open(BoxSides.XMax, BoxOpening.Unbounded);
            b.Open(BoxSides.YMax, BoxOpening.Unbounded);
        }
        else
        {
            b.Add(global::Kerf.Engine.Geometry.ElCLib.Value(p1, h));
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(p2))
            {
                b.Open(BoxSides.XMin, BoxOpening.Unbounded);
                b.Open(BoxSides.YMin, BoxOpening.Unbounded);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(p2))
            {
                b.Open(BoxSides.XMax, BoxOpening.Unbounded);
                b.Open(BoxSides.YMax, BoxOpening.Unbounded);
            }
            else
            {
                // the ends, the vertex and each coordinate's extremum, as the 3D overload (OCCT added only the ends and
                // the vertex; decision 1429)
                Computation.Hyperbola2dBounds.ComputeHyperbola2dBox(h, p1, p2, ref b);
            }
        }
        b.Enlarge(tol);
    }

    private static void ComputeCyl(in Cylinder3D cyl, double uMin, double uMax, double vMin, double vMax, ref Box b)
    {
        Circle3D c = global::Kerf.Engine.Geometry.ElSLib.CylinderVIso(cyl.Position, cyl.Radius, vMin);
        Add(c, uMin, uMax, 0.0, ref b);
        //
        Vector3D t = (vMax - vMin) * new Vector3D(cyl.Axis.Direction);
        c = c.Translated(t);
        Add(c, uMin, uMax, 0.0, ref b);
    }

    /// <summary>
    /// Adds the patch [UMin, UMax] x [VMin, VMax] of the cylinder S to B, then enlarges B by Tol. UMax - UMin can
    /// be in [0, 2*pi]; VMin and VMax may be infinite.
    /// </summary>
    /// <exception cref="FailureException">VMin and VMax are both negative infinite, or both positive infinite.</exception>
    public static void Add(in Cylinder3D s, double uMin, double uMax, double vMin, double vMax, double tol, ref Box b)
    {
        // Cache axis direction for infinite cases.
        Direction3D dir = s.Axis.Direction;

        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(vMin))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(vMax))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(vMax))
            {
                OpenMinMax(dir, ref b);
            }
            else
            {
                ComputeCyl(s, uMin, uMax, 0.0, vMax, ref b);
                OpenMin(dir, ref b);
            }
        }
        else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(vMin))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(vMax))
            {
                OpenMinMax(dir, ref b);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(vMax))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else
            {
                ComputeCyl(s, uMin, uMax, 0.0, vMax, ref b);
                OpenMax(dir, ref b);
            }
        }
        else
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(vMax))
            {
                ComputeCyl(s, uMin, uMax, vMin, 0.0, ref b);
                OpenMin(dir, ref b);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(vMax))
            {
                ComputeCyl(s, uMin, uMax, vMin, 0.0, ref b);
                OpenMax(dir, ref b);
            }
            else
            {
                ComputeCyl(s, uMin, uMax, vMin, vMax, ref b);
            }
        }

        b.Enlarge(tol);
    }

    /// <summary>Adds the band [VMin, VMax] of the whole cylinder S to B, then enlarges B by Tol.</summary>
    public static void Add(in Cylinder3D s, double vMin, double vMax, double tol, ref Box b)
    {
        Add(s, 0.0, 2.0 * M_PI, vMin, vMax, tol, ref b);
    }

    private static void ComputeCone(in Cone3D cone, double uMin, double uMax, double vMin, double vMax, ref Box b)
    {
        CoordinateSystem pos = cone.Position;
        double r = cone.RefRadius;
        double sang = cone.SemiAngle;
        // Kerf (decision 12601): an end circle of any radius is boxed as its arc; OCCT took a circle within Confusion of
        // the apex for its centre, short of the cone by up to that radius (8.9e-8 seen)
        Circle3D c = global::Kerf.Engine.Geometry.ElSLib.ConeVIso(pos, r, sang, vMin);
        if (c.Radius > 0.0)
        {
            Add(c, uMin, uMax, 0.0, ref b);
        }
        else
        {
            b.Add(c.Location);
        }
        //
        c = global::Kerf.Engine.Geometry.ElSLib.ConeVIso(pos, r, sang, vMax);
        if (c.Radius > 0.0)
        {
            Add(c, uMin, uMax, 0.0, ref b);
        }
        else
        {
            b.Add(c.Location);
        }
    }

    /// <summary>
    /// Adds the patch [UMin, UMax] x [VMin, VMax] of the cone S to B, then enlarges B by Tol. UMax - UMin can be in
    /// [0, 2*pi]; VMin and VMax may be infinite.
    /// </summary>
    /// <exception cref="FailureException">VMin and VMax are both negative infinite, or both positive infinite.</exception>
    public static void Add(in Cone3D s, double uMin, double uMax, double vMin, double vMax, double tol, ref Box b)
    {
        // Cache axis direction for infinite cases.
        Direction3D d = s.Axis.Direction;

        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(vMin))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(vMax))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(vMax))
            {
                OpenMinMax(d, ref b);
            }
            else
            {
                ComputeCone(s, uMin, uMax, 0.0, vMax, ref b);
                OpenMin(d, ref b);
            }
        }
        else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(vMin))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(vMax))
            {
                OpenMinMax(d, ref b);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(vMax))
            {
                throw new FailureException("BndLib::bad parameter");
            }
            else
            {
                ComputeCone(s, uMin, uMax, 0.0, vMax, ref b);
                OpenMax(d, ref b);
            }
        }
        else
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(vMax))
            {
                ComputeCone(s, uMin, uMax, vMin, 0.0, ref b);
                OpenMin(d, ref b);
            }
            else if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(vMax))
            {
                ComputeCone(s, uMin, uMax, vMin, 0.0, ref b);
                OpenMax(d, ref b);
            }
            else
            {
                ComputeCone(s, uMin, uMax, vMin, vMax, ref b);
            }
        }

        b.Enlarge(tol);
    }

    /// <summary>Adds the band [VMin, VMax] of the whole cone S to B, then enlarges B by Tol.</summary>
    public static void Add(in Cone3D s, double vMin, double vMax, double tol, ref Box b)
    {
        Add(s, 0.0, 2.0 * M_PI, vMin, vMax, tol, ref b);
    }

    private static void ComputeSphere(in Sphere3D sphere, double uMin, double uMax, double vMin, double vMax, ref Box b)
    {
        Point3D p = sphere.Location;
        double r = sphere.Radius;
        double xmin, ymin, zmin, xmax, ymax, zmax;
        xmin = p.X - r;
        xmax = p.X + r;
        ymin = p.Y - r;
        ymax = p.Y + r;
        zmin = p.Z - r;
        zmax = p.Z + r;

        double uper = 2.0 * M_PI - global::Kerf.Engine.Foundation.Precision.PConfusion();
        double vper = M_PI - global::Kerf.Engine.Foundation.Precision.PConfusion();
        if (uMax - uMin >= uper && vMax - vMin >= vper)
        {
            // a whole sphere
            b.Update(xmin, ymin, zmin, xmax, ymax, zmax);
        }
        else
        {
            double u, v;
            double umax = uMin + 2.0 * M_PI;
            CoordinateSystem pos = sphere.Position;
            Point3D pExt = p;
            pExt = pExt.WithX(xmin);
            global::Kerf.Engine.Geometry.ElSLib.SphereParameters(pos, r, pExt, out u, out v);
            u = global::Kerf.Engine.Geometry.ElCLib.InPeriod(u, uMin, umax);
            if (u >= uMin && u <= uMax && v >= vMin && v <= vMax)
            {
                b.Add(pExt);
            }
            //
            pExt = pExt.WithX(xmax);
            global::Kerf.Engine.Geometry.ElSLib.SphereParameters(pos, r, pExt, out u, out v);
            u = global::Kerf.Engine.Geometry.ElCLib.InPeriod(u, uMin, umax);
            if (u >= uMin && u <= uMax && v >= vMin && v <= vMax)
            {
                b.Add(pExt);
            }
            pExt = pExt.WithX(p.X);
            //
            pExt = pExt.WithY(ymin);
            global::Kerf.Engine.Geometry.ElSLib.SphereParameters(pos, r, pExt, out u, out v);
            u = global::Kerf.Engine.Geometry.ElCLib.InPeriod(u, uMin, umax);
            if (u >= uMin && u <= uMax && v >= vMin && v <= vMax)
            {
                b.Add(pExt);
            }
            //
            pExt = pExt.WithY(ymax);
            global::Kerf.Engine.Geometry.ElSLib.SphereParameters(pos, r, pExt, out u, out v);
            u = global::Kerf.Engine.Geometry.ElCLib.InPeriod(u, uMin, umax);
            if (u >= uMin && u <= uMax && v >= vMin && v <= vMax)
            {
                b.Add(pExt);
            }
            pExt = pExt.WithY(p.Y);
            //
            pExt = pExt.WithZ(zmin);
            global::Kerf.Engine.Geometry.ElSLib.SphereParameters(pos, r, pExt, out u, out v);
            u = global::Kerf.Engine.Geometry.ElCLib.InPeriod(u, uMin, umax);
            if (u >= uMin && u <= uMax && v >= vMin && v <= vMax)
            {
                b.Add(pExt);
            }
            //
            pExt = pExt.WithZ(zmax);
            global::Kerf.Engine.Geometry.ElSLib.SphereParameters(pos, r, pExt, out u, out v);
            u = global::Kerf.Engine.Geometry.ElCLib.InPeriod(u, uMin, umax);
            if (u >= uMin && u <= uMax && v >= vMin && v <= vMax)
            {
                b.Add(pExt);
            }
            //
            // Add boundaries of patch
            // UMin, UMax
            Circle3D c = global::Kerf.Engine.Geometry.ElSLib.SphereUIso(pos, r, uMin);
            Add(c, vMin, vMax, 0.0, ref b);
            c = global::Kerf.Engine.Geometry.ElSLib.SphereUIso(pos, r, uMax);
            Add(c, vMin, vMax, 0.0, ref b);
            // VMin, VMax
            c = global::Kerf.Engine.Geometry.ElSLib.SphereVIso(pos, r, vMin);
            Add(c, uMin, uMax, 0.0, ref b);
            c = global::Kerf.Engine.Geometry.ElSLib.SphereVIso(pos, r, vMax);
            Add(c, uMin, uMax, 0.0, ref b);
        }
    }

    /// <summary>
    /// Adds the patch [UMin, UMax] x [VMin, VMax] of the sphere S to B, then enlarges B by Tol. UMax - UMin can be
    /// in [0, 2*pi]; VMin and VMax past the poles are read as the sphere they cover (<see cref="SpherePatches"/>).
    /// </summary>
    public static void Add(in Sphere3D s, double uMin, double uMax, double vMin, double vMax, double tol, ref Box b)
    {
        ReduceForTurns(ref uMin, ref uMax);
        // Kerf (decision 12601): a patch past a pole is the patches of the sphere it covers
        Span<double> u = stackalloc double[SpherePieces], v1 = stackalloc double[SpherePieces], v2 = stackalloc double[SpherePieces];
        int n = SpherePatches(vMin, vMax, u, v1, v2);
        if (n == 0)
        {
            Add(s, 0.0, ref b);
        }
        for (int i = 0; i < n; i++)
        {
            ComputeSphere(s, uMin + u[i], uMax + u[i], v1[i], v2[i], ref b);
        }
        b.Enlarge(tol);
    }

    // The most pieces SpherePatches gives: the patch inside the poles and one past each
    internal const int SpherePieces = 3;

    /// <summary>
    /// A sphere's patch over [vMin, vMax] as patches inside its poles (v in [-π/2, π/2], where its parallels and the test
    /// of its extremes hold): each piece's shift of u, then its range of v. Past the pole at π/2 the sphere at (u, v) is
    /// the point at (u + π, π - v), and past -π/2 the point at (u + π, -π - v). Returns 0 where the range is past a pole by
    /// more than a half turn, or isn't a number: the whole sphere then holds it.
    /// </summary>
    /// <remarks>
    /// Kerf (decision 12601): OCCT reads the patch as given, so past a pole its parallel there (whose radius r·cos v is
    /// negative, which ElSLib turns into the circle reversed, not reflected) is the wrong arc and an extreme reached on
    /// the far side is never tested: 0.15 short at radius 5. Decision 12505 bounded such a face by the whole sphere; this
    /// rule, here for every caller, bounds it by the sphere it covers.
    /// </remarks>
    internal static int SpherePatches(double vMin, double vMax, Span<double> uShift, Span<double> v1, Span<double> v2)
    {
        const double half = M_PI / 2.0;
        if (!(vMin <= vMax) || !(vMin >= -3.0 * half) || !(vMax <= 3.0 * half))
        {
            return 0;
        }
        int n = 0;
        if (Math.Max(vMin, -half) <= Math.Min(vMax, half))
        {
            (uShift[n], v1[n], v2[n]) = (0.0, Math.Max(vMin, -half), Math.Min(vMax, half));
            n++;
        }
        if (vMax > half)
        {
            (uShift[n], v1[n], v2[n]) = (M_PI, M_PI - vMax, M_PI - Math.Max(vMin, half));
            n++;
        }
        if (vMin < -half)
        {
            (uShift[n], v1[n], v2[n]) = (M_PI, -M_PI - Math.Min(vMax, -half), -M_PI - vMin);
            n++;
        }
        return n;
    }

    /// <summary>Adds the whole sphere S to B, then enlarges B by Tol.</summary>
    public static void Add(in Sphere3D s, double tol, ref Box b)
    {
        Point3D p = s.Location;
        double r = s.Radius;
        double xmin, ymin, zmin, xmax, ymax, zmax;
        xmin = p.X - r;
        xmax = p.X + r;
        ymin = p.Y - r;
        ymax = p.Y + r;
        zmin = p.Z - r;
        zmax = p.Z + r;
        b.Update(xmin, ymin, zmin, xmax, ymax, zmax);
        b.Enlarge(tol);
    }

    /// <summary>
    /// Adds the patch [UMin, UMax] x [VMin, VMax] of the torus S to B, then enlarges B by Tol. UMax - UMin can be
    /// in [0, 2*pi]. Kerf (decision 12601): the tube's arc over [VMin, VMax] is enclosed by a polygon circumscribed about
    /// it (<see cref="MeridianPolygon"/>), and each of its corners swept over [UMin, UMax] is a circle, boxed as
    /// <see cref="Compute(double, double, double, double, in Point3D, in Point3D, in Point3D, ref Box)"/> boxes an arc.
    /// </summary>
    /// <remarks>
    /// OCCT took the tube's cross-section at its eight 45° points, on the circle: an inscribed octagon, which the tube
    /// bulges past by up to r(1 - cos π/8) between them, so the box fell short of a tilted torus (0.212 at radii 10 and 3);
    /// and a spindle torus (R &lt; r) it bounded as if its axis were the world's z (2.0 short at radii 2 and 3, tilted
    /// π/2). Every point of the patch is a weighted mean of the corners' circles at its u, Σλ(O + ρ_k e(u) + z_k Z), with
    /// ρ_k = R + r·m_k signed (a negative radius is the circle reflected through its centre, which the arc's box follows),
    /// so the boxes of those circles hold it, for ring, horn and spindle tori alike.
    /// </remarks>
    public static void Add(in Torus3D s, double uMin, double uMax, double vMin, double vMax, double tol, ref Box b)
    {
        double ra = s.MajorRadius;
        double ri = s.MinorRadius;
        Xyz zDir = s.Axis.Direction.XYZ();
        Xyz locXYZ = s.Location.XYZ();
        Point3D xd = new(s.XAxis.Direction.XYZ());
        Point3D yd = new(s.YAxis.Direction.XYZ());

        Span<double> radial = stackalloc double[MeridianCorners];
        Span<double> axial = stackalloc double[MeridianCorners];
        int n = MeridianPolygon(vMin, vMax, radial, axial);
        var sweep = new ArcSweep(uMin, uMax);
        for (int i = 0; i < n; i++)
        {
            double radius = ra + ri * radial[i];
            Point3D center = new(locXYZ + (ri * axial[i]) * zDir);
            sweep.Add(radius, radius, xd, yd, center, ref b);
        }

        b.Enlarge(tol);
    }

    // Room for the corners MeridianPolygon gives, bounded by counting, not geometry: before the cut at most twelve (an
    // arc's two ends, the two pushed out, fewer than eight of the octagon's vertices, a span being under a turn), and each
    // of the four cuts keeps every corner on its side and adds one at each change of side, at most half again as many as
    // it was given: 12, 18, 27, 40, 60. In exact arithmetic a cut of a convex polygon adds at most one net, so sixteen
    // is the most seen; rounding can make a corner near the line change side twice, which the count allows for
    internal const int MeridianCorners = 64;

    // tan(π/8) = √2 - 1: the octagon tangent to the unit circle at k·π/4 has its vertices at (±1, ±t) and (±t, ±1)
    private const double THE_TAN_PI8 = 0.41421356237309503;

    private static ReadOnlySpan<double> OctagonX => [1.0, THE_TAN_PI8, -THE_TAN_PI8, -1.0, -1.0, -THE_TAN_PI8, THE_TAN_PI8, 1.0];

    private static ReadOnlySpan<double> OctagonY => [THE_TAN_PI8, 1.0, 1.0, THE_TAN_PI8, -THE_TAN_PI8, -1.0, -1.0, -THE_TAN_PI8];

    /// <summary>
    /// The corners (cos-like, sin-like multipliers of the tube's radius), in order round it, of a convex polygon that holds
    /// the unit circle's arc over [v1, v2] (either order): the arc's ends; the ends pushed out along their rays to the
    /// octagon tangent to the circle at every k·π/4; and that octagon's vertices strictly between them; then cut to the
    /// arc's own box. A whole turn is the octagon alone. Returns the number of corners written to the spans, which hold
    /// <see cref="MeridianCorners"/>.
    /// </summary>
    /// <remarks>
    /// The arc lies in its wedge, inside the octagon and beyond the chord of its ends, a region whose corners these are:
    /// the pushed-out ends and the vertices between run along the octagon's sides, which lie outside the circle. The arc
    /// lies in its own box too (its ends, and ±1 where it crosses an axis), so in the polygon cut to that box, which keeps
    /// the part of a spindle torus that doesn't reach its axis from a box that does. The octagon touches the circle at 0,
    /// π/2, π and 3π/2, so an axis-aligned torus keeps its exact radial and axial extremes, as OCCT's points gave them.
    /// </remarks>
    internal static int MeridianPolygon(double v1, double v2, Span<double> radial, Span<double> axial)
    {
        ReduceForTurns(ref v1, ref v2);
        double t1 = Math.Min(v1, v2), t2 = Math.Max(v1, v2);
        double delta = t2 - t1;
        int n = 0;
        if (!(delta < 2.0 * M_PI))
        {
            // A whole turn or more (or a range not a number, held by the whole octagon too)
            for (int k = 0; k < 8; k++)
            {
                radial[n] = OctagonX[k];
                axial[n++] = OctagonY[k];
            }
            return n;
        }

        // As Compute: the first end in [0, 2π), the second the span past it
        t1 %= 2.0 * M_PI;
        if (t1 < 0.0)
        {
            t1 += 2.0 * M_PI;
        }
        t2 = t1 + delta;

        // The arc's own box: its ends, and the axes' ends it passes
        double c1 = Math.Cos(t1), s1 = Math.Sin(t1), c2 = Math.Cos(t2), s2 = Math.Sin(t2);
        double rLow = Math.Min(c1, c2), rHigh = Math.Max(c1, c2), zLow = Math.Min(s1, s2), zHigh = Math.Max(s1, s2);
        for (int k = (int)Math.Ceiling(t1 / (M_PI / 2.0)); k * (M_PI / 2.0) <= t2; k++)
        {
            switch (k % 4)
            {
                case 0:
                    rHigh = 1.0;
                    break;
                case 1:
                    zHigh = 1.0;
                    break;
                case 2:
                    rLow = -1.0;
                    break;
                default:
                    zLow = -1.0;
                    break;
            }
        }

        // In order round the polygon: the first end, pushed out, the vertices, the second pushed out, the second end
        Span<double> px = stackalloc double[MeridianCorners], pz = stackalloc double[MeridianCorners];
        int m = 0;
        px[m] = c1;
        pz[m++] = s1;
        m = PushedOut(t1, c1, s1, px, pz, m);
        // The vertices at (2k + 1)·π/8 strictly inside (t1, t2): fewer than eight, the span being under a turn
        for (int k = (int)Math.Floor((t1 - M_PI / 8.0) / (M_PI / 4.0)) + 1; (2 * k + 1) * (M_PI / 8.0) < t2; k++)
        {
            if ((2 * k + 1) * (M_PI / 8.0) <= t1)
            {
                continue;
            }
            int idx = k % 8;
            px[m] = OctagonX[idx];
            pz[m++] = OctagonY[idx];
        }
        m = PushedOut(t2, c2, s2, px, pz, m);
        px[m] = c2;
        pz[m++] = s2;

        // Cut to the arc's box, side by side (Sutherland and Hodgman's clipping of a convex polygon)
        Span<double> qx = stackalloc double[MeridianCorners], qz = stackalloc double[MeridianCorners];
        m = Cut(px, pz, m, qx, qz, 0, rLow, false);
        m = Cut(qx, qz, m, px, pz, 0, rHigh, true);
        m = Cut(px, pz, m, qx, qz, 1, zLow, false);
        m = Cut(qx, qz, m, px, pz, 1, zHigh, true);
        for (; n < m; n++)
        {
            radial[n] = px[n];
            axial[n] = pz[n];
        }
        return n;
    }

    // The end at angle t pushed out along its ray to the octagon's side tangent at the nearest k·π/4 (|t - k·π/4| ≤ π/8)
    private static int PushedOut(double t, double c, double s, Span<double> px, Span<double> pz, int m)
    {
        double push = 1.0 / Math.Cos(t - Math.Round(t / (M_PI / 4.0)) * (M_PI / 4.0));
        px[m] = push * c;
        pz[m++] = push * s;
        return m;
    }

    // The closed convex polygon (x, z)[0..m) cut to one side of the line x = bound (axis 0) or z = bound (axis 1), keeping
    // what is below it or above; written to (ox, oz), returning its count. A corner on the line is kept as it is, and an
    // edge that crosses it is cut where it meets it, the cut point set on the line itself
    private static int Cut(Span<double> x, Span<double> z, int m, Span<double> ox, Span<double> oz, int axis, double bound, bool below)
    {
        int n = 0;
        for (int i = 0; i < m; i++)
        {
            int j = (i + 1) % m;
            double a = axis == 0 ? x[i] : z[i], b = axis == 0 ? x[j] : z[j];
            bool aIn = below ? a <= bound : a >= bound, bIn = below ? b <= bound : b >= bound;
            if (aIn)
            {
                ox[n] = x[i];
                oz[n++] = z[i];
            }
            if (aIn != bIn)
            {
                double w = (bound - a) / (b - a);
                ox[n] = axis == 0 ? bound : x[i] + w * (x[j] - x[i]);
                oz[n++] = axis == 0 ? z[i] + w * (z[j] - z[i]) : bound;
            }
        }
        return n;
    }

    /// <summary>Adds the whole torus S to B (the 8 corners of its box), then enlarges B by Tol.</summary>
    public static void Add(in Torus3D s, double tol, ref Box b)
    {
        double rMa = s.MajorRadius;
        double rmi = s.MinorRadius;
        double r = rMa + rmi;
        Xyz o = s.Location.XYZ();
        Xyz xd = s.XAxis.Direction.XYZ();
        Xyz yd = s.YAxis.Direction.XYZ();
        Xyz zd = s.Axis.Direction.XYZ();
        // Precompute scaled direction vectors.
        Xyz rXd = r * xd;
        Xyz rYd = r * yd;
        Xyz riZd = rmi * zd;
        // Add 8 corner points of torus bounding box.
        b.Add(new Point3D(o - rXd - rYd + riZd));
        b.Add(new Point3D(o - rXd - rYd - riZd));
        b.Add(new Point3D(o + rXd - rYd + riZd));
        b.Add(new Point3D(o + rXd - rYd - riZd));
        b.Add(new Point3D(o - rXd + rYd + riZd));
        b.Add(new Point3D(o - rXd + rYd - riZd));
        b.Add(new Point3D(o + rXd + rYd + riZd));
        b.Add(new Point3D(o + rXd + rYd - riZd));
        b.Enlarge(tol);
    }

    // Adds the finite arc [aT1, aT2] of a hyperbola: its ends, its vertex when inside, and each coordinate's
    // extremum. Returns 0 if an extremum was found, 1 otherwise (unused by OCCT).
    private static int ComputeBox(in Hyperbola3D aHypr, double aT1, double aT2, ref Box aBox)
    {
        int i, iErr;
        double rmaj, rmin, a, b, abp, bam, t3, cf, eps;
        Point3D p1, p2, p3, p0;
        //
        //
        p1 = global::Kerf.Engine.Geometry.ElCLib.Value(aT1, aHypr);
        p2 = global::Kerf.Engine.Geometry.ElCLib.Value(aT2, aHypr);
        //
        aBox.Add(p1);
        aBox.Add(p2);
        //
        if (aT1 * aT2 < 0.0)
        {
            p0 = global::Kerf.Engine.Geometry.ElCLib.Value(0.0, aHypr);
            aBox.Add(p0);
        }
        //
        eps = Epsilon(1.0);
        iErr = 1;
        //
        Frame3D pos = aHypr.Position;
        Xyz xDir = pos.XDirection.XYZ();
        Xyz yDir = pos.YDirection.XYZ();
        rmaj = aHypr.MajorRadius;
        rmin = aHypr.MinorRadius;
        //
        // Find extrema for each coordinate (X, Y, Z) independently.
        // Each coordinate can have its extremum at a different parameter value.
        for (i = 1; i <= 3; ++i)
        {
            a = rmin * yDir.Coord(i);
            b = rmaj * xDir.Coord(i);
            //
            abp = a + b;
            bam = b - a;
            //
            abp = Math.Abs(abp);
            bam = Math.Abs(bam);
            //
            if (abp < eps || bam < eps)
            {
                continue;
            }
            //
            cf = bam / abp;
            t3 = 0.5 * Math.Log(cf);
            //
            if (t3 < aT1 || t3 > aT2)
            {
                continue;
            }
            // Add extremum point for this coordinate.
            p3 = global::Kerf.Engine.Geometry.ElCLib.Value(t3, aHypr);
            aBox.Add(p3);
            iErr = 0;
        }
        //
        return iErr;
    }
}
