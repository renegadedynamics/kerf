// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Gauss.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Gauss.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

using Kerf.Engine.Geometry;

using Kerf.Engine.Numerics;

using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Measurement;

/// <summary>
/// The global inertia properties of a face, or of the region of 3D space between a face and a point or a plane, by
/// adaptive and non-adaptive 2D Gauss integration.
/// </summary>
/// <remarks>
/// OCCT's <c>add</c> and <c>mult</c> function pointers (switched to the infinity-aware versions when a bound of the
/// face is infinite) are a flag read by the private methods of the same names. The coefficient arrays are spans
/// (empty for OCCT's null pointer).
/// </remarks>
internal sealed partial class MeasurementGauss
{
    /// <summary>The moments of inertia accumulated by the integration.</summary>
    private struct Inertia
    {
        //! Mass of the current system (without density).
        //! May correspond to: length, area, volume.
        public double Mass;

        //! Static moments of inertia.
        public double Ix;
        public double Iy;
        public double Iz;

        //! Quadratic moments of inertia.
        public double Ixx;
        public double Iyy;
        public double Izz;
        public double Ixy;
        public double Ixz;
        public double Iyz;

        /// <summary>Zeroes all values.</summary>
        public void Reset() => this = default;
    }

    /// <summary>The types of geometric objects.</summary>
    public enum BRepGProp_GaussType
    {
        /// <summary>A 3D closed region of space delimited by a surface, a point and a surface, or a plane and a surface.</summary>
        Vinert = 0,

        /// <summary>A face in 3D space.</summary>
        Sinert,
    }

    // If the following is defined the error of algorithm is calculated by static moments
    // #define IS_MIN_DIM (defined: the code under #ifndef IS_MIN_DIM is left out)

    // Minimal value of interval's range for computation | minimal value of "dim" | ...
    private const double EPS_PARAM = 1.0e-12;
    private const double EPS_DIM = 1.0e-30;
    private const double ERROR_ALGEBR_RATIO = 2.0 / 3.0;

    // Maximum of GaussPoints on a subinterval and maximum of subintervals
    private static readonly int Gpm = NumericTables.GaussPointsMax();
    private const int SUBS_POWER = 32;
    private static readonly int Sm = SUBS_POWER * Gpm + 1;

    // Kerf (decision 89216): the most splits of an arc past its own intervals, if it has fewer, and of a line, across
    private const int SplitsAcross = 32;

    // And how many lines may miss for all that before the face is integrated along
    private const int MostLost = 8;

    // For the tests (decision 3091), on this thread, counted only while s_counting is set (a static read, nothing else, in
    // production): the passes whose target the face's own size raised and kept, the passes integrated again unseeded, and
    // the boundary intervals integrated in all
    internal static bool s_counting;

    [ThreadStatic]
    internal static int s_seeds;

    [ThreadStatic]
    internal static int s_unseeded;

    [ThreadStatic]
    internal static long s_arcIntervals;

    // For the tests (decision 89216), on this thread: the passes integrated across the face, and whether none is to be
    [ThreadStatic]
    internal static int s_across;

    [ThreadStatic]
    internal static bool s_neverAcross;

    private readonly BRepGProp_GaussType _type; //!< Type of geometric object
    private bool _isInf;                        //!< add and mult are AddInf and MultInf

    /// <summary>An integrator for the given type of object.</summary>
    public MeasurementGauss(BRepGProp_GaussType type)
    {
        _type = type;
        _isInf = false;
    }

    // Auxiliary inner functions to perform arithmetic operations.
    private static double Add(double a, double b) => a + b;

    private static double AddInf(double a, double b)
    {
        if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(a))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(b))
            {
                return 0.0;
            }
            else
            {
                return global::Kerf.Engine.Foundation.Precision.Infinite();
            }
        }

        if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(b))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(a))
            {
                return 0.0;
            }
            else
            {
                return global::Kerf.Engine.Foundation.Precision.Infinite();
            }
        }

        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(a))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(b))
            {
                return 0.0;
            }
            else
            {
                return -global::Kerf.Engine.Foundation.Precision.Infinite();
            }
        }

        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(b))
        {
            if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(a))
            {
                return 0.0;
            }
            else
            {
                return -global::Kerf.Engine.Foundation.Precision.Infinite();
            }
        }

        return a + b;
    }

    private static double Mult(double a, double b) => a * b;

    private static double MultInf(double a, double b)
    {
        if ((a == 0.0) || (b == 0.0)) // strictly zerro (without any tolerances)
        {
            return 0.0;
        }

        if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(a))
        {
            if (b < 0.0)
            {
                return -global::Kerf.Engine.Foundation.Precision.Infinite();
            }
            else
            {
                return global::Kerf.Engine.Foundation.Precision.Infinite();
            }
        }

        if (global::Kerf.Engine.Foundation.Precision.IsPositiveInfinite(b))
        {
            if (a < 0.0)
            {
                return -global::Kerf.Engine.Foundation.Precision.Infinite();
            }
            else
            {
                return global::Kerf.Engine.Foundation.Precision.Infinite();
            }
        }

        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(a))
        {
            if (b < 0.0)
            {
                return +global::Kerf.Engine.Foundation.Precision.Infinite();
            }
            else
            {
                return -global::Kerf.Engine.Foundation.Precision.Infinite();
            }
        }

        if (global::Kerf.Engine.Foundation.Precision.IsNegativeInfinite(b))
        {
            if (a < 0.0)
            {
                return +global::Kerf.Engine.Foundation.Precision.Infinite();
            }
            else
            {
                return -global::Kerf.Engine.Foundation.Precision.Infinite();
            }
        }

        return a * b;
    }

    // OCCT's function pointers add and mult
    private double AddCore(double a, double b) => _isInf ? AddInf(a, b) : Add(a, b);

    private double MultCore(double a, double b) => _isInf ? MultInf(a, b) : Mult(a, b);

    private static int MaxSubs(int n, int coeff = 32) =>
        IntegerLast() / coeff < n ? IntegerLast() : n * coeff + 1;

    private static void Init(math_Vector outVec, double value, int first = 0, int last = 0)
    {
        if (last - first == 0)
        {
            outVec.Init(value);
        }
        else
        {
            for (int i = first; i <= last; ++i)
            {
                outVec.Value(i) = value;
            }
        }
    }

    private static void InitMass(double value, int first, int last, NCollection_Array1<Inertia>? array)
    {
        if (array is null)
        {
            return;
        }

        int aFirst = first;
        int aLast = last;

        if (last - first == 0)
        {
            aFirst = array.Lower();
            aLast = array.Upper();
        }

        for (int i = aFirst; i <= aLast; ++i)
        {
            array.ChangeValue(i).Mass = value;
        }
    }

    // The index of the first largest value, as math_Vector.Max gives it over OCCT's vector of `upper` values (1,953 for each
    // subdivision, or more where OCCT's grew), from the part written so far. What's after it is all zeros, so can't change
    // the answer unless everything here is negative: then the first of them, as Max would find it (decision 2077)
    private static int MaxOfWritten(math_Vector values, int written, int upper)
    {
        int largest = 0;
        double x = double.MinValue;
        for (int index = values.Lower(), last = Min(written, values.Upper()); index <= last; index++)
        {
            double value = values.Value(index);
            if (value > x)
            {
                x = value;
                largest = index;
            }
        }

        return x >= 0.0 || written >= upper ? largest : written + 1;
    }

    // Compute's work vectors: one set a thread is reused for every face. A computation writes every entry it reads before
    // reading it (the Gauss points and weights of each order it uses, InitMass and Init over the subdivisions it can reach,
    // the bounds FillIntervalBounds makes), so a set is rented as the last computation left it, and never cleared (unit 15B;
    // it was cleared whole on every rent, 37 kB on average, a fifth of the integration's time on the enclosure). OCCT's are
    // of Sm (1,953) subdivisions, about 500 kB, two of them large objects, which only a face of 61 knot intervals uses; these
    // start at one interval's and grow, keeping what they hold, to what the face's knots can reach (decision 2077). Two more
    // than that: Max's answer past the written part (MaxOfWritten) is read as an index too.
    private sealed class GaussWork
    {
        public const int Spare = 2;

        public static readonly int Initial = MaxSubs(1) + Spare;

        private static readonly int NbGaussPoint = RealToInt(Math.Ceiling(ERROR_ALGEBR_RATIO * Gpm));

        // Only held weakly, as it's used rarely and is large: a thread never pins it for its life
        [ThreadStatic]
        private static WeakReference<GaussWork>? t_spare;

        public NCollection_Array1<Inertia> InertiaL = new(1, Initial), InertiaU = new(1, Initial);
        public readonly math_Vector[] LGaussP = Pair(), LGaussW = Pair(), UGaussP = Pair(), UGaussW = Pair();
        public math_Vector L1 = new(1, Initial), L2 = new(1, Initial), U1 = new(1, Initial), U2 = new(1, Initial);
        public math_Vector ErrL = new(1, Initial, 0.0), ErrU = new(1, Initial, 0.0), ErrUL = new(1, Initial, 0.0);

        private static math_Vector[] Pair() => [new math_Vector(1, Gpm), new math_Vector(1, NbGaussPoint)];

        public static GaussWork Rent()
        {
            GaussWork? work = null;
            if (t_spare is null || !t_spare.TryGetTarget(out work))
            {
                return new GaussWork();
            }
            t_spare.SetTarget(null!); // A computation inside a computation takes its own
            return work;
        }

        public static void Return(GaussWork work)
        {
            if (t_spare is null)
            {
                t_spare = new WeakReference<GaussWork>(work);
            }
            else
            {
                t_spare.SetTarget(work);
            }
        }
    }

    // upper: the length OCCT's vectors have now (Sm, or what they grew to), which the vectors here stand for
    private static int FillIntervalBounds(double a,
                                          double b,
                                          NCollection_Array1<double> knots,
                                          int numSubs,
                                          ref int upper,
                                          ref NCollection_Array1<Inertia> inerts,
                                          ref math_Vector param1,
                                          ref math_Vector param2,
                                          ref math_Vector error,
                                          ref math_Vector? commonError)
    {
        int size = Max(knots.Upper(), MaxSubs(knots.Upper() - 1, numSubs));

        if (size - 1 > upper)
        {
            // OCCT's vectors grow, as new ones
            upper = size;
            int fresh = size + GaussWork.Spare;
            inerts = new NCollection_Array1<Inertia>(1, fresh);
            param1 = new math_Vector(1, fresh);
            param2 = new math_Vector(1, fresh);
            error = new math_Vector(1, fresh, 0.0);

            if (commonError is not null)
            {
                commonError = new math_Vector(1, fresh, 0.0);
            }
        }
        else if (Min(MaxSubs(knots.Upper() + 1, numSubs), upper) + GaussWork.Spare > param1.Upper())
        {
            // OCCT's don't, and these are too short for what the face's knots reach (the subdivisions of one interval more
            // than there are knots, the most the bounds make, or OCCT's length if less): longer, keeping what they hold
            int longer = Min(MaxSubs(knots.Upper() + 1, numSubs), upper) + GaussWork.Spare;
            var grown = new NCollection_Array1<Inertia>(1, longer);
            inerts.AsSpan().CopyTo(grown.AsSpan());
            inerts = grown;
            param1 = Longer(param1, longer);
            param2 = Longer(param2, longer);
            error = Longer(error, longer);

            if (commonError is not null)
            {
                commonError = Longer(commonError, longer);
            }
        }

        int j = 1, k = 1;
        param1.Value(j++) = a;

        int length = knots.Upper();
        for (int i = 1; i <= length; ++i)
        {
            double kn = knots[i];
            if (a < kn)
            {
                if (kn < b)
                {
                    param1.Value(j++) = kn;
                    param2.Value(k++) = kn;
                }
                else
                {
                    break;
                }
            }
        }

        param2.Value(k) = b;
        return k;
    }

    private static math_Vector Longer(math_Vector vector, int upper)
    {
        var longer = new math_Vector(1, upper, 0.0);
        for (int i = vector.Lower(); i <= vector.Upper(); i++)
        {
            longer.Value(i) = vector.Value(i);
        }

        return longer;
    }

    private static void ComputeVInertiaOfElementaryPart(in Point3D point,
                                                        in Vector3D normal,
                                                        in Point3D location,
                                                        double weight,
                                                        ReadOnlySpan<double> coeff,
                                                        bool isByPoint,
                                                        ref Inertia outInertia)
    {
        double x = point.X - location.X;
        double y = point.Y - location.Y;
        double z = point.Z - location.Z;

        double xn = normal.X * weight;
        double yn = normal.Y * weight;
        double zn = normal.Z * weight;

        if (isByPoint)
        {
            /////////////////////                        ///////////////////////
            //    OFV code     //                        //    Initial code   //
            /////////////////////                        ///////////////////////
            // modified by APO

            double dv = x * xn + y * yn + z * zn; // xyz  = x * y * z;
            outInertia.Mass += dv / 3.0;       // Ixyi += zn * xyz;
            outInertia.Ix += 0.25 * x * dv;    // Iyzi += xn * xyz;
            outInertia.Iy += 0.25 * y * dv;    // Ixzi += yn * xyz;
            outInertia.Iz += 0.25 * z * dv;    // xi = x * x * x * xn / 3.0;
            x -= coeff[0];                     // yi = y * y * y * yn / 3.0;
            y -= coeff[1];                     // zi = z * z * z * zn / 3.0;
            z -= coeff[2];                     // Ixxi += (yi + zi);
            dv *= 0.2;                            // Iyyi += (xi + zi);
            outInertia.Ixy -= x * y * dv;      // Izzi += (xi + yi);
            outInertia.Iyz -= y * z * dv;      // x -= Coeff[0];
            outInertia.Ixz -= x * z * dv;      // y -= Coeff[1];
            x *= x;                               // z -= Coeff[2];
            y *= y;                               // dv = x * xn + y * yn + z * zn;
            z *= z;                               // dvi +=  dv;
            outInertia.Ixx += (y + z) * dv;    // Ixi += x * dv;
            outInertia.Iyy += (x + z) * dv;    // Iyi += y * dv;
            outInertia.Izz += (x + y) * dv;    // Izi += z * dv;
        }
        else
        { // By plane
            double s = xn * coeff[0] + yn * coeff[1] + zn * coeff[2];

            double d1 = coeff[0] * x + coeff[1] * y + coeff[2] * z - coeff[3];

            double d2 = d1 * d1;
            double d3 = d1 * d2 / 3.0;
            double dv = s * d1;

            outInertia.Mass += dv;
            outInertia.Ix += (x - (coeff[0] * d1 * 0.5)) * dv;
            outInertia.Iy += (y - (coeff[1] * d1 * 0.5)) * dv;
            outInertia.Iz += (z - (coeff[2] * d1 * 0.5)) * dv;

            double px = x - coeff[0] * d1;
            double py = y - coeff[1] * d1;
            double pz = z - coeff[2] * d1;

            x = px * px * d1 + px * coeff[0] * d2 + coeff[0] * coeff[0] * d3;
            y = py * py * d1 + py * coeff[1] * d2 + coeff[1] * coeff[1] * d3;
            z = pz * pz * d1 + pz * coeff[2] * d2 + coeff[2] * coeff[2] * d3;

            outInertia.Ixx += (y + z) * s;
            outInertia.Iyy += (x + z) * s;
            outInertia.Izz += (x + y) * s;

            d2 *= 0.5;

            x = (py * pz * d1) + (py * coeff[2] * d2) + (pz * coeff[1] * d2) + (coeff[1] * coeff[2] * d3);
            y = (px * pz * d1) + (pz * coeff[0] * d2) + (px * coeff[2] * d2) + (coeff[0] * coeff[2] * d3);
            z = (px * py * d1) + (px * coeff[1] * d2) + (py * coeff[0] * d2) + (coeff[0] * coeff[1] * d3);

            outInertia.Ixy -= z * s;
            outInertia.Iyz -= x * s;
            outInertia.Ixz -= y * s;
        }
    }

    private void ComputeSInertiaOfElementaryPart(in Point3D point,
                                                 in Vector3D normal,
                                                 in Point3D location,
                                                 double weight,
                                                 ref Inertia outInertia)
    {
        // ds - Jacobien (x, y, z) -> (u, v) = ||n||
        double ds = MultCore(normal.Magnitude, weight);
        double x = AddCore(point.X, -location.X);
        double y = AddCore(point.Y, -location.Y);
        double z = AddCore(point.Z, -location.Z);

        outInertia.Mass = AddCore(outInertia.Mass, ds);

        double xdS = MultCore(x, ds);
        double ydS = MultCore(y, ds);
        double zdS = MultCore(z, ds);

        outInertia.Ix = AddCore(outInertia.Ix, xdS);
        outInertia.Iy = AddCore(outInertia.Iy, ydS);
        outInertia.Iz = AddCore(outInertia.Iz, zdS);
        outInertia.Ixy = AddCore(outInertia.Ixy, MultCore(x, ydS));
        outInertia.Iyz = AddCore(outInertia.Iyz, MultCore(y, zdS));
        outInertia.Ixz = AddCore(outInertia.Ixz, MultCore(x, zdS));

        double xXdS = MultCore(x, xdS);
        double yYdS = MultCore(y, ydS);
        double zZdS = MultCore(z, zdS);

        outInertia.Ixx = AddCore(outInertia.Ixx, AddCore(yYdS, zZdS));
        outInertia.Iyy = AddCore(outInertia.Iyy, AddCore(xXdS, zZdS));
        outInertia.Izz = AddCore(outInertia.Izz, AddCore(xXdS, yYdS));
    }

    private void CheckBounds(double u1, double u2, double v1, double v2)
    {
        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(u1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(u2) || global::Kerf.Engine.Foundation.Precision.IsInfinite(v1)
            || global::Kerf.Engine.Foundation.Precision.IsInfinite(v2))
        {
            _isInf = true;
        }
    }

    private void AddAndRestoreInertia(in Inertia inInertia, ref Inertia outInertia)
    {
        outInertia.Mass = AddCore(outInertia.Mass, inInertia.Mass);
        outInertia.Ix = AddCore(outInertia.Ix, inInertia.Ix);
        outInertia.Iy = AddCore(outInertia.Iy, inInertia.Iy);
        outInertia.Iz = AddCore(outInertia.Iz, inInertia.Iz);
        outInertia.Ixx = AddCore(outInertia.Ixx, inInertia.Ixx);
        outInertia.Iyy = AddCore(outInertia.Iyy, inInertia.Iyy);
        outInertia.Izz = AddCore(outInertia.Izz, inInertia.Izz);
        outInertia.Ixy = AddCore(outInertia.Ixy, inInertia.Ixy);
        outInertia.Ixz = AddCore(outInertia.Ixz, inInertia.Ixz);
        outInertia.Iyz = AddCore(outInertia.Iyz, inInertia.Iyz);
    }

    private void MultAndRestoreInertia(double value, ref Inertia inOutInertia)
    {
        inOutInertia.Mass = MultCore(inOutInertia.Mass, value);
        inOutInertia.Ix = MultCore(inOutInertia.Ix, value);
        inOutInertia.Iy = MultCore(inOutInertia.Iy, value);
        inOutInertia.Iz = MultCore(inOutInertia.Iz, value);
        inOutInertia.Ixx = MultCore(inOutInertia.Ixx, value);
        inOutInertia.Iyy = MultCore(inOutInertia.Iyy, value);
        inOutInertia.Izz = MultCore(inOutInertia.Izz, value);
        inOutInertia.Ixy = MultCore(inOutInertia.Ixy, value);
        inOutInertia.Ixz = MultCore(inOutInertia.Ixz, value);
        inOutInertia.Iyz = MultCore(inOutInertia.Iyz, value);
    }

    private static void Convert(in Inertia inertia,
                                ref Point3D outGravityCenter,
                                ref Matrix3x3 outMatrixOfInertia,
                                ref double outMass)
    {
        if (Math.Abs(inertia.Mass) >= EPS_DIM)
        {
            double invMass = 1.0 / inertia.Mass;
            outGravityCenter = outGravityCenter.WithX(inertia.Ix * invMass);
            outGravityCenter = outGravityCenter.WithY(inertia.Iy * invMass);
            outGravityCenter = outGravityCenter.WithZ(inertia.Iz * invMass);

            outMass = inertia.Mass;
        }
        else
        {
            outMass = 0.0;
            outGravityCenter = outGravityCenter.WithCoord(0.0, 0.0, 0.0);
        }

        outMatrixOfInertia = new Matrix3x3(new Xyz(inertia.Ixx, -inertia.Ixy, -inertia.Ixz),
                                           new Xyz(-inertia.Ixy, inertia.Iyy, -inertia.Iyz),
                                           new Xyz(-inertia.Ixz, -inertia.Iyz, inertia.Izz));
    }

    private static void Convert(in Inertia inertia,
                                ReadOnlySpan<double> coeff,
                                bool isByPoint,
                                ref Point3D outGravityCenter,
                                ref Matrix3x3 outMatrixOfInertia,
                                ref double outMass)
    {
        global::Kerf.Engine.Measurement.MeasurementGauss.Convert(inertia, ref outGravityCenter, ref outMatrixOfInertia, ref outMass);
        // a region bounded by a plane has its mass and centre too (decision 1468; OCCT tested isByPoint here as well,
        // so it cleared them)
        if (Math.Abs(inertia.Mass) >= EPS_DIM)
        {
            double invMass = 1.0 / inertia.Mass;
            if (isByPoint)
            {
                outGravityCenter = outGravityCenter.WithX(coeff[0] + inertia.Ix * invMass);
                outGravityCenter = outGravityCenter.WithY(coeff[1] + inertia.Iy * invMass);
                outGravityCenter = outGravityCenter.WithZ(coeff[2] + inertia.Iz * invMass);
            }
            else
            {
                outGravityCenter = outGravityCenter.WithX(inertia.Ix * invMass);
                outGravityCenter = outGravityCenter.WithY(inertia.Iy * invMass);
                outGravityCenter = outGravityCenter.WithZ(inertia.Iz * invMass);
            }

            outMass = inertia.Mass;
        }
        else
        {
            outMass = 0.0;
            outGravityCenter = outGravityCenter.WithCoord(0.0, 0.0, 0.0);
        }

        outMatrixOfInertia = new Matrix3x3(new Xyz(inertia.Ixx, inertia.Ixy, inertia.Ixz),
                                           new Xyz(inertia.Ixy, inertia.Iyy, inertia.Iyz),
                                           new Xyz(inertia.Ixz, inertia.Iyz, inertia.Izz));
    }

    /// <summary>
    /// The global properties of the region between the bounded face and a point (<paramref name="isByPoint"/>,
    /// <paramref name="coeff"/> the shift of the point from <paramref name="location"/>) or a plane (its
    /// coefficients, the constant shifted to the location), or of the face itself, by adaptive Gauss integration.
    /// With <paramref name="eps"/> above 0.001 the integration isn't adaptive.
    /// </summary>
    /// <returns>The relative error, |(M(i+1) - M(i)) / M(i+1)| for two successive steps.</returns>
    public double Compute(FaceIntegrand surface,
                          Domain domain,
                          in Point3D location,
                          double eps,
                          ReadOnlySpan<double> coeff,
                          bool isByPoint,
                          ref double outMass,
                          ref Point3D outGravityCenter,
                          ref Matrix3x3 outInertia)
    {
        GaussWork work = GaussWork.Rent();
        try
        {
            return ComputeWith(work, surface, domain, location, eps, coeff, isByPoint, seedable: true, mayCross: true, ref outMass, ref outGravityCenter, ref outInertia);
        }
        finally
        {
            surface.Across = false;
            GaussWork.Return(work);
        }
    }

    private double ComputeWith(GaussWork work,
                               FaceIntegrand surface,
                               Domain domain,
                               in Point3D location,
                               double eps,
                               ReadOnlySpan<double> coeff,
                               bool isByPoint,
                               bool seedable,
                               bool mayCross,
                               ref double outMass,
                               ref Point3D outGravityCenter,
                               ref Matrix3x3 outInertia)
    {
        bool isErrorCalculation = 0.0 > eps || eps < 0.001;
        bool isVerifyComputation = 0.0 < eps && eps < 0.001;

        double epsilon = Math.Abs(eps);

        Inertia inertia = new();
        NCollection_Array1<Inertia> inertiaL = work.InertiaL;
        NCollection_Array1<Inertia> inertiaU = work.InertiaU;

        // Prepare Gauss points and weights
        math_Vector[] lGaussP = work.LGaussP, lGaussW = work.LGaussW, uGaussP = work.UGaussP, uGaussW = work.UGaussW;

        math_Vector L1 = work.L1, L2 = work.L2, U1 = work.U1, U2 = work.U2;

        math_Vector errL = work.ErrL, errU = work.ErrU;
        math_Vector? errUL = work.ErrUL;

        // How far each error vector has been written: past that it holds its initial zeros
        int writtenL = 0, writtenU = 0;

        // The length OCCT's L and U vectors have (they only grow, as new ones, past Sm)
        int upperL = Sm, upperU = Sm;

        // Face parametrization in U and V direction
        double bv1, bv2, bu1, bu2;
        surface.Bounds(out bu1, out bu2, out bv1, out bv2);
        CheckBounds(bu1, bu2, bv1, bv2);

        //
        int numSubs = SUBS_POWER;
        Face f = surface.GetFace();
        bool isNaturalRestriction = (f.ChildCount == 0); //theSurface.NaturalRestriction();

        double cIx, cIy, cIz, cIxy, cIxz, cIyz;
        Span<double> cDim = stackalloc double[2];
        Span<double> cIxx = stackalloc double[2];
        Span<double> cIyy = stackalloc double[2];
        Span<double> cIzz = stackalloc double[2];

        // Boundary curve parametrization
        double u1 = bu1, u2, l1, l2, lm, lr, l, v;

        // On the boundary curve u-v
        Point2D puv;
        Vector2D vuv;
        double dul; // Dul = Du / Dl

        int iLS, iLSubEnd, iGL, iGLEnd, iL, kL, kLEnd, il, jl;
        Span<int> nbLGaussP = stackalloc int[2];
        Span<int> lRange = stackalloc int[2];
        int i, iUSubEnd, kU, kUEnd, IU, ju;
        Span<int> nbUGaussP = stackalloc int[2];
        Span<int> uRange = stackalloc int[2];
        int uMaxSubs, lMaxSubs;

        double errorU, errorL, errorLMax = 0.0, Eps = 0.0, epsL = 0.0, epsU = 0.0;
        iGLEnd = isErrorCalculation ? 2 : 1;

        // Kerf: by the basis's degrees on a swept or offset surface (decision 2979)
        nbUGaussP[0] = surface.IntegrationSIntOrder(epsilon);
        nbUGaussP[1] = RealToInt(Math.Ceiling(ERROR_ALGEBR_RATIO * nbUGaussP[0]));

        NumericTables.GaussPoints(nbUGaussP[0], uGaussP[0]);
        NumericTables.GaussWeights(nbUGaussP[0], uGaussW[0]);
        NumericTables.GaussPoints(nbUGaussP[1], uGaussP[1]);
        NumericTables.GaussWeights(nbUGaussP[1], uGaussW[1]);

        // Kerf: the surface's spans, an offset's, extrusion's or revolution's basis's too (decision 2455)
        double[] uSpans = surface.IntegrationUKnots(), vSpans = surface.IntegrationVKnots();

        // Kerf (decision 89216): a long face's inner integral runs across it, not along it
        if (mayCross && isVerifyComputation && !s_neverAcross && !surface.Across && !isNaturalRestriction && surface.RunsAcross(domain, uSpans, vSpans, epsilon))
        {
            surface.Across = true;
            surface.Bounds(out bu1, out bu2, out bv1, out bv2);
            u1 = bu1;
            (uSpans, vSpans) = (vSpans, uSpans);
        }

        var uKnots = new NCollection_Array1<double>(1, uSpans.Length);
        uSpans.CopyTo(uKnots.AsSpan());

        // Kerf (decision 3152): an interval narrower than this holds nothing. OCCT's 1e-12, or less than half the least gap
        // between the face's U spans where its knots crowd closer than that, so a span between two such knots is integrated
        double narrowU = IntegrationSpans.ApartKeeping(uSpans);

        Span<Inertia> local = stackalloc Inertia[2];

        // Kerf (decision 89216): across, what is stated and stopped at is the sum of every interval's error, along the boundary and
        // within the lines across it. OCCT's is the largest interval's, its lines' own error overwritten with nought: of many
        // spans, each may miss by the whole precision
        // So that their sum meets the precision, each arc is held to its share of it, and the lines to a tenth, against the largest
        // line met, by the sum over their own intervals. Where that takes many splits the face is integrated along, as before
        bool summed = surface.Across, missed = false;
        int lost = 0;
        double withinLines = 0.0, errorSum = 0.0, largestLine = 0.0, share = summed ? 0.9 / Max(1, surface.ArcCount) : 0.9;
        for (int part = 1; summed && part <= 3; part++)
        {
            // From the first line on: an arc beside the face's first V, met first, was held to the size of its own lines, nought
            Inertia line = Line(surface, uSpans, location, isByPoint, coeff, GaussRule.Of(nbUGaussP[0]), bu1, bu2, bv1 + 0.25 * part * (bv2 - bv1));
            largestLine = Max(largestLine, Math.Abs(line.Mass));
        }


        // Kerf (decision 3091): whether the face's own size has been worked out for the least error target of its arcs, and
        // the fixed figure that raised the target (0 where it didn't)
        bool seeded = !seedable;
        double raisedBy = 0.0;

        while (isNaturalRestriction || domain.More())
        {
            if (isNaturalRestriction)
            {
                nbLGaussP[0] = Min(2 * nbUGaussP[0], NumericTables.GaussPointsMax());
            }
            else
            {
                if (!surface.Load(domain.Value()))
                {
                    return global::Kerf.Engine.Foundation.Precision.Infinite();
                }

                nbLGaussP[0] = surface.LIntOrder(epsilon);
            }

            nbLGaussP[1] = RealToInt(Math.Ceiling(ERROR_ALGEBR_RATIO * nbLGaussP[0]));

            NumericTables.GaussPoints(nbLGaussP[0], lGaussP[0]);
            NumericTables.GaussWeights(nbLGaussP[0], lGaussW[0]);
            NumericTables.GaussPoints(nbLGaussP[1], lGaussP[1]);
            NumericTables.GaussWeights(nbLGaussP[1], lGaussW[1]);

            NCollection_Array1<double> lKnots;
            if (isNaturalRestriction)
            {
                lKnots = new NCollection_Array1<double>(1, vSpans.Length);
                vSpans.CopyTo(lKnots.AsSpan());
            }
            else if (surface.LKnotsSuffice)
            {
                lKnots = new NCollection_Array1<double>(1, surface.LIntSubs() + 1);
                surface.LKnots(lKnots);
            }
            else
            {
                // Kerf: the arc's own spans and where it crosses the surface's V spans (decision 2978)
                double[] lSpans = surface.IntegrationLKnots();
                lKnots = new NCollection_Array1<double>(1, lSpans.Length);
                lSpans.CopyTo(lKnots.AsSpan());
            }

            if (isNaturalRestriction)
            {
                l1 = bv1;
                l2 = bv2;
            }
            else
            {
                l1 = surface.FirstParameter();
                l2 = surface.LastParameter();
            }

            errorL = 0.0;
            kLEnd = 1;
            jl = 0;

            // Kerf (decision 3152): as narrowU, from the L spans
            double narrowL = IntegrationSpans.ApartKeeping(lKnots.AsSpan());

            // Kerf (decision 89217): an arc of very many spans (an intersection's fitted curve) is taken in runs of them
            if (isVerifyComputation && !isNaturalRestriction
                && TryCrowdedArc(surface, lKnots, l1, l2, uSpans, vSpans, narrowU, nbUGaussP[0], surface.LIntOrder(epsilon), share, location, epsilon, Eps, coeff, isByPoint,
                                 out Inertia crowded, out double crowdedError))
            {
                AddAndRestoreInertia(crowded, ref inertia);
                Eps = Max(Eps, Math.Abs(crowded.Mass) * epsilon);
                epsL = share * Eps;
                errorSum += crowdedError;
                errorLMax = summed ? errorSum : Max(errorLMax, crowdedError);
            }
            // Kerf (decision 3156): the arc's whole range by the same rule as its intervals
            else if (Math.Abs(l2 - l1) > narrowL)
            {
                iLSubEnd = FillIntervalBounds(l1, l2, lKnots, numSubs, ref upperL, ref inertiaL, ref L1, ref L2, ref errL, ref errUL);
                (work.InertiaL, work.L1, work.L2, work.ErrL, work.ErrUL) = (inertiaL, L1, L2, errL, errUL!);
                lMaxSubs = MeasurementGauss.MaxSubs(iLSubEnd);

                if (lMaxSubs > Sm)
                {
                    // Kerf: as many subdivisions past the arc's own intervals as OCCT allows in all, where 2978's breaks
                    // give it more than a few dozen (a B-spline face with a hundred knots, crossed); the vectors made long enough
                    lMaxSubs = Max(Sm, iLSubEnd + Sm);
                    if (lMaxSubs + GaussWork.Spare > Min(Min(inertiaL.Upper(), L1.Upper()), Min(L2.Upper(), Min(errL.Upper(), errUL!.Upper()))))
                    {
                        int longer = lMaxSubs + GaussWork.Spare;
                        var grown = new NCollection_Array1<Inertia>(1, longer);
                        inertiaL.AsSpan().CopyTo(grown.AsSpan());
                        (inertiaL, L1, L2, errL, errUL) = (grown, Longer(L1, longer), Longer(L2, longer), Longer(errL, longer), Longer(errUL!, longer));
                        (work.InertiaL, work.L1, work.L2, work.ErrL, work.ErrUL) = (inertiaL, L1, L2, errL, errUL);
                    }
                }

                if (summed)
                {
                    lMaxSubs = Min(lMaxSubs, iLSubEnd + Max(iLSubEnd, SplitsAcross));

                    // What an earlier arc of more intervals left past that isn't cleared below, and isn't this arc's to split
                    writtenL = 0;
                }

                MeasurementGauss.InitMass(0.0, 1, lMaxSubs, inertiaL);
                MeasurementGauss.Init(errL, 0.0, 1, lMaxSubs);
                MeasurementGauss.Init(errUL!, 0.0, 1, lMaxSubs);

                do // while: L
                {
                    writtenL = Max(writtenL, jl + 1);
                    if (++jl > iLSubEnd)
                    {
                        lRange[0] = il = MaxOfWritten(errL, writtenL, upperL);
                        lRange[1] = jl;
                        L1.Value(jl) = (L1.Value(il) + L2.Value(il)) * 0.5;
                        L2.Value(jl) = L2.Value(il);
                        L2.Value(il) = L1.Value(jl);
                    }
                    else
                    {
                        lRange[0] = il = jl;
                    }

                    if (jl == lMaxSubs || Math.Abs(L2.Value(jl) - L1.Value(jl)) < narrowL)
                    {
                        if (kLEnd == 1)
                        {
                            inertiaL.ChangeValue(jl).Reset();
                            errL.Value(jl) = 0.0;
                        }
                        else
                        {
                            --jl;
                            missed = summed;
                            epsL = errorL;
                            Eps = epsL / 0.9;
                            break;
                        }
                    }
                    else
                    {
                        for (kL = 0; kL < kLEnd; kL++)
                        {
                            iLS = lRange[kL];
                            lm = 0.5 * (L2.Value(iLS) + L1.Value(iLS));
                            lr = 0.5 * (L2.Value(iLS) - L1.Value(iLS));

                            cIx = cIy = cIz = cIxy = cIxz = cIyz = 0.0;
                            withinLines = 0.0;

                            for (iGL = 0; iGL < iGLEnd; ++iGL)
                            {
                                cDim[iGL] = cIxx[iGL] = cIyy[iGL] = cIzz[iGL] = 0.0;

                                for (iL = 1; iL <= nbLGaussP[iGL]; iL++)
                                {
                                    // One face of a large thin ring is integrated for seconds: the token in
                                    // force is asked at every point along the boundary (decision 3577)
                                    Kerf.Cancellation.ThrowIfRequested();
                                    l = lm + lr * lGaussP[iGL].Value(iL);
                                    if (isNaturalRestriction)
                                    {
                                        v = l;
                                        u2 = bu2;
                                        dul = lGaussW[iGL].Value(iL);
                                    }
                                    else
                                    {
                                        surface.D12d(l, out puv, out vuv);
                                        dul = vuv.Y * lGaussW[iGL].Value(iL); // Dul = Du / Dl

                                        if (summed ? Math.Abs(dul) * (l2 - l1) < FaceIntegrand.StillAcross * (bv2 - bv1) : Math.Abs(dul) < EPS_PARAM)
                                        {
                                            continue;
                                        }

                                        v = puv.Y;
                                        u2 = puv.X;

                                        // Check on cause out off bounds of value current parameter
                                        if (v < bv1)
                                        {
                                            v = bv1;
                                        }
                                        else if (v > bv2)
                                        {
                                            v = bv2;
                                        }

                                        if (u2 < bu1)
                                        {
                                            u2 = bu1;
                                        }
                                        else if (u2 > bu2)
                                        {
                                            u2 = bu2;
                                        }

                                        if (summed && Math.Abs(puv.X - u2) > FaceIntegrand.Rounding * (bu2 - bu1))
                                        {
                                            // Past the face's bounds after all: along
                                            lost = MostLost + 1;
                                        }
                                    }

                                    errUL!.Value(iLS) = 0.0;
                                    kUEnd = 1;
                                    ju = 0;

                                    // Kerf (decision 3156): a boundary point's U extent by the same rule as the U intervals
                                    if (Math.Abs(u2 - u1) < narrowU)
                                    {
                                        continue;
                                    }

                                    math_Vector? dummy = null;
                                    iUSubEnd = FillIntervalBounds(u1, u2, uKnots, numSubs, ref upperU, ref inertiaU, ref U1, ref U2, ref errU, ref dummy);
                                    (work.InertiaU, work.U1, work.U2, work.ErrU) = (inertiaU, U1, U2, errU);

                                    uMaxSubs = MeasurementGauss.MaxSubs(iUSubEnd);

                                    if (uMaxSubs > Sm)
                                    {
                                        // Kerf: as L's (decision 2978)
                                        uMaxSubs = Max(Sm, iUSubEnd + Sm);
                                        if (uMaxSubs + GaussWork.Spare > Min(Min(inertiaU.Upper(), U1.Upper()), Min(U2.Upper(), errU.Upper())))
                                        {
                                            int longer = uMaxSubs + GaussWork.Spare;
                                            var grown = new NCollection_Array1<Inertia>(1, longer);
                                            inertiaU.AsSpan().CopyTo(grown.AsSpan());
                                            (inertiaU, U1, U2, errU) = (grown, Longer(U1, longer), Longer(U2, longer), Longer(errU, longer));
                                            (work.InertiaU, work.U1, work.U2, work.ErrU) = (inertiaU, U1, U2, errU);
                                        }
                                    }

                                    if (summed)
                                    {
                                        uMaxSubs = Min(uMaxSubs, iUSubEnd + (lost > MostLost ? 1 : SplitsAcross));

                                        // As L's: not an earlier line's
                                        writtenU = 0;
                                    }

                                    MeasurementGauss.InitMass(0.0, 1, uMaxSubs, inertiaU);
                                    MeasurementGauss.Init(errU, 0.0, 1, uMaxSubs);
                                    errorU = 0.0;

                                    do
                                    { // while: U
                                        writtenU = Max(writtenU, ju + 1);
                                        if (++ju > iUSubEnd)
                                        {
                                            uRange[0] = IU = MaxOfWritten(errU, writtenU, upperU);
                                            uRange[1] = ju;

                                            U1.Value(ju) = (U1.Value(IU) + U2.Value(IU)) * 0.5;
                                            U2.Value(ju) = U2.Value(IU);
                                            U2.Value(IU) = U1.Value(ju);
                                        }
                                        else
                                        {
                                            uRange[0] = IU = ju;
                                        }

                                        if (ju == uMaxSubs || Math.Abs(U2.Value(ju) - U1.Value(ju)) < narrowU)
                                        {
                                            if (kUEnd == 1)
                                            {
                                                errU.Value(ju) = 0.0;
                                                inertiaU.ChangeValue(ju).Reset();
                                            }
                                            else
                                            {
                                                --ju;
                                                if (summed)
                                                {
                                                    // Lines no splitting brings within: the rest are not split
                                                    lost++;
                                                    break;
                                                }

                                                epsU = errorU;
                                                Eps = 10.0 * epsU * Math.Abs((u2 - u1) * dul);
                                                epsL = 0.9 * Eps;
                                                break;
                                            }
                                        }
                                        else
                                        {
                                            Point3D point;
                                            Vector3D normal;

                                            for (kU = 0; kU < kUEnd; ++kU)
                                            {
                                                local.Clear();
                                                int iUS = uRange[kU];
                                                // OCCT runs the second order on the first L order's pass only, and
                                                // never refines U, so the estimate misses U's error (OCCT #1675, decision 1784)
                                                int length = iGLEnd;

                                                double um = 0.5 * (U2.Value(iUS) + U1.Value(iUS));
                                                double ur = 0.5 * (U2.Value(iUS) - U1.Value(iUS));

                                                for (int iGU = 0; iGU < length; ++iGU)
                                                {
                                                    for (int iU = 1; iU <= nbUGaussP[iGU]; ++iU)
                                                    {
                                                        double w = uGaussW[iGU].Value(iU);
                                                        double u = um + ur * uGaussP[iGU].Value(iU);

                                                        surface.Normal(u, v, out point, out normal);

                                                        if (_type == BRepGProp_GaussType.Vinert)
                                                        {
                                                            ComputeVInertiaOfElementaryPart(point,
                                                                                            normal,
                                                                                            location,
                                                                                            w,
                                                                                            coeff,
                                                                                            isByPoint,
                                                                                            ref local[iGU]);
                                                        }
                                                        else
                                                        {
                                                            if (iGU > 0)
                                                            {
                                                                local[iGU].Mass += (w * normal.Magnitude);
                                                            }
                                                            else
                                                            {
                                                                ComputeSInertiaOfElementaryPart(point,
                                                                                                normal,
                                                                                                location,
                                                                                                w,
                                                                                                ref local[iGU]);
                                                            }
                                                        }
                                                    }
                                                }

                                                ref Inertia ui = ref inertiaU.ChangeValue(iUS);

                                                ui.Mass = MultCore(local[0].Mass, ur);

                                                if (_type == BRepGProp_GaussType.Vinert)
                                                {
                                                    ui.Ixx = MultCore(local[0].Ixx, ur);
                                                    ui.Iyy = MultCore(local[0].Iyy, ur);
                                                    ui.Izz = MultCore(local[0].Izz, ur);
                                                }

                                                if (iGLEnd == 2)
                                                {
                                                    errU.Value(iUS) = MultCore(Math.Abs(local[1].Mass - local[0].Mass), ur);
                                                }

                                                if (iGL > 0)
                                                {
                                                    continue;
                                                }

                                                double dMass = Math.Abs(local[1].Mass - local[0].Mass);

                                                if (_type == BRepGProp_GaussType.Vinert)
                                                {
                                                    local[1].Ixx = Math.Abs(local[1].Ixx - local[0].Ixx);
                                                    local[1].Iyy = Math.Abs(local[1].Iyy - local[0].Iyy);
                                                    local[1].Izz = Math.Abs(local[1].Izz - local[0].Izz);

                                                    ui.Ix = MultCore(local[0].Ix, ur);
                                                    ui.Iy = MultCore(local[0].Iy, ur);
                                                    ui.Iz = MultCore(local[0].Iz, ur);

                                                    ui.Ixy = MultCore(local[0].Ixy, ur);
                                                    ui.Ixz = MultCore(local[0].Ixz, ur);
                                                    ui.Iyz = MultCore(local[0].Iyz, ur);

                                                    errU.Value(iUS) = MultCore(dMass, ur);
                                                }
                                                else
                                                {
                                                    ui.Ix = MultCore(local[0].Ix, ur);
                                                    ui.Iy = MultCore(local[0].Iy, ur);
                                                    ui.Iz = MultCore(local[0].Iz, ur);
                                                    ui.Ixx = MultCore(local[0].Ixx, ur);
                                                    ui.Iyy = MultCore(local[0].Iyy, ur);
                                                    ui.Izz = MultCore(local[0].Izz, ur);
                                                    ui.Ixy = MultCore(local[0].Ixy, ur);
                                                    ui.Ixz = MultCore(local[0].Ixz, ur);
                                                    ui.Iyz = MultCore(local[0].Iyz, ur);

                                                    errU.Value(iUS) = MultCore(dMass, ur);
                                                }
                                            }
                                        }

                                        if (ju >= iUSubEnd)
                                        {
                                            kUEnd = 2;
                                            errorU = errU.Value(MaxOfWritten(errU, writtenU, upperU));
                                            if (iGLEnd == 2)
                                            {
                                                // U's tolerance from the requested one and the strip's value, as L's
                                                double strip = 0.0;
                                                for (i = 1; i <= ju; ++i)
                                                {
                                                    strip += inertiaU.Value(i).Mass;
                                                }

                                                epsU = 0.9 * Math.Abs(strip * epsilon);
                                                if (summed)
                                                {
                                                    largestLine = Max(largestLine, Math.Abs(strip));
                                                    epsU = 0.1 * largestLine * epsilon;
                                                    errorU = 0.0;
                                                    for (i = 1; i <= ju; ++i)
                                                    {
                                                        errorU += errU.Value(i);
                                                    }
                                                }
                                            }
                                        }
                                    } while ((errorU - epsU > 0.0 && epsU != 0.0) || kUEnd == 1);

                                    for (i = 1; i <= ju; ++i)
                                    {
                                        Inertia iu = inertiaU.Value(i);

                                        cDim[iGL] = AddCore(cDim[iGL], MultCore(iu.Mass, dul));
                                        cIxx[iGL] = AddCore(cIxx[iGL], MultCore(iu.Ixx, dul));
                                        cIyy[iGL] = AddCore(cIyy[iGL], MultCore(iu.Iyy, dul));
                                        cIzz[iGL] = AddCore(cIzz[iGL], MultCore(iu.Izz, dul));
                                    }

                                    if (iGL > 0)
                                    {
                                        continue;
                                    }

                                    errUL!.Value(iLS) = errorU * Math.Abs((u2 - u1) * dul);
                                    if (summed)
                                    {
                                        for (i = 1; i <= ju; ++i)
                                        {
                                            withinLines += errU.Value(i) * Math.Abs(dul);
                                        }
                                    }

                                    for (i = 1; i <= ju; ++i)
                                    {
                                        Inertia iu = inertiaU.Value(i);

                                        cIx = AddCore(cIx, MultCore(iu.Ix, dul));
                                        cIy = AddCore(cIy, MultCore(iu.Iy, dul));
                                        cIz = AddCore(cIz, MultCore(iu.Iz, dul));

                                        cIxy = AddCore(cIxy, MultCore(iu.Ixy, dul));
                                        cIxz = AddCore(cIxz, MultCore(iu.Ixz, dul));
                                        cIyz = AddCore(cIyz, MultCore(iu.Iyz, dul));
                                    }
                                } // for: iL
                            } // for: iGL

                            ref Inertia li = ref inertiaL.ChangeValue(iLS);

                            li.Mass = MultCore(cDim[0], lr);
                            li.Ixx = MultCore(cIxx[0], lr);
                            li.Iyy = MultCore(cIyy[0], lr);
                            li.Izz = MultCore(cIzz[0], lr);

                            if (iGLEnd == 2)
                            {
                                double subDim = Math.Abs(cDim[1] - cDim[0]);
                                if (summed)
                                {
                                    errUL!.Value(iLS) = withinLines * lr;
                                }

                                if (_type == BRepGProp_GaussType.Vinert)
                                {
                                    errorU = errUL!.Value(iLS);

                                    cIxx[1] = Math.Abs(cIxx[1] - cIxx[0]);
                                    cIyy[1] = Math.Abs(cIyy[1] - cIyy[0]);
                                    cIzz[1] = Math.Abs(cIzz[1] - cIzz[0]);

                                    errL.Value(iLS) = summed ? MultCore(subDim, lr) : AddCore(MultCore(subDim, lr), errorU);
                                }
                                else
                                {
                                    errL.Value(iLS) = summed ? MultCore(subDim, lr) : AddCore(MultCore(subDim, lr), errUL!.Value(iLS));
                                }
                            }

                            li.Ix = MultCore(cIx, lr);
                            li.Iy = MultCore(cIy, lr);
                            li.Iz = MultCore(cIz, lr);

                            li.Ixy = MultCore(cIxy, lr);
                            li.Ixz = MultCore(cIxz, lr);
                            li.Iyz = MultCore(cIyz, lr);
                        } // for: (kL)iLS
                    }

                    // Calculate/correct epsilon of computation by current value of dim
                    // That is need for not spend time for
                    if (jl == iLSubEnd)
                    {
                        kLEnd = 2;

                        double dDim = 0.0;
                        for (i = 1; i <= jl; ++i)
                        {
                            dDim += inertiaL.Value(i).Mass;
                        }

                        dDim = Math.Abs(dDim * epsilon);

                        if (dDim > Eps)
                        {
                            Eps = dDim;
                            epsL = share * Eps;
                        }
                    }

                    if (kLEnd == 2)
                    {
                        errorL = errL.Value(MaxOfWritten(errL, writtenL, upperL));
                        if (summed)
                        {
                            errorL = 0.0;
                            for (i = 1; i <= jl; ++i)
                            {
                                errorL += errL.Value(i);
                            }
                        }
                    }

                    // Kerf (decision 3091): before an arc is first split, it is held to no less than the face's own
                    // size at the precision asked. OCCT holds each arc to the largest arc met so far, from nought, so an
                    // arc met first whose part is near nought (a pcurve along an isoline, its v' noise) was split to the
                    // limit for a part of 1e-10. Worked out only here, where an arc would be split: a face none of whose
                    // arcs is split is integrated as before, to the bit
                    if (jl == iLSubEnd && !seeded && isVerifyComputation && !isNaturalRestriction && errorL - epsL > 0.0)
                    {
                        seeded = true;
                        double fixedFigure = Math.Abs(FixedFigure(surface, domain, location, coeff, isByPoint));
                        double seed = fixedFigure * epsilon;
                        if (seed > Eps)
                        {
                            raisedBy = fixedFigure;
                            Eps = seed;
                            epsL = share * Eps;
                        }
                    }
                } while ((errorL - epsL > 0.0 && isVerifyComputation && lost <= MostLost) || kLEnd == 1);

                missed |= lost > MostLost;

                for (i = 1; i <= jl; i++)
                {
                    AddAndRestoreInertia(inertiaL.Value(i), ref inertia);
                }

                if (s_counting)
                {
                    s_arcIntervals += jl;
                }

                errorSum += errorL;
                if (summed)
                {
                    // Splitting the boundary doesn't lessen the lines' own
                    for (i = 1; i <= jl; ++i)
                    {
                        errorSum += errUL!.Value(i);
                    }
                }

                errorLMax = summed ? errorSum : Max(errorLMax, errorL);
            }

            if (isNaturalRestriction)
            {
                break;
            }

            if (missed)
            {
                break;
            }

            domain.Next();
        }

        if (summed && !missed)
        {
            errorSum += Joined(surface, uSpans, nbUGaussP[0], location, coeff, isByPoint, ref inertia);
            errorLMax = errorSum;
            missed = !(errorSum <= Eps);
        }

        if (summed && !missed && s_counting)
        {
            s_across++;
        }

        if (missed)
        {
            // Across, the precision isn't met: along, as before
            surface.Across = false;
            domain.Init();
            return ComputeWith(work, surface, domain, location, eps, coeff, isByPoint, seedable: true, mayCross: false, ref outMass, ref outGravityCenter, ref outInertia);
        }

        if (_type == BRepGProp_GaussType.Vinert)
        {
            global::Kerf.Engine.Measurement.MeasurementGauss.Convert(inertia, coeff, isByPoint, ref outGravityCenter, ref outInertia, ref outMass);
        }
        else
        {
            global::Kerf.Engine.Measurement.MeasurementGauss.Convert(inertia, ref outGravityCenter, ref outInertia, ref outMass);
        }

        // Kerf (decision 3091, review 1, R1-1): the seed is kept only where the face's figure bears out the fixed figure it
        // came from. Fixed points can be orders of magnitude out (a face whose weight passes through nought: 32,600 times),
        // and a target raised by such a figure stops the arcs far short; where the fixed figure is more than twice the
        // figure found, the face is integrated again unseeded, OCCT's integration as before, to the bit
        if (raisedBy > 0.0)
        {
            if (!(raisedBy <= 2.0 * Math.Abs(outMass)))
            {
                if (s_counting)
                {
                    s_unseeded++;
                }

                domain.Init();
                return ComputeWith(work, surface, domain, location, eps, coeff, isByPoint, seedable: false, mayCross, ref outMass, ref outGravityCenter, ref outInertia);
            }

            if (s_counting)
            {
                s_seeds++;
            }
        }

        if (iGLEnd == 2)
        {
            if (outMass != 0.0)
            {
                Eps = errorLMax / Math.Abs(outMass);
            }
            else
            {
                Eps = 0.0;
            }
        }
        else
        {
            Eps = epsilon;
        }

        return Eps;
    }

    /// <summary>
    /// Kerf (decision 3091): the face's figure (an area, or a volume about the point or plane) by OCCT's fixed Gauss points,
    /// for its size, worked out over a domain of its own; the arc being integrated is loaded again afterwards. Nought where
    /// an edge has no pcurve, which seeds nothing.
    /// </summary>
    private double FixedFigure(FaceIntegrand surface, Domain domain, in Point3D location, ReadOnlySpan<double> coeff, bool isByPoint)
    {
        Domain whole = domain.Restarted(surface.GetFace());
        double mass = 0.0;
        Point3D centre = default;
        Matrix3x3 inertia = default;
        if (_type == BRepGProp_GaussType.Vinert)
        {
            Compute(surface, whole, location, coeff, isByPoint, ref mass, ref centre, ref inertia);
        }
        else
        {
            Compute(surface, whole, location, ref mass, ref centre, ref inertia);
        }

        surface.Load(domain.Value());
        return double.IsFinite(mass) ? mass : 0.0;
    }

    /// <summary>The global properties of the bounded face, by adaptive Gauss integration (see the general form).</summary>
    /// <exception cref="ProgramErrorException">The integrator isn't of type Sinert.</exception>
    public double Compute(FaceIntegrand surface,
                          Domain domain,
                          in Point3D location,
                          double eps,
                          ref double outMass,
                          ref Point3D outGravityCenter,
                          ref Matrix3x3 outInertia)
    {
        Standard_ASSERT_RAISE(_type == BRepGProp_GaussType.Sinert, "BRepGProp_Gauss: Incorrect type");

        return Compute(surface,
                       domain,
                       location,
                       eps,
                       ReadOnlySpan<double>.Empty,
                       true,
                       ref outMass,
                       ref outGravityCenter,
                       ref outInertia);
    }

    /// <summary>
    /// The global properties of the bounded face, by non-adaptive Gauss integration with numbers of points chosen by
    /// the types of the surface and the curves. Returns without writing the outputs if an edge has no pcurve.
    /// </summary>
    /// <exception cref="ProgramErrorException">The integrator isn't of type Sinert.</exception>
    public void Compute(FaceIntegrand surface,
                        Domain domain,
                        in Point3D location,
                        ref double outMass,
                        ref Point3D outGravityCenter,
                        ref Matrix3x3 outInertia)
    {
        Standard_ASSERT_RAISE(_type == BRepGProp_GaussType.Sinert, "BRepGProp_Gauss: Incorrect type");

        double u1, u2, v1, v2;
        surface.Bounds(out u1, out u2, out v1, out v2);
        CheckBounds(u1, u2, v1, v2);

        int NbUGaussgp_Pnts = Min(surface.UIntegrationOrder(), NumericTables.GaussPointsMax());

        int NbVGaussgp_Pnts = Min(surface.VIntegrationOrder(), NumericTables.GaussPointsMax());

        int NbGaussgp_Pnts = Max(NbUGaussgp_Pnts, NbVGaussgp_Pnts);

        // Number of Gauss points for the integration on the face
        var gaussSPV = new math_Vector(1, NbGaussgp_Pnts);
        var gaussSWV = new math_Vector(1, NbGaussgp_Pnts);
        NumericTables.GaussPoints(NbGaussgp_Pnts, gaussSPV);
        NumericTables.GaussWeights(NbGaussgp_Pnts, gaussSWV);

        Inertia inertia = new();
        for (; domain.More(); domain.Next())
        {
            if (!surface.Load(domain.Value()))
            {
                return;
            }

            int NbCGaussgp_Pnts = Min(surface.IntegrationOrder(), NumericTables.GaussPointsMax());

            NbCGaussgp_Pnts = Max(NbCGaussgp_Pnts, NbGaussgp_Pnts);

            var gaussCP = new math_Vector(1, NbCGaussgp_Pnts);
            var gaussCW = new math_Vector(1, NbCGaussgp_Pnts);
            NumericTables.GaussPoints(NbCGaussgp_Pnts, gaussCP);
            NumericTables.GaussWeights(NbCGaussgp_Pnts, gaussCW);

            double l1 = surface.FirstParameter();
            double l2 = surface.LastParameter();
            double lm = 0.5 * (l2 + l1);
            double lr = 0.5 * (l2 - l1);

            Inertia cInertia = new();
            for (int i = 1; i <= NbCGaussgp_Pnts; ++i)
            {
                double l = lm + lr * gaussCP[i];

                surface.D12d(l, out Point2D puv, out Vector2D vuv);

                double v = puv.Y;
                u2 = puv.X;

                double dul = vuv.Y * gaussCW[i];
                double um = 0.5 * (u2 + u1);
                double ur = 0.5 * (u2 - u1);

                Inertia localInertia = new();
                for (int j = 1; j <= NbGaussgp_Pnts; ++j)
                {
                    double u = AddCore(um, MultCore(ur, gaussSPV[j]));

                    double weight = dul * gaussSWV[j];

                    surface.Normal(u, v, out Point3D point, out Vector3D normal);

                    ComputeSInertiaOfElementaryPart(point, normal, location, weight, ref localInertia);
                }

                MultAndRestoreInertia(ur, ref localInertia);
                AddAndRestoreInertia(localInertia, ref cInertia);
            }

            MultAndRestoreInertia(lr, ref cInertia);
            AddAndRestoreInertia(cInertia, ref inertia);
        }

        global::Kerf.Engine.Measurement.MeasurementGauss.Convert(inertia, ref outGravityCenter, ref outInertia, ref outMass);
    }

    /// <summary>
    /// The global properties of the region between the bounded face and a point or a plane (see the adaptive form for
    /// the coefficients), by non-adaptive Gauss integration. Returns without writing the outputs if an edge has no
    /// pcurve.
    /// </summary>
    /// <exception cref="ProgramErrorException">The integrator isn't of type Vinert.</exception>
    public void Compute(FaceIntegrand surface,
                        Domain domain,
                        in Point3D location,
                        ReadOnlySpan<double> coeff,
                        bool isByPoint,
                        ref double outMass,
                        ref Point3D outGravityCenter,
                        ref Matrix3x3 outInertia)
    {
        Standard_ASSERT_RAISE(_type == BRepGProp_GaussType.Vinert, "BRepGProp_Gauss: Incorrect type");

        double u1, v1, u2, v2;
        surface.Bounds(out u1, out u2, out v1, out v2);
        CheckBounds(u1, u2, v1, v2);

        double _u2 = u2; // OCC104

        Inertia inertia = new();
        for (; domain.More(); domain.Next())
        {
            if (!surface.Load(domain.Value()))
            {
                return;
            }

            int vNbCGaussgp_Pnts = surface.VIntegrationOrder();

            int nbGaussgp_Pnts = Min(Max(surface.IntegrationOrder(), vNbCGaussgp_Pnts), NumericTables.GaussPointsMax());

            var gaussP = new math_Vector(1, nbGaussgp_Pnts);
            var gaussW = new math_Vector(1, nbGaussgp_Pnts);
            NumericTables.GaussPoints(nbGaussgp_Pnts, gaussP);
            NumericTables.GaussWeights(nbGaussgp_Pnts, gaussW);

            double l1 = surface.FirstParameter();
            double l2 = surface.LastParameter();
            double lm = 0.5 * (l2 + l1);
            double lr = 0.5 * (l2 - l1);

            Inertia cInertia = new();
            for (int i = 1; i <= nbGaussgp_Pnts; ++i)
            {
                double l = lm + lr * gaussP[i];

                surface.D12d(l, out Point2D puv, out Vector2D vuv);

                u2 = puv.X;
                u2 = Min(Max(u1, u2), _u2); // OCC104
                double v = Min(Max(puv.Y, v1), v2);

                double dul = vuv.Y * gaussW[i];
                double um = 0.5 * (u2 + u1);
                double ur = 0.5 * (u2 - u1);

                Inertia localInertia = new();
                for (int j = 1; j <= nbGaussgp_Pnts; ++j)
                {
                    double u = um + ur * gaussP[j];
                    double weight = dul * gaussW[j];

                    surface.Normal(u, v, out Point3D point, out Vector3D normal);

                    ComputeVInertiaOfElementaryPart(point,
                                                    normal,
                                                    location,
                                                    weight,
                                                    coeff,
                                                    isByPoint,
                                                    ref localInertia);
                }

                MultAndRestoreInertia(ur, ref localInertia);
                AddAndRestoreInertia(localInertia, ref cInertia);
            }

            MultAndRestoreInertia(lr, ref cInertia);
            AddAndRestoreInertia(cInertia, ref inertia);
        }

        global::Kerf.Engine.Measurement.MeasurementGauss.Convert(inertia, coeff, isByPoint, ref outGravityCenter, ref outInertia, ref outMass);
    }

    /// <summary>
    /// The global properties of the region between the face, unbounded (its natural restriction), and a point or a
    /// plane, or of the face itself, by non-adaptive Gauss integration.
    /// </summary>
    public void Compute(FaceIntegrand surface,
                        in Point3D location,
                        ReadOnlySpan<double> coeff,
                        bool isByPoint,
                        ref double outMass,
                        ref Point3D outGravityCenter,
                        ref Matrix3x3 outInertia)
    {
        double lowerU, upperU, lowerV, upperV;
        surface.Bounds(out lowerU, out upperU, out lowerV, out upperV);
        CheckBounds(lowerU, upperU, lowerV, upperV);

        int uOrder = Min(surface.UIntegrationOrder(), NumericTables.GaussPointsMax());
        int vOrder = Min(surface.VIntegrationOrder(), NumericTables.GaussPointsMax());

        // Gauss points and weights
        var gaussPU = new math_Vector(1, uOrder);
        var gaussWU = new math_Vector(1, uOrder);
        var gaussPV = new math_Vector(1, vOrder);
        var gaussWV = new math_Vector(1, vOrder);

        NumericTables.GaussPoints(uOrder, gaussPU);
        NumericTables.GaussWeights(uOrder, gaussWU);
        NumericTables.GaussPoints(vOrder, gaussPV);
        NumericTables.GaussWeights(vOrder, gaussWV);

        double um = 0.5 * AddCore(upperU, lowerU);
        double vm = 0.5 * AddCore(upperV, lowerV);
        double ur = 0.5 * AddCore(upperU, -lowerU);
        double vr = 0.5 * AddCore(upperV, -lowerV);

        Point3D point;
        Vector3D normal;

        Inertia inertia = new();
        for (int j = 1; j <= vOrder; ++j)
        {
            Inertia inertiaOfElementaryPart = new();
            double v = AddCore(vm, MultCore(vr, gaussPV[j]));

            for (int i = 1; i <= uOrder; ++i)
            {
                double weight = gaussWU[i];
                double u = AddCore(um, MultCore(ur, gaussPU[i]));
                surface.Normal(u, v, out point, out normal);

                if (_type == BRepGProp_GaussType.Vinert)
                {
                    ComputeVInertiaOfElementaryPart(point,
                                                    normal,
                                                    location,
                                                    weight,
                                                    coeff,
                                                    isByPoint,
                                                    ref inertiaOfElementaryPart);
                }
                else // Sinert
                {
                    ComputeSInertiaOfElementaryPart(point, normal, location, weight, ref inertiaOfElementaryPart);
                }
            }

            MultAndRestoreInertia(gaussWV[j], ref inertiaOfElementaryPart);
            AddAndRestoreInertia(inertiaOfElementaryPart, ref inertia);
        }

        vr = MultCore(vr, ur);
        inertia.Ixx = MultCore(vr, inertia.Ixx);
        inertia.Iyy = MultCore(vr, inertia.Iyy);
        inertia.Izz = MultCore(vr, inertia.Izz);
        inertia.Ixy = MultCore(vr, inertia.Ixy);
        inertia.Ixz = MultCore(vr, inertia.Ixz);
        inertia.Iyz = MultCore(vr, inertia.Iyz);

        if (_type == BRepGProp_GaussType.Vinert)
        {
            global::Kerf.Engine.Measurement.MeasurementGauss.Convert(inertia, coeff, isByPoint, ref outGravityCenter, ref outInertia, ref outMass);
        }
        else // Sinert
        {
            global::Kerf.Engine.Measurement.MeasurementGauss.Convert(inertia, ref outGravityCenter, ref outInertia, ref outMass);
        }

        outMass *= vr;
    }

    /// <summary>The global properties of the face, unbounded (its natural restriction), by non-adaptive Gauss integration.</summary>
    /// <exception cref="ProgramErrorException">The integrator isn't of type Sinert.</exception>
    public void Compute(FaceIntegrand surface,
                        in Point3D location,
                        ref double outMass,
                        ref Point3D outGravityCenter,
                        ref Matrix3x3 outInertia)
    {
        Standard_ASSERT_RAISE(_type == BRepGProp_GaussType.Sinert, "BRepGProp_Gauss: Incorrect type");

        Compute(surface, location, ReadOnlySpan<double>.Empty, true, ref outMass, ref outGravityCenter, ref outInertia);
    }

    // Standard_ASSERT_RAISE: always checked in the port (rules, section 5)
    private static void Standard_ASSERT_RAISE(bool condition, string message)
    {
        if (!condition)
        {
            throw new ProgramErrorException(message);
        }
    }
}
