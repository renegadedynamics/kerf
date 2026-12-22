// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Numerics;
using Kerf.Geometry;

namespace Kerf.Engine.Approximation;

// Decision 98301: offset curves' and surfaces' Taylor models
internal static partial class CurveOnSurfaceProof
{
    /// <summary>
    /// The unit normal as a model: N·(N·N)^(−1/2), the inverse square root a series about the middle of N·N's constant
    /// with its tail bounded (<see cref="TaylorSpace.TryInverseSqrt"/>), refused where N·N may come near 0 or strays
    /// too far over the piece (the piece is then halved; near a normal of no length never proved).
    /// </summary>
    internal static class OffsetModels
    {
        public static Taylor[]? Unit(TaylorSpace space, Taylor[] normal)
        {
            Taylor squared = space.Multiply(normal[0], normal[0]);
            for (int k = 1; k < normal.Length; k++)
            {
                squared = space.Add(squared, space.Multiply(normal[k], normal[k]));
            }

            if (!space.TryInverseSqrt(squared, out Taylor inverse))
            {
                return null;
            }

            var unit = new Taylor[normal.Length];
            for (int k = 0; k < normal.Length; k++)
            {
                unit[k] = space.Multiply(normal[k], inverse);
            }

            return unit;
        }

        // OffsetSurfaceUtils.ComputeNormal takes the normal as singular where |Ũ × Ṽ|² ≤ (1e-9)², Ũ and Ṽ the partial
        // derivatives scaled to length at most 1, and evaluates the offset otherwise there (higher derivatives, the
        // osculating surface): true only where that is proved not so over the piece, with a margin of 2
        public static bool ClearOfSingular(TaylorSpace space, Taylor[] s, Taylor[] normal)
        {
            Enclosure nn = Dot(space, normal, 0, normal, 0), uu = Dot(space, s, 3, s, 3), vv = Dot(space, s, 6, s, 6);
            if (!double.IsFinite(nn.Low) || !double.IsFinite(uu.High) || !double.IsFinite(vv.High))
            {
                return false;
            }

            Enclosure scaled = Enclosure.Of(Math.Max(nn.Low, 0)) / (Enclosure.Of(Math.Max(1, uu.High)) * Enclosure.Of(Math.Max(1, vv.High)));
            double tolerance = OffsetSurfaceUtils.THE_D1_MAGNITUDE_TOL;
            return scaled.Low > 2 * tolerance * tolerance;
        }

        private static Enclosure Dot(TaylorSpace space, Taylor[] a, int ia, Taylor[] b, int ib)
        {
            Taylor sum = space.Multiply(a[ia], b[ib]);
            for (int k = 1; k < 3; k++)
            {
                sum = space.Add(sum, space.Multiply(a[ia + k], b[ib + k]));
            }

            return space.Range(sum);
        }
    }

    /// <summary>
    /// An offset curve: in 3D C + d·(C' × V)/|C' × V| (OffsetCurveUtils3D), V the offset's direction as stored; in 2D
    /// C + d·(C'_y, −C'_x)/|C'| (OffsetCurveUtils2D). The basis's derivative is modelled with its point (lines, conics,
    /// B-splines rational or not, periodic or not; not an offset's).
    /// </summary>
    private sealed class OffsetCurveModel : CurveModel
    {
        private readonly CurveModel _basis;
        private readonly Enclosure[]? _direction;   // V in 3D; null in 2D
        private readonly double _offset;
        private readonly List<Taylor[]> _derivatives = new(2);

        private OffsetCurveModel(CurveModel basis, Enclosure[]? direction, double offset)
        {
            _basis = basis;
            _direction = direction;
            _offset = offset;
        }

        public static OffsetCurveModel? Of(OffsetCurve3D curve, double[] origin)
        {
            CurveModel? basis = Of(curve.BasisCurve, origin);
            Direction3D v = curve.Direction;
            return basis is null || !basis.HasDerivative || !double.IsFinite(curve.Offset)
                ? null
                : new OffsetCurveModel(basis, [Enclosure.Of(v.X), Enclosure.Of(v.Y), Enclosure.Of(v.Z)], curve.Offset);
        }

        public static OffsetCurveModel? Of(OffsetCurve2D curve)
        {
            CurveModel? basis = Of(curve.BasisCurve);
            return basis is null || !basis.HasDerivative || !double.IsFinite(curve.Offset) ? null : new OffsetCurveModel(basis, null, curve.Offset);
        }

        public override int Dimension => _basis.Dimension;

        public override void AddBreaks(List<double> breaks, double first, double last) => _basis.AddBreaks(breaks, first, last);

        public override bool Model(TaylorSpace space, double middle, double a, double b, List<Taylor[]> results)
        {
            _derivatives.Clear();
            return _basis.ModelWithDerivative(space, middle, a, b, _derivatives) && Offset(space, results);
        }

        public override Outcome Compose(TaylorSpace space, in Taylor t, List<Taylor[]> results)
        {
            _derivatives.Clear();
            Outcome outcome = _basis.ComposeWithDerivative(space, t, _derivatives);
            if (outcome != Outcome.Ok)
            {
                return outcome;
            }

            return Offset(space, results) ? Outcome.Ok : Outcome.Split;
        }

        // An offset of an offset needs the basis's second derivative: not modelled
        public override Outcome ComposeWithDerivative(TaylorSpace space, in Taylor t, List<Taylor[]> results) => Outcome.Fail;

        public override bool HasDerivative => false;

        public override bool ModelWithDerivative(TaylorSpace space, double middle, double a, double b, List<Taylor[]> results) => false;

        private bool Offset(TaylorSpace space, List<Taylor[]> results)
        {
            int n = _basis.Dimension;
            foreach (Taylor[] c in _derivatives)
            {
                Taylor[] normal;
                if (_direction is { } v)
                {
                    // C' × V
                    normal =
                    [
                        space.Subtract(space.Scale(c[4], v[2]), space.Scale(c[5], v[1])),
                        space.Subtract(space.Scale(c[5], v[0]), space.Scale(c[3], v[2])),
                        space.Subtract(space.Scale(c[3], v[1]), space.Scale(c[4], v[0])),
                    ];
                }
                else
                {
                    // OCCT refuses where |C'|² ≤ gp's resolution
                    Enclosure tangent = space.Range(space.Add(space.Multiply(c[2], c[2]), space.Multiply(c[3], c[3])));
                    if (!(tangent.Low > global::Kerf.Engine.Geometry.Constants.Resolution()))
                    {
                        return false;
                    }

                    normal = [c[3], space.Scale(c[2], Enclosure.Of(-1))];
                }

                Taylor[]? unit = OffsetModels.Unit(space, normal);
                if (unit is null)
                {
                    return false;
                }

                var point = new Taylor[n];
                for (int k = 0; k < n; k++)
                {
                    point[k] = space.Add(c[k], space.Scale(unit[k], Enclosure.Of(_offset)));
                }

                results.Add(point);
            }

            return true;
        }
    }
}
