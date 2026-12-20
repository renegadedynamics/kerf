// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Evaluation;
using Kerf.Engine.Numerics;
using Kerf.Geometry;

namespace Kerf.Engine.Approximation;

// Decision 98301: the surfaces' Taylor models
internal static partial class CurveOnSurfaceProof
{
    /// <summary>
    /// A surface's point S(u, v) as models, u and v models; possibly several (the patches the range meets, at each point
    /// the surface is one of them).
    /// </summary>
    internal abstract class SurfaceModel
    {
        public static SurfaceModel? Of(Surface surface, double[] origin)
        {
            Surface? resolved = Resolved(surface);
            if (resolved is null)
            {
                return null;
            }

            surface = resolved;
            switch (surface)
            {
                case PlaneSurface plane:
                    return new ElementaryModel(ElementaryKind.Plane, plane.CoordinateSystem, 0, 0, 0, origin);
                case CylindricalSurface cylinder:
                    return new ElementaryModel(ElementaryKind.Cylinder, cylinder.CoordinateSystem, cylinder.Radius, 0, 0, origin);
                case ConicalSurface cone:
                    return new ElementaryModel(ElementaryKind.Cone, cone.CoordinateSystem, cone.ReferenceRadius, 0, cone.SemiAngle.Radians, origin);
                case SphericalSurface sphere:
                    return new ElementaryModel(ElementaryKind.Sphere, sphere.CoordinateSystem, sphere.Radius, 0, 0, origin);
                case ToroidalSurface torus:
                    return new ElementaryModel(ElementaryKind.Torus, torus.CoordinateSystem, torus.MajorRadius, torus.MinorRadius, 0, origin);
                case BSplineSurface spline:
                    return SplineSurfaceModel.Of(spline.UDegree, spline.VDegree, [.. spline.UKnotSequence], [.. spline.VKnotSequence],
                                                 spline.IsUPeriodic, spline.IsVPeriodic, spline.InternalPoles(),
                                                 spline.IsURational || spline.IsVRational ? spline.InternalWeightsArray() : null, origin);
                case BezierSurface bezier:
                    return SplineSurfaceModel.Of(bezier.UDegree, bezier.VDegree, CurveModel.BezierKnots(bezier.UDegree),
                                                 CurveModel.BezierKnots(bezier.VDegree), false, false, bezier.InternalPoles(),
                                                 bezier.IsURational || bezier.IsVRational ? bezier.InternalWeightsArray() : null, origin);
                case ExtrusionSurface extrusion:
                    {
                        CurveModel? basis = CurveModel.Of(extrusion.BasisCurve, origin);
                        Direction3D d = extrusion.Direction;
                        return basis is null ? null : new ExtrusionModel(basis, [Enclosure.Of(d.X), Enclosure.Of(d.Y), Enclosure.Of(d.Z)]);
                    }

                case RevolutionSurface revolution:
                    {
                        CurveModel? basis = CurveModel.Of(revolution.BasisCurve, origin);
                        Axis3D axis = revolution.Axis;
                        return basis is null
                            ? null
                            : RevolutionModel.Of(basis, [Less(axis.Origin.X, origin[0]), Less(axis.Origin.Y, origin[1]), Less(axis.Origin.Z, origin[2])],
                                                 axis.Direction);
                    }

                case OffsetSurface offset:
                    {
                        SurfaceModel? basis = Of(offset.BasisSurface, origin);
                        return basis is null || !basis.HasDerivatives || !double.IsFinite(offset.Offset) ? null : new OffsetSurfaceModel(basis, offset.Offset);
                    }

                default:
                    return null;
            }
        }

        // The surface that evaluates it: a trimmed surface's basis, and a surface with an evaluation representation that
        // stands for it wholly (OCCT's Full descriptor: an offset of an elementary surface evaluates as its equivalent
        // surface), that representation; null for any other representation (not modelled)
        private static Surface? Resolved(Surface surface)
        {
            for (int depth = 0; depth < 16; depth++)
            {
                RepSurfaceDesc.Base? representation = surface switch
                {
                    BSplineSurface spline => spline.EvalRepresentation(),
                    BezierSurface bezier => bezier.EvalRepresentation(),
                    ExtrusionSurface extrusion => extrusion.EvalRepresentation(),
                    RevolutionSurface revolution => revolution.EvalRepresentation(),
                    OffsetSurface offset => offset.EvalRepresentation(),
                    _ => null,
                };
                if (representation is not null)
                {
                    if (representation.GetKind() != RepSurfaceDesc.Base.Kind.Full || representation.Representation is null)
                    {
                        return null;
                    }

                    surface = representation.Representation;
                    continue;
                }

                if (surface is TrimmedSurface trimmed)
                {
                    surface = trimmed.BasisSurface;
                    continue;
                }

                return surface;
            }

            return null;
        }

        /// <summary>The point's models, each a new array of 3, one per patch the (u, v) range meets.</summary>
        public abstract Outcome Model(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points);

        /// <summary>
        /// The point's and its partial derivatives' models (an offset's basis), each a new array of 9 (S, ∂S/∂u,
        /// ∂S/∂v); <see cref="Outcome.Fail"/> where the kind has none modelled.
        /// </summary>
        public virtual Outcome ModelWithDerivatives(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points) => Outcome.Fail;

        /// <summary>Whether <see cref="ModelWithDerivatives"/> is modelled (an offset's basis must be).</summary>
        public virtual bool HasDerivatives => true;
    }

    // a × b, models by constant intervals
    private static Taylor[] Cross(TaylorSpace space, Enclosure[] a, Taylor[] b) =>
    [
        space.Subtract(space.Scale(b[2], a[1]), space.Scale(b[1], a[2])),
        space.Subtract(space.Scale(b[0], a[2]), space.Scale(b[2], a[0])),
        space.Subtract(space.Scale(b[1], a[0]), space.Scale(b[0], a[1])),
    ];

    // a × b, both models
    private static Taylor[] Cross(TaylorSpace space, Taylor[] a, int ia, Taylor[] b, int ib) =>
    [
        space.Subtract(space.Multiply(a[ia + 1], b[ib + 2]), space.Multiply(a[ia + 2], b[ib + 1])),
        space.Subtract(space.Multiply(a[ia + 2], b[ib]), space.Multiply(a[ia], b[ib + 2])),
        space.Subtract(space.Multiply(a[ia], b[ib + 1]), space.Multiply(a[ia + 1], b[ib])),
    ];

    private enum ElementaryKind
    {
        Plane,
        Cylinder,
        Cone,
        Sphere,
        Torus,
    }

    // ElSLib's formulas, on the stored frame and radii
    private sealed class ElementaryModel : SurfaceModel
    {
        private readonly ElementaryKind _kind;
        private readonly Enclosure[] _o, _x, _y, _z;
        private readonly Enclosure _r1, _r2, _sin, _cos;

        public ElementaryModel(ElementaryKind kind, in CoordinateSystem frame, double r1, double r2, double angle, double[] origin)
        {
            _kind = kind;
            _o = [Less(frame.Origin.X, origin[0]), Less(frame.Origin.Y, origin[1]), Less(frame.Origin.Z, origin[2])];
            _x = [Enclosure.Of(frame.XDirection.X), Enclosure.Of(frame.XDirection.Y), Enclosure.Of(frame.XDirection.Z)];
            _y = [Enclosure.Of(frame.YDirection.X), Enclosure.Of(frame.YDirection.Y), Enclosure.Of(frame.YDirection.Z)];
            _z = [Enclosure.Of(frame.ZDirection.X), Enclosure.Of(frame.ZDirection.Y), Enclosure.Of(frame.ZDirection.Z)];
            _r1 = Enclosure.Of(r1);
            _r2 = Enclosure.Of(r2);
            _sin = TaylorSpace.Library(Math.Sin(angle));
            _cos = TaylorSpace.Library(Math.Cos(angle));
            if (kind == ElementaryKind.Torus)
            {
                // ElSLib's TorusValue and TorusD1 (OCC620) set to 0 each coefficient of the frame's directions whose
                // value in doubles is at most eps = 10·(R + r)·ε: the evaluator's point and derivatives differ from the
                // formula's by at most eps along each of X, Y, Z, so every coordinate is widened by eps·(|X_k| + |Y_k| +
                // |Z_k|), eps taken upward (review of BPE2)
                double eps = ProofRounding.MulUp(ProofRounding.MulUp(10, ProofRounding.AddUp(Math.Abs(r1), Math.Abs(r2))), Standard.RealEpsilon());
                eps = ProofRounding.MulUp(eps, 1 + 1e-9);
                _zeroing = new double[3];
                for (int k = 0; k < 3; k++)
                {
                    double sum = ProofRounding.AddUp(ProofRounding.AddUp(_x[k].Magnitude, _y[k].Magnitude), _z[k].Magnitude);
                    _zeroing[k] = ProofRounding.MulUp(eps, sum);
                }
            }
        }

        // The widening of each coordinate for the evaluator's zeroing of tiny coefficients (a torus's), or null
        private readonly double[]? _zeroing;

        public override Outcome Model(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points) => Evaluate(space, u, v, points, false);

        public override Outcome ModelWithDerivatives(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points) => Evaluate(space, u, v, points, true);

        // S = O + a1·X + a2·Y + a3·Z; with the derivatives of a1, a2, a3 in u and in v where asked
        private Outcome Evaluate(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points, bool derivatives)
        {
            Taylor zero = space.Constant(0), one = space.Constant(1);
            Taylor a1, a2, a3, a1u = zero, a2u = zero, a3u = zero, a1v = zero, a2v = zero, a3v = zero;
            switch (_kind)
            {
                case ElementaryKind.Plane:
                    a1 = u;
                    a2 = v;
                    a3 = zero;
                    a1u = one;
                    a2v = one;
                    break;
                default:
                    {
                        if (!space.TryCosSin(u, out Taylor cosU, out Taylor sinU))
                        {
                            return Outcome.Fail;
                        }

                        Taylor radius, radiusV;
                        switch (_kind)
                        {
                            case ElementaryKind.Cylinder:
                                radius = space.Constant(_r1);
                                radiusV = zero;
                                a3 = v;
                                a3v = one;
                                break;
                            case ElementaryKind.Cone:
                                radius = space.Add(space.Scale(v, _sin), _r1);
                                radiusV = space.Constant(_sin);
                                a3 = space.Scale(v, _cos);
                                a3v = space.Constant(_cos);
                                break;
                            default:
                                {
                                    if (!space.TryCosSin(v, out Taylor cosV, out Taylor sinV))
                                    {
                                        return Outcome.Fail;
                                    }

                                    Enclosure r = _kind == ElementaryKind.Sphere ? _r1 : _r2;
                                    radius = _kind == ElementaryKind.Sphere ? space.Scale(cosV, _r1) : space.Add(space.Scale(cosV, _r2), _r1);
                                    radiusV = space.Scale(sinV, TaylorSpace.Negate(r));
                                    a3 = space.Scale(sinV, r);
                                    a3v = space.Scale(cosV, r);
                                    break;
                                }
                        }

                        a1 = space.Multiply(radius, cosU);
                        a2 = space.Multiply(radius, sinU);
                        if (derivatives)
                        {
                            a1u = space.Scale(a2, Enclosure.Of(-1));
                            a2u = a1;
                            a1v = space.Multiply(radiusV, cosU);
                            a2v = space.Multiply(radiusV, sinU);
                        }

                        break;
                    }
            }

            var point = new Taylor[derivatives ? 9 : 3];
            for (int k = 0; k < 3; k++)
            {
                point[k] = space.Add(Combine(space, a1, a2, a3, k), _o[k]);
                if (derivatives)
                {
                    point[3 + k] = Combine(space, a1u, a2u, a3u, k);
                    point[6 + k] = Combine(space, a1v, a2v, a3v, k);
                }

                if (_zeroing is not null)
                {
                    var widening = new Enclosure(-_zeroing[k], _zeroing[k]);
                    for (int c = k; c < point.Length; c += 3)
                    {
                        point[c] = new Taylor(point[c].Terms, point[c].Rest + widening);
                    }
                }
            }

            points.Add(point);
            return Outcome.Ok;
        }

        private Taylor Combine(TaylorSpace space, in Taylor a1, in Taylor a2, in Taylor a3, int k)
        {
            Taylor sum = space.Add(space.Scale(a1, _x[k]), space.Scale(a2, _y[k]));
            return _kind == ElementaryKind.Plane ? sum : space.Add(sum, space.Scale(a3, _z[k]));
        }
    }

    /// <summary>
    /// A B-spline or Bézier surface, periodic in either direction or not: the patch (or patches, at a knot line) the
    /// (u, v) range meets; a periodic direction's poles read cyclically and its knots moved by whole periods
    /// (<see cref="KnotVector"/>).
    /// </summary>
    private sealed class SplineSurfaceModel : SurfaceModel
    {
        private readonly KnotVector _u, _v;
        private readonly Enclosure[,,] _poles;   // [i, j, c]: the stored poles less the origin, and the weight (c = 3) where rational
        private readonly bool _rational;
        private readonly List<(int Span, int Period)> _uSpans = new(4), _vSpans = new(4);

        private SplineSurfaceModel(KnotVector u, KnotVector v, Enclosure[,,] poles, bool rational)
        {
            _u = u;
            _v = v;
            _poles = poles;
            _rational = rational;
        }

        public static SplineSurfaceModel? Of(int uDegree, int vDegree, double[] uKnots, double[] vKnots, bool uPeriodic, bool vPeriodic,
                                             NCollection_Array2<Point3D> poles, NCollection_Array2<double>? weights, double[] origin)
        {
            int nu = poles.ColLength(), nv = poles.RowLength();
            int cu = uKnots.Length - uDegree - 1, cv = vKnots.Length - vDegree - 1;
            if (uDegree < 1 || vDegree < 1 || nu == 0 || nv == 0 || cu < uDegree + 1 || cv < vDegree + 1
                || (uPeriodic ? cu < nu : cu != nu) || (vPeriodic ? cv < nv : cv != nv))
            {
                return null;
            }

            bool rational = weights is not null;
            var stored = new Enclosure[nu, nv, rational ? 4 : 3];
            for (int i = 0; i < nu; i++)
            {
                for (int j = 0; j < nv; j++)
                {
                    Point3D p = poles.Value(poles.LowerRow() + i, poles.LowerCol() + j);
                    stored[i, j, 0] = Less(p.X, origin[0]);
                    stored[i, j, 1] = Less(p.Y, origin[1]);
                    stored[i, j, 2] = Less(p.Z, origin[2]);
                    if (weights is not null)
                    {
                        stored[i, j, 3] = Enclosure.Of(weights.Value(weights.LowerRow() + i, weights.LowerCol() + j));
                    }
                }
            }

            return new SplineSurfaceModel(new KnotVector(uKnots, uDegree, cu, uPeriodic), new KnotVector(vKnots, vDegree, cv, vPeriodic),
                                          stored, rational);
        }

        public override Outcome Model(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points) => Evaluate(space, u, v, points, false);

        public override Outcome ModelWithDerivatives(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points) => Evaluate(space, u, v, points, true);

        private Outcome Evaluate(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points, bool derivatives)
        {
            Enclosure uRange = space.Range(u), vRange = space.Range(v);
            if (!double.IsFinite(uRange.Low) || !double.IsFinite(uRange.High) || !double.IsFinite(vRange.Low) || !double.IsFinite(vRange.High))
            {
                return Outcome.Fail;
            }

            _uSpans.Clear();
            _vSpans.Clear();
            if (!_u.Covering(uRange.Low, uRange.High, _uSpans) || !_v.Covering(vRange.Low, vRange.High, _vSpans))
            {
                return Outcome.Split;
            }

            foreach ((int iu, int mu) in _uSpans)
            {
                foreach ((int iv, int mv) in _vSpans)
                {
                    Taylor[]? point = Patch(space, u, v, iu, mu, iv, mv, derivatives);
                    if (point is null)
                    {
                        return Outcome.Split;
                    }

                    points.Add(point);
                }
            }

            return Outcome.Ok;
        }

        private Taylor[][]? Levels(TaylorSpace space, in Taylor x, KnotVector knots, int span, int period)
        {
            var levels = new Taylor[knots.Degree + 1][];
            for (int r = 1; r <= knots.Degree; r++)
            {
                Taylor[]? level = SplineSteps.Alphas(space, x, knots, span, r, period);
                if (level is null)
                {
                    return null;
                }

                levels[r] = level;
            }

            return levels;
        }

        // The patch's point, by de Boor in v along each row of poles (fixed u index), then in u; with the partial
        // derivatives where asked: ∂/∂u from the last u level (SplineModel), ∂/∂v from de Boor in u run on the rows'
        // v-derivatives; a rational patch's by the quotient rule
        // SurfaceBSplSLib's PrepareEval: a patch whose weights all lie within Epsilon(w) of its first pole's w is
        // evaluated as not rational (the poles alone, the weights ignored), so it is modelled so (review of BPE2)
        private bool LocallyRational(int iu, int iv)
        {
            if (!_rational)
            {
                return false;
            }

            int pu = _u.Degree, pv = _v.Degree;
            int nu = _poles.GetLength(0), nv = _poles.GetLength(1);
            double w = _poles[(iu - pu) % nu, (iv - pv) % nv, 3].Low;
            double eps = Standard.Epsilon(w);
            for (int a = 0; a <= pu; a++)
            {
                for (int b = 0; b <= pv; b++)
                {
                    double dw = _poles[(iu - pu + a) % nu, (iv - pv + b) % nv, 3].Low - w;
                    if (Math.Abs(dw) > eps)
                    {
                        return true;
                    }
                }
            }

            return false;
        }

        private Taylor[]? Patch(TaylorSpace space, in Taylor u, in Taylor v, int iu, int mu, int iv, int mv, bool derivatives)
        {
            bool rational = LocallyRational(iu, iv);
            int components = rational ? 4 : 3;
            int pu = _u.Degree, pv = _v.Degree;
            int nu = _poles.GetLength(0), nv = _poles.GetLength(1);
            Taylor[][]? vLevels = Levels(space, v, _v, iv, mv), uLevels = Levels(space, u, _u, iu, mu);
            if (vLevels is null || uLevels is null)
            {
                return null;
            }

            var rows = new Taylor[pu + 1][];
            var rowSlopes = derivatives ? new Taylor[pu + 1][] : null;
            for (int a = 0; a <= pu; a++)
            {
                int i = (iu - pu + a) % nu;
                var d = new Taylor[pv + 1][];
                for (int b = 0; b <= pv; b++)
                {
                    int j = (iv - pv + b) % nv;
                    d[b] = new Taylor[components];
                    Enclosure w = rational ? _poles[i, j, 3] : Enclosure.Of(1);
                    for (int c = 0; c < 3; c++)
                    {
                        d[b][c] = space.Constant(rational ? _poles[i, j, c] * w : _poles[i, j, c]);
                    }

                    if (rational)
                    {
                        d[b][3] = space.Constant(w);
                    }
                }

                rows[a] = Run(space, d, vLevels, _v, iv, components, derivatives, out Taylor[]? slope);
                if (derivatives)
                {
                    if (slope is null)
                    {
                        return null;
                    }

                    rowSlopes![a] = slope;
                }
            }

            Taylor[][]? slopeRows = rowSlopes is null ? null : [.. rowSlopes];
            Taylor[] h = Run(space, rows, uLevels, _u, iu, components, derivatives, out Taylor[]? hu);
            Taylor[]? hv = slopeRows is null ? null : Run(space, slopeRows, uLevels, _u, iu, components, false, out _);
            if (derivatives && (hu is null || hv is null))
            {
                return null;
            }

            var point = new Taylor[derivatives ? 9 : 3];
            if (!rational)
            {
                for (int c = 0; c < 3; c++)
                {
                    point[c] = h[c];
                    if (derivatives)
                    {
                        point[3 + c] = hu![c];
                        point[6 + c] = hv![c];
                    }
                }

                return point;
            }

            if (!space.TryReciprocal(h[3], out Taylor inverse))
            {
                return null;
            }

            for (int c = 0; c < 3; c++)
            {
                point[c] = space.Multiply(h[c], inverse);
                if (derivatives)
                {
                    point[3 + c] = space.Multiply(space.Subtract(hu![c], space.Multiply(point[c], hu[3])), inverse);
                    point[6 + c] = space.Multiply(space.Subtract(hv![c], space.Multiply(point[c], hv[3])), inverse);
                }
            }

            return point;
        }

        // De Boor's scheme over the levels, in place on d; with the span polynomial's derivative where asked,
        // degree·(d₁ − d₀)/(k_span+1 − k_span) from the last level but one
        private static Taylor[] Run(TaylorSpace space, Taylor[][] d, Taylor[][] levels, KnotVector knots, int span, int components,
                                    bool slope, out Taylor[]? derivative)
        {
            int degree = knots.Degree;
            derivative = null;
            for (int r = 1; r <= degree; r++)
            {
                if (slope && r == degree)
                {
                    Enclosure width = knots.Width(span, span + 1);
                    if (width.ExcludesZero)
                    {
                        Enclosure factor = Enclosure.Of(degree) / width;
                        derivative = new Taylor[components];
                        for (int c = 0; c < components; c++)
                        {
                            derivative[c] = space.Scale(space.Subtract(d[degree][c], d[degree - 1][c]), factor);
                        }
                    }
                }

                SplineSteps.Level(space, d, levels[r], degree, r, components);
            }

            return d[degree];
        }
    }

    // C(u) + v·D, D the direction as stored (ExtrusionUtils' formula); ∂/∂u = C'(u), ∂/∂v = D
    private sealed class ExtrusionModel(CurveModel basis, Enclosure[] direction) : SurfaceModel
    {
        private readonly List<Taylor[]> _curve = new(2);

        public override bool HasDerivatives => basis.HasDerivative;

        public override Outcome Model(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points) => Evaluate(space, u, v, points, false);

        public override Outcome ModelWithDerivatives(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points) => Evaluate(space, u, v, points, true);

        private Outcome Evaluate(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points, bool derivatives)
        {
            _curve.Clear();
            Outcome outcome = derivatives ? basis.ComposeWithDerivative(space, u, _curve) : basis.Compose(space, u, _curve);
            if (outcome != Outcome.Ok)
            {
                return outcome;
            }

            foreach (Taylor[] c in _curve)
            {
                var point = new Taylor[derivatives ? 9 : 3];
                for (int k = 0; k < 3; k++)
                {
                    point[k] = space.Add(c[k], space.Scale(v, direction[k]));
                    if (derivatives)
                    {
                        point[3 + k] = c[3 + k];
                        point[6 + k] = space.Constant(direction[k]);
                    }
                }

                points.Add(point);
            }

            return Outcome.Ok;
        }
    }

    // The basis curve C(v) turned by u about the axis (O, A): S = O + M(u)·(C(v) − O), M(u) = I + sin u·[Â] + (1 − cos u)·
    // [Â]², [Â] the cross product by the axis's unit direction Â = A/|A| (gp_Mat's rotation, Transform3D.WithRotation),
    // A as stored; ∂/∂u = (cos u·[Â] + sin u·[Â]²)·(C − O), ∂/∂v = M(u)·C'(v)
    private sealed class RevolutionModel : SurfaceModel
    {
        private readonly CurveModel _basis;
        private readonly Enclosure[] _origin, _axis;
        private readonly List<Taylor[]> _curve = new(2);

        private RevolutionModel(CurveModel basis, Enclosure[] origin, Enclosure[] axis)
        {
            _basis = basis;
            _origin = origin;
            _axis = axis;
        }

        public override bool HasDerivatives => _basis.HasDerivative;

        public static RevolutionModel? Of(CurveModel basis, Enclosure[] origin, in Direction3D direction)
        {
            Enclosure x = Enclosure.Of(direction.X), y = Enclosure.Of(direction.Y), z = Enclosure.Of(direction.Z);
            Enclosure length = Sqrt((x * x) + (y * y) + (z * z));
            if (!length.ExcludesZero || !double.IsFinite(length.High))
            {
                return null;
            }

            return new RevolutionModel(basis, origin, [x / length, y / length, z / length]);
        }

        public override Outcome Model(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points) => Evaluate(space, u, v, points, false);

        public override Outcome ModelWithDerivatives(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points) => Evaluate(space, u, v, points, true);

        private Outcome Evaluate(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points, bool derivatives)
        {
            if (!space.TryCosSin(u, out Taylor cos, out Taylor sin))
            {
                return Outcome.Fail;
            }

            _curve.Clear();
            Outcome outcome = derivatives ? _basis.ComposeWithDerivative(space, v, _curve) : _basis.Compose(space, v, _curve);
            if (outcome != Outcome.Ok)
            {
                return outcome;
            }

            Taylor versine = space.Add(space.Scale(cos, Enclosure.Of(-1)), Enclosure.Of(1));
            foreach (Taylor[] c in _curve)
            {
                Taylor[] q = [space.Add(c[0], TaylorSpace.Negate(_origin[0])), space.Add(c[1], TaylorSpace.Negate(_origin[1])),
                              space.Add(c[2], TaylorSpace.Negate(_origin[2]))];
                Taylor[] aq = Cross(space, _axis, q), aaq = Cross(space, _axis, aq);
                if (derivatives)
                {
                    // RevolutionUtils.CalculateD1 sets ∂S/∂u to 0 where |A × (C − O)|² < Precision.SquareConfusion
                    // (within 1e-7 of the axis), and an offset of the surface then takes OCCT's singular branch, a
                    // different point: the derivatives are modelled only where that is proved not so, with a margin
                    // of 2 (A as stored is unit to an ulp or two) (review of BPE2)
                    Taylor r2 = space.Add(space.Add(space.Multiply(aq[0], aq[0]), space.Multiply(aq[1], aq[1])), space.Multiply(aq[2], aq[2]));
                    if (!(space.Range(r2).Low > 2 * Precision.SquareConfusion()))
                    {
                        return Outcome.Split;
                    }
                }

                var point = new Taylor[derivatives ? 9 : 3];
                for (int k = 0; k < 3; k++)
                {
                    Taylor turned = space.Add(space.Add(q[k], space.Multiply(sin, aq[k])), space.Multiply(versine, aaq[k]));
                    point[k] = space.Add(turned, _origin[k]);
                    if (derivatives)
                    {
                        point[3 + k] = space.Add(space.Multiply(cos, aq[k]), space.Multiply(sin, aaq[k]));
                    }
                }

                if (derivatives)
                {
                    Taylor[] dc = [c[3], c[4], c[5]];
                    Taylor[] adc = Cross(space, _axis, dc), aadc = Cross(space, _axis, adc);
                    for (int k = 0; k < 3; k++)
                    {
                        point[6 + k] = space.Add(space.Add(dc[k], space.Multiply(sin, adc[k])), space.Multiply(versine, aadc[k]));
                    }
                }

                points.Add(point);
            }

            return Outcome.Ok;
        }
    }

    // S + d·N/|N|, N = ∂S/∂u × ∂S/∂v (OffsetSurfaceUtils' formula where the normal is defined); a piece where |N| may come
    // near 0 is refused, so halved, and never proved there (see OffsetModels)
    private sealed class OffsetSurfaceModel(SurfaceModel basis, double offset) : SurfaceModel
    {
        private readonly List<Taylor[]> _basis = new(2);

        // An offset of an offset needs the basis's second derivatives (the constructors fold one into one offset)
        public override bool HasDerivatives => false;

        public override Outcome Model(TaylorSpace space, in Taylor u, in Taylor v, List<Taylor[]> points)
        {
            _basis.Clear();
            Outcome outcome = basis.ModelWithDerivatives(space, u, v, _basis);
            if (outcome != Outcome.Ok)
            {
                return outcome;
            }

            foreach (Taylor[] s in _basis)
            {
                Taylor[] normal = Cross(space, s, 3, s, 6);
                // OCCT takes the normal as singular, and evaluates otherwise, where |Ũ × Ṽ| ≤ 1e-9 for the derivatives
                // scaled to length at most 1: refused where that may be so
                if (!OffsetModels.ClearOfSingular(space, s, normal))
                {
                    return Outcome.Split;
                }

                Taylor[]? unit = OffsetModels.Unit(space, normal);
                if (unit is null)
                {
                    return Outcome.Split;
                }

                var point = new Taylor[3];
                for (int k = 0; k < 3; k++)
                {
                    point[k] = space.Add(s[k], space.Scale(unit[k], Enclosure.Of(offset)));
                }

                points.Add(point);
            }

            return Outcome.Ok;
        }
    }

    /// <summary>An interval holding √x for every x in the interval (Math.Sqrt rounds correctly; an ulp outward).</summary>
    internal static Enclosure Sqrt(Enclosure x) =>
        new(x.Low > 0 ? Math.BitDecrement(Math.Sqrt(x.Low)) : 0, Math.BitIncrement(Math.Sqrt(Math.Max(x.High, 0))));
}
