// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Evaluation;
using Kerf.Engine.Numerics;
using Kerf.Geometry;

namespace Kerf.Engine.Approximation;

// Decision 98301: the curves' Taylor models
internal static partial class CurveOnSurfaceProof
{
    /// <summary>A curve (3D or 2D) modelled about a parameter, over a piece or at a model of its parameter.</summary>
    internal abstract class CurveModel
    {
        public static CurveModel? Of(Curve3D curve, double[] origin)
        {
            Curve3D? resolved = Resolved(curve);
            if (resolved is null)
            {
                return null;
            }

            curve = resolved;
            switch (curve)
            {
                case LineCurve3D line:
                    {
                        Axis3D axis = line.Axis;
                        return new LineModel([Less(axis.Origin.X, origin[0]), Less(axis.Origin.Y, origin[1]), Less(axis.Origin.Z, origin[2])],
                                             [axis.Direction.X, axis.Direction.Y, axis.Direction.Z]);
                    }

                case CircleCurve3D circle:
                    return Conic3(circle.Frame, circle.Radius, circle.Radius, origin);
                case EllipseCurve3D ellipse:
                    return Conic3(ellipse.Frame, ellipse.MajorRadius, ellipse.MinorRadius, origin);
                case HyperbolaCurve3D hyperbola:
                    return Conic3(hyperbola.Frame, hyperbola.MajorRadius, hyperbola.MinorRadius, origin, hyperbolic: true);
                case ParabolaCurve3D parabola:
                    {
                        Frame3D frame = parabola.Frame;
                        return new ParabolaModel([Less(frame.Origin.X, origin[0]), Less(frame.Origin.Y, origin[1]), Less(frame.Origin.Z, origin[2])],
                                                 [frame.XDirection.X, frame.XDirection.Y, frame.XDirection.Z],
                                                 [frame.YDirection.X, frame.YDirection.Y, frame.YDirection.Z], parabola.FocalLength);
                    }

                case BSplineCurve3D spline:
                    {
                        NCollection_Array1<Point3D> stored = spline.InternalPoles();
                        var poles = new Enclosure[stored.Length()][];
                        for (int i = 0; i < poles.Length; i++)
                        {
                            Point3D p = stored.Value(stored.Lower() + i);
                            poles[i] = [Less(p.X, origin[0]), Less(p.Y, origin[1]), Less(p.Z, origin[2])];
                        }

                        return SplineModel.Of(3, spline.Degree, [.. spline.KnotSequence], spline.IsPeriodic, poles,
                                              spline.IsRational ? [.. spline.Weights] : null);
                    }

                case BezierCurve3D bezier:
                    {
                        NCollection_Array1<Point3D> stored = bezier.InternalPoles();
                        var poles = new Enclosure[stored.Length()][];
                        for (int i = 0; i < poles.Length; i++)
                        {
                            Point3D p = stored.Value(stored.Lower() + i);
                            poles[i] = [Less(p.X, origin[0]), Less(p.Y, origin[1]), Less(p.Z, origin[2])];
                        }

                        return SplineModel.Of(3, bezier.Degree, BezierKnots(bezier.Degree), false, poles,
                                              bezier.IsRational ? Weights(bezier.InternalWeightsArray()) : null);
                    }

                case OffsetCurve3D offset:
                    return OffsetCurveModel.Of(offset, origin);
                default:
                    return null;
            }
        }

        public static CurveModel? Of(Curve2D curve)
        {
            Curve2D? resolved = Resolved(curve);
            if (resolved is null)
            {
                return null;
            }

            curve = resolved;
            switch (curve)
            {
                case LineCurve2D line:
                    {
                        Axis2D axis = line.Axis;
                        return new LineModel([Enclosure.Of(axis.Origin.X), Enclosure.Of(axis.Origin.Y)], [axis.Direction.X, axis.Direction.Y]);
                    }

                case CircleCurve2D circle:
                    return Conic2(circle.Frame, circle.Radius, circle.Radius);
                case EllipseCurve2D ellipse:
                    return Conic2(ellipse.Frame, ellipse.MajorRadius, ellipse.MinorRadius);
                case HyperbolaCurve2D hyperbola:
                    return Conic2(hyperbola.Frame, hyperbola.MajorRadius, hyperbola.MinorRadius, hyperbolic: true);
                case ParabolaCurve2D parabola:
                    {
                        Frame2D frame = parabola.Frame;
                        return new ParabolaModel([Enclosure.Of(frame.Origin.X), Enclosure.Of(frame.Origin.Y)],
                                                 [frame.XDirection.X, frame.XDirection.Y], [frame.YDirection.X, frame.YDirection.Y],
                                                 parabola.FocalLength);
                    }

                case BSplineCurve2D spline:
                    {
                        NCollection_Array1<Point2D> stored = spline.InternalPoles();
                        var poles = new Enclosure[stored.Length()][];
                        for (int i = 0; i < poles.Length; i++)
                        {
                            Point2D p = stored.Value(stored.Lower() + i);
                            poles[i] = [Enclosure.Of(p.X), Enclosure.Of(p.Y)];
                        }

                        return SplineModel.Of(2, spline.Degree, [.. spline.KnotSequence], spline.IsPeriodic, poles,
                                              spline.IsRational ? [.. spline.Weights] : null);
                    }

                case BezierCurve2D bezier:
                    {
                        NCollection_Array1<Point2D> stored = bezier.InternalPoles();
                        var poles = new Enclosure[stored.Length()][];
                        for (int i = 0; i < poles.Length; i++)
                        {
                            Point2D p = stored.Value(stored.Lower() + i);
                            poles[i] = [Enclosure.Of(p.X), Enclosure.Of(p.Y)];
                        }

                        return SplineModel.Of(2, bezier.Degree, BezierKnots(bezier.Degree), false, poles,
                                              bezier.IsRational ? Weights(bezier.InternalWeightsArray()) : null);
                    }

                case OffsetCurve2D offset:
                    return OffsetCurveModel.Of(offset);
                default:
                    return null;
            }
        }

        // The curve that evaluates it: a trimmed curve's basis, and a curve with an evaluation representation that
        // stands for it wholly (OCCT's Full descriptor), that representation; null for any other representation (a
        // mapped one's parameter map and domain, a bounded one's derivatives from the curve itself, are not modelled)
        internal static Curve3D? Resolved(Curve3D curve)
        {
            for (int depth = 0; depth < 16; depth++)
            {
                RepCurveDesc.Base? representation = curve switch
                {
                    BSplineCurve3D spline => spline.EvalRepresentation(),
                    BezierCurve3D bezier => bezier.EvalRepresentation(),
                    OffsetCurve3D offset => offset.EvalRepresentation(),
                    _ => null,
                };
                if (representation is not null)
                {
                    if (representation.GetKind() != RepCurveDesc.Base.Kind.Full || representation.Representation is null)
                    {
                        return null;
                    }

                    curve = representation.Representation;
                    continue;
                }

                if (curve is TrimmedCurve3D trimmed)
                {
                    curve = trimmed.BasisCurve;
                    continue;
                }

                return curve;
            }

            return null;
        }

        internal static Curve2D? Resolved(Curve2D curve)
        {
            for (int depth = 0; depth < 16; depth++)
            {
                RepCurveDesc2D.Base? representation = curve switch
                {
                    BSplineCurve2D spline => spline.EvalRepresentation(),
                    BezierCurve2D bezier => bezier.EvalRepresentation(),
                    OffsetCurve2D offset => offset.EvalRepresentation(),
                    _ => null,
                };
                if (representation is not null)
                {
                    if (representation.GetKind() != RepCurveDesc2D.Base.Kind.Full || representation.Representation is null)
                    {
                        return null;
                    }

                    curve = representation.Representation;
                    continue;
                }

                if (curve is TrimmedCurve2D trimmed)
                {
                    curve = trimmed.BasisCurve;
                    continue;
                }

                return curve;
            }

            return null;
        }

        private static ConicModel Conic3(in Frame3D frame, double a, double b, double[] origin, bool hyperbolic = false) =>
            new([Less(frame.Origin.X, origin[0]), Less(frame.Origin.Y, origin[1]), Less(frame.Origin.Z, origin[2])],
                [frame.XDirection.X, frame.XDirection.Y, frame.XDirection.Z],
                [frame.YDirection.X, frame.YDirection.Y, frame.YDirection.Z], a, b, hyperbolic);

        private static ConicModel Conic2(in Frame2D frame, double a, double b, bool hyperbolic = false) =>
            new([Enclosure.Of(frame.Origin.X), Enclosure.Of(frame.Origin.Y)], [frame.XDirection.X, frame.XDirection.Y],
                [frame.YDirection.X, frame.YDirection.Y], a, b, hyperbolic);

        internal static double[] BezierKnots(int degree)
        {
            var knots = new double[2 * (degree + 1)];
            for (int i = degree + 1; i < knots.Length; i++)
            {
                knots[i] = 1;
            }

            return knots;
        }

        internal static double[] Weights(NCollection_Array1<double> stored)
        {
            var weights = new double[stored.Length()];
            for (int i = 0; i < weights.Length; i++)
            {
                weights[i] = stored.Value(stored.Lower() + i);
            }

            return weights;
        }

        /// <summary>The curve's dimension: 3 or 2.</summary>
        public abstract int Dimension { get; }

        /// <summary>Adds the parameters strictly inside the range where the curve's polynomial changes.</summary>
        public virtual void AddBreaks(List<double> breaks, double first, double last)
        {
        }

        /// <summary>
        /// The curve's coordinates as models about <paramref name="middle"/> for the piece [a, b] (t = middle + τ), each
        /// a new array: one, or more where the piece meets more than one polynomial span (at each point the curve is
        /// one of them); false where the piece can't be modelled (smaller pieces may be).
        /// </summary>
        public virtual bool Model(TaylorSpace space, double middle, double a, double b, List<Taylor[]> results) =>
            Compose(space, space.Affine(Enclosure.Of(middle), Enclosure.Of(1)), results) == Outcome.Ok;

        /// <summary>
        /// The curve's coordinates at a model of its parameter (a swept surface's basis curve at the surface's
        /// parameter), each a new array: one, or one per polynomial span the parameter's range meets.
        /// </summary>
        public abstract Outcome Compose(TaylorSpace space, in Taylor t, List<Taylor[]> results);

        /// <summary>
        /// The curve's coordinates and first derivative at a model of its parameter (an offset's basis), each a new
        /// array of 2·dimension models (the point's, then the derivative's); <see cref="Outcome.Fail"/> where the kind
        /// has none modelled.
        /// </summary>
        public virtual Outcome ComposeWithDerivative(TaylorSpace space, in Taylor t, List<Taylor[]> results) => Outcome.Fail;

        /// <summary>Whether <see cref="ComposeWithDerivative"/> is modelled (an offset's basis must be).</summary>
        public virtual bool HasDerivative => true;

        /// <summary>
        /// The coordinates and first derivative as models about <paramref name="middle"/> for the piece [a, b] of the
        /// curve's own parameter (an offset curve's basis), as <see cref="Model"/> takes the piece's spans.
        /// </summary>
        public virtual bool ModelWithDerivative(TaylorSpace space, double middle, double a, double b, List<Taylor[]> results) =>
            ComposeWithDerivative(space, space.Affine(Enclosure.Of(middle), Enclosure.Of(1)), results) == Outcome.Ok;
    }

    private sealed class LineModel(Enclosure[] origin, double[] direction) : CurveModel
    {
        public override int Dimension => origin.Length;

        public override Outcome Compose(TaylorSpace space, in Taylor t, List<Taylor[]> results)
        {
            var point = new Taylor[origin.Length];
            for (int k = 0; k < origin.Length; k++)
            {
                point[k] = space.Add(space.Scale(t, Enclosure.Of(direction[k])), origin[k]);
            }

            results.Add(point);
            return Outcome.Ok;
        }

        public override Outcome ComposeWithDerivative(TaylorSpace space, in Taylor t, List<Taylor[]> results)
        {
            int n = origin.Length;
            var point = new Taylor[2 * n];
            for (int k = 0; k < n; k++)
            {
                point[k] = space.Add(space.Scale(t, Enclosure.Of(direction[k])), origin[k]);
                point[n + k] = space.Constant(direction[k]);
            }

            results.Add(point);
            return Outcome.Ok;
        }
    }

    // O + a·cos t·X + b·sin t·Y, or with cosh and sinh for a hyperbola (ElCLib's formulas)
    private sealed class ConicModel(Enclosure[] origin, double[] x, double[] y, double a, double b, bool hyperbolic) : CurveModel
    {
        public override int Dimension => origin.Length;

        public override Outcome Compose(TaylorSpace space, in Taylor t, List<Taylor[]> results) => Evaluate(space, t, results, false);

        public override Outcome ComposeWithDerivative(TaylorSpace space, in Taylor t, List<Taylor[]> results) => Evaluate(space, t, results, true);

        private Outcome Evaluate(TaylorSpace space, in Taylor t, List<Taylor[]> results, bool derivative)
        {
            Taylor cos, sin;
            if (hyperbolic ? !space.TryCoshSinh(t, out cos, out sin) : !space.TryCosSin(t, out cos, out sin))
            {
                return Outcome.Fail;
            }

            int n = origin.Length;
            var point = new Taylor[derivative ? 2 * n : n];
            for (int k = 0; k < n; k++)
            {
                Enclosure ax = Enclosure.Of(a) * Enclosure.Of(x[k]), by = Enclosure.Of(b) * Enclosure.Of(y[k]);
                point[k] = space.Add(space.Add(space.Scale(cos, ax), space.Scale(sin, by)), origin[k]);
                if (derivative)
                {
                    // (cos)' = −sin, (sin)' = cos; (cosh)' = sinh, (sinh)' = cosh
                    point[n + k] = space.Add(space.Scale(sin, hyperbolic ? ax : TaylorSpace.Negate(ax)), space.Scale(cos, by));
                }
            }

            results.Add(point);
            return Outcome.Ok;
        }
    }

    // O + t²/(4f)·X + t·Y, or O + t·X where the focal length is at most gp's resolution (ElCLib's formula)
    private sealed class ParabolaModel(Enclosure[] origin, double[] x, double[] y, double focal) : CurveModel
    {
        private readonly bool _line = Math.Abs(focal) <= global::Kerf.Engine.Geometry.Constants.Resolution();
        private readonly Enclosure _quarter = Enclosure.Of(1) / (Enclosure.Of(4) * Enclosure.Of(focal));

        public override int Dimension => origin.Length;

        public override Outcome Compose(TaylorSpace space, in Taylor t, List<Taylor[]> results) => Evaluate(space, t, results, false);

        public override Outcome ComposeWithDerivative(TaylorSpace space, in Taylor t, List<Taylor[]> results) => Evaluate(space, t, results, true);

        private Outcome Evaluate(TaylorSpace space, in Taylor t, List<Taylor[]> results, bool derivative)
        {
            int n = origin.Length;
            var point = new Taylor[derivative ? 2 * n : n];
            if (_line)
            {
                for (int k = 0; k < n; k++)
                {
                    point[k] = space.Add(space.Scale(t, Enclosure.Of(x[k])), origin[k]);
                    if (derivative)
                    {
                        point[n + k] = space.Constant(x[k]);
                    }
                }

                results.Add(point);
                return Outcome.Ok;
            }

            if (!double.IsFinite(_quarter.Low) || !double.IsFinite(_quarter.High))
            {
                return Outcome.Fail;
            }

            // t² is exact as a model (a polynomial of degree 2 in τ within the order)
            Taylor a1 = space.Scale(space.Multiply(t, t), _quarter);
            Taylor d1 = space.Scale(t, Enclosure.Of(2) * _quarter);
            for (int k = 0; k < n; k++)
            {
                point[k] = space.Add(space.Add(space.Scale(a1, Enclosure.Of(x[k])), space.Scale(t, Enclosure.Of(y[k]))), origin[k]);
                if (derivative)
                {
                    point[n + k] = space.Add(space.Scale(d1, Enclosure.Of(x[k])), Enclosure.Of(y[k]));
                }
            }

            results.Add(point);
            return Outcome.Ok;
        }
    }

    /// <summary>
    /// A B-spline (a Bézier with its knots), rational or not, periodic or not, by de Boor's scheme on models. A periodic
    /// one in its unperiodized form: its own flat knots (the period's, extended either side by the period as the curve
    /// stores them) and its poles read cyclically, t a whole number m of periods away by the knots moved by m·(last −
    /// first), a real number, as intervals (decision 98301).
    /// </summary>
    internal sealed class SplineModel : CurveModel
    {
        private readonly int _dimension;
        private readonly KnotVector _knots;
        private readonly Enclosure[][] _poles;   // the stored poles (less the origin, in 3D), read cyclically where periodic
        private readonly double[]? _weights;
        private readonly List<(int Span, int Period)> _spans = new(4);

        private SplineModel(int dimension, KnotVector knots, Enclosure[][] poles, double[]? weights)
        {
            _dimension = dimension;
            _knots = knots;
            _poles = poles;
            _weights = weights;
        }

        public static SplineModel? Of(int dimension, int degree, double[] flatKnots, bool periodic, Enclosure[][] poles, double[]? weights)
        {
            int count = flatKnots.Length - degree - 1;
            if (degree < 1 || poles.Length == 0 || count < degree + 1 || (!periodic && count != poles.Length)
                || (periodic && count < poles.Length))
            {
                return null;
            }

            // A periodic curve's de Boor reads its poles cyclically (BSplCLib's BuildEval): unperiodized pole i is
            // stored pole i mod n
            var cyclic = new Enclosure[count][];
            double[]? cyclicWeights = weights is null ? null : new double[count];
            for (int i = 0; i < count; i++)
            {
                cyclic[i] = poles[i % poles.Length];
                if (weights is not null)
                {
                    cyclicWeights![i] = weights[i % poles.Length];
                }
            }

            return new SplineModel(dimension, new KnotVector(flatKnots, degree, count, periodic), cyclic, cyclicWeights);
        }

        public override int Dimension => _dimension;

        public override void AddBreaks(List<double> breaks, double first, double last) => _knots.AddBreaks(breaks, first, last);

        public override bool Model(TaylorSpace space, double middle, double a, double b, List<Taylor[]> results)
        {
            _spans.Clear();
            if (!_knots.OfPiece(a, b, _spans))
            {
                return false;
            }

            foreach ((int span, int period) in _spans)
            {
                Taylor[]? point = AffineSpan(space, middle, span, period);
                if (point is null)
                {
                    return false;
                }

                results.Add(point);
            }

            return true;
        }

        public override bool ModelWithDerivative(TaylorSpace space, double middle, double a, double b, List<Taylor[]> results)
        {
            _spans.Clear();
            if (!_knots.OfPiece(a, b, _spans))
            {
                return false;
            }

            Taylor t = space.Affine(Enclosure.Of(middle), Enclosure.Of(1));
            foreach ((int span, int period) in _spans)
            {
                Taylor[]? point = SpanWithDerivative(space, t, span, period);
                if (point is null)
                {
                    return false;
                }

                results.Add(point);
            }

            return true;
        }

        public override Outcome Compose(TaylorSpace space, in Taylor t, List<Taylor[]> results) => Evaluate(space, t, results, false);

        public override Outcome ComposeWithDerivative(TaylorSpace space, in Taylor t, List<Taylor[]> results) => Evaluate(space, t, results, true);

        private Outcome Evaluate(TaylorSpace space, in Taylor t, List<Taylor[]> results, bool derivative)
        {
            Enclosure range = space.Range(t);
            _spans.Clear();
            if (!double.IsFinite(range.Low) || !double.IsFinite(range.High) || !_knots.Covering(range.Low, range.High, _spans))
            {
                return Outcome.Split;
            }

            foreach ((int span, int period) in _spans)
            {
                Taylor[]? point = derivative ? SpanWithDerivative(space, t, span, period) : Span(space, t, span, period);
                if (point is null)
                {
                    return Outcome.Split;
                }

                results.Add(point);
            }

            return Outcome.Ok;
        }

        private int Components => _dimension + (_weights is null ? 0 : 1);

        // The span's poles, homogeneous where rational, as constant models
        private Taylor[][] Poles(TaylorSpace space, int span)
        {
            int degree = _knots.Degree, components = Components;
            var d = new Taylor[degree + 1][];
            for (int i = 0; i <= degree; i++)
            {
                int pole = span - degree + i;
                d[i] = new Taylor[components];
                Enclosure w = _weights is null ? Enclosure.Of(1) : Enclosure.Of(_weights[pole]);
                for (int c = 0; c < _dimension; c++)
                {
                    d[i][c] = space.Constant(_weights is null ? _poles[pole][c] : _poles[pole][c] * w);
                }

                if (_weights is not null)
                {
                    d[i][_dimension] = space.Constant(w);
                }
            }

            return d;
        }

        // The curve's own parameter t = middle + τ over a piece of the span: each de Boor weight is affine in τ
        private Taylor[]? AffineSpan(TaylorSpace space, double middle, int span, int period)
        {
            int degree = _knots.Degree, components = Components;
            Taylor[][] d = Poles(space, span);
            Enclosure t0 = Enclosure.Of(middle);
            for (int r = 1; r <= degree; r++)
            {
                for (int i = degree; i >= r; i--)
                {
                    int l = span - degree + i, h = span + 1 + i - r;
                    Enclosure denominator = _knots.Width(l, h);
                    if (!denominator.ExcludesZero)
                    {
                        return null;
                    }

                    // (1 − α)·d[i − 1] + α·d[i], not d[i − 1] + α·(d[i] − d[i − 1]): in intervals the latter counts
                    // d[i − 1]'s width twice a step, which over a degree 7 point's 28 steps grew it a thousandfold
                    Enclosure a0 = (t0 - _knots.Knot(l, period)) / denominator, a1 = Enclosure.Of(1) / denominator;
                    Enclosure b0 = (_knots.Knot(h, period) - t0) / denominator, b1 = TaylorSpace.Negate(a1);
                    for (int c = 0; c < components; c++)
                    {
                        d[i][c] = space.Add(space.MultiplyAffine(d[i - 1][c], b0, b1), space.MultiplyAffine(d[i][c], a0, a1));
                    }
                }
            }

            return Dehomogenized(space, d[degree]);
        }

        // At a model of the parameter
        private Taylor[]? Span(TaylorSpace space, in Taylor t, int span, int period)
        {
            int degree = _knots.Degree;
            Taylor[][] d = Poles(space, span);
            for (int r = 1; r <= degree; r++)
            {
                Taylor[]? alphas = SplineSteps.Alphas(space, t, _knots, span, r, period);
                if (alphas is null)
                {
                    return null;
                }

                SplineSteps.Level(space, d, alphas, degree, r, Components);
            }

            return Dehomogenized(space, d[degree]);
        }

        // The point and its derivative at a model of the parameter: de Boor's scheme to its last level but one, whose
        // two points d₀, d₁ give the (homogeneous) span polynomial's derivative, degree·(d₁ − d₀)/(k_span+1 − k_span),
        // and the last level the point; a rational curve's derivative by the quotient rule, (A' − C·w')/w
        private Taylor[]? SpanWithDerivative(TaylorSpace space, in Taylor t, int span, int period)
        {
            int degree = _knots.Degree, components = Components;
            Taylor[][] d = Poles(space, span);
            Taylor[]? slope = null;
            for (int r = 1; r <= degree; r++)
            {
                Taylor[]? alphas = SplineSteps.Alphas(space, t, _knots, span, r, period);
                if (alphas is null)
                {
                    return null;
                }

                if (r == degree)
                {
                    Enclosure width = _knots.Width(span, span + 1);
                    if (!width.ExcludesZero)
                    {
                        return null;
                    }

                    Enclosure factor = Enclosure.Of(degree) / width;
                    slope = new Taylor[components];
                    for (int c = 0; c < components; c++)
                    {
                        slope[c] = space.Scale(space.Subtract(d[degree][c], d[degree - 1][c]), factor);
                    }
                }

                SplineSteps.Level(space, d, alphas, degree, r, components);
            }

            Taylor[] homogeneous = d[degree];
            var result = new Taylor[2 * _dimension];
            if (_weights is null)
            {
                for (int c = 0; c < _dimension; c++)
                {
                    result[c] = homogeneous[c];
                    result[_dimension + c] = slope![c];
                }

                return result;
            }

            if (!space.TryReciprocal(homogeneous[_dimension], out Taylor inverse))
            {
                return null;
            }

            for (int c = 0; c < _dimension; c++)
            {
                result[c] = space.Multiply(homogeneous[c], inverse);
                result[_dimension + c] = space.Multiply(space.Subtract(slope![c], space.Multiply(result[c], slope[_dimension])), inverse);
            }

            return result;
        }

        private Taylor[]? Dehomogenized(TaylorSpace space, Taylor[] point)
        {
            var result = new Taylor[_dimension];
            if (_weights is null)
            {
                Array.Copy(point, result, _dimension);
                return result;
            }

            if (!space.TryReciprocal(point[_dimension], out Taylor inverse))
            {
                return null;
            }

            for (int c = 0; c < _dimension; c++)
            {
                result[c] = space.Multiply(point[c], inverse);
            }

            return result;
        }
    }

    /// <summary>
    /// A B-spline's flat knots in one direction, and which of its polynomial spans a parameter can be in; a periodic
    /// one's every whole number m of periods away, its knots moved by m·(last − first) as intervals (decision 98301).
    /// </summary>
    internal sealed class KnotVector
    {
        private readonly double[] _flat;
        private readonly bool _periodic;
        private readonly double _first, _last;
        private readonly Enclosure _period;
        private readonly int[] _spans;   // the spans of positive length within [first, last]

        public KnotVector(double[] flat, int degree, int count, bool periodic)
        {
            _flat = flat;
            Degree = degree;
            Count = count;
            _periodic = periodic;
            _first = flat[degree];
            _last = flat[count];
            _period = Enclosure.Of(_last) - Enclosure.Of(_first);
            var spans = new List<int>();
            for (int j = degree; j < count; j++)
            {
                if (flat[j] < flat[j + 1])
                {
                    spans.Add(j);
                }
            }

            _spans = [.. spans];
        }

        /// <summary>The degree.</summary>
        public int Degree { get; }

        /// <summary>The number of (unperiodized) poles.</summary>
        public int Count { get; }

        /// <summary>The knot <paramref name="index"/> moved by <paramref name="period"/> periods, as an interval.</summary>
        public Enclosure Knot(int index, int period) =>
            period == 0 ? Enclosure.Of(_flat[index]) : Enclosure.Of(_flat[index]) + (Enclosure.Of(period) * _period);

        /// <summary>knots[high] − knots[low], which no shift changes.</summary>
        public Enclosure Width(int low, int high) => Enclosure.Of(_flat[high]) - Enclosure.Of(_flat[low]);

        // The whole periods a range of t may be away, a margin of one each way; false past 64 of them
        private bool Periods(double low, double high, out int from, out int to)
        {
            double period = _last - _first;
            double a = Math.Floor((low - _first) / period) - 1, b = Math.Floor((high - _first) / period) + 1;
            from = to = 0;
            if (!(period > 0) || !double.IsFinite(a) || !double.IsFinite(b) || b - a > 64)
            {
                return false;
            }

            from = (int)a;
            to = (int)b;
            return true;
        }

        public void AddBreaks(List<double> breaks, double first, double last)
        {
            if (!_periodic)
            {
                for (int i = Degree + 1; i < Count; i++)
                {
                    double knot = _flat[i];
                    if (knot > first && knot < last)
                    {
                        breaks.Add(knot);
                    }
                }

                return;
            }

            // Each knot of the period at every whole period the range reaches, k + m·P a real number: both ends of its
            // interval, so a piece between two breaks lies in one span, and the piece of rounding's width between the
            // two ends meets the spans either side
            if (!Periods(first, last, out int from, out int to))
            {
                return;
            }

            for (int m = from; m <= to; m++)
            {
                for (int s = 0; s <= _spans.Length; s++)
                {
                    Enclosure knot = Knot(s < _spans.Length ? _spans[s] : Count, m);
                    if (knot.Low > first && knot.Low < last)
                    {
                        breaks.Add(knot.Low);
                    }

                    if (knot.High > first && knot.High < last && knot.High != knot.Low)
                    {
                        breaks.Add(knot.High);
                    }
                }
            }
        }

        /// <summary>
        /// The spans (and periods away) a piece [a, b] of the curve's own parameter meets: one between two breaks, two on
        /// the piece of rounding's width at a periodic curve's moved knot; false where it meets more.
        /// </summary>
        public bool OfPiece(double a, double b, List<(int Span, int Period)> into)
        {
            if (!_periodic)
            {
                int j = SpanOf(a);
                if (j + 1 < Count && b > _flat[j + 1])
                {
                    return false;
                }

                into.Add((j, 0));
                return true;
            }

            return Periodic(a, b, into, closed: false);
        }

        /// <summary>
        /// The spans (and periods away) a range [low, high] holding the parameter meets, at most two (at each point the
        /// curve is one of them); false where it meets more.
        /// </summary>
        public bool Covering(double low, double high, List<(int Span, int Period)> into)
        {
            if (!_periodic)
            {
                int from = SpanOf(low), to = SpanOf(high);
                into.Add((from, 0));
                for (int i = from + 1; i <= to; i++)
                {
                    // Each later span by the last index of its knot's block (knots[i] < knots[i + 1]), never a block's
                    // first index, whose span has no length (review of BPE)
                    if (_flat[i] < _flat[i + 1])
                    {
                        into.Add((i, 0));
                    }
                }

                return into.Count <= 2;
            }

            return Periodic(low, high, into, closed: true);
        }

        // Every (span, period) whose moved span [k_j + m·P, k_j+1 + m·P] can hold a point of [low, high]. For a piece of
        // the curve's own parameter (open: false), a span that can share only an end point is left out: the piece's
        // breaks are those ends, and the curve is continuous there (a periodic B-spline's multiplicities are at most
        // its degree), so the neighbour's polynomial gives the same point. For a range holding a modelled parameter
        // (closed: true, the review of BPE2), every span the range can touch, its ends included: such a range meets
        // a knot exactly only by coincidence, so this costs nothing, and it never rests on continuity. A range of
        // one point: every span it can lie in
        private bool Periodic(double low, double high, List<(int Span, int Period)> into, bool closed)
        {
            if (!(low <= high) || !Periods(low, high, out int from, out int to))
            {
                return false;
            }

            for (int m = from; m <= to; m++)
            {
                foreach (int j in _spans)
                {
                    Enclosure start = Knot(j, m), end = Knot(j + 1, m);
                    bool meets = low < high && !closed ? low < end.High && high > start.Low : low <= end.High && high >= start.Low;
                    if (meets)
                    {
                        into.Add((j, m));
                        if (into.Count > 2)
                        {
                            return false;
                        }
                    }
                }
            }

            return into.Count > 0;
        }

        // The span j (knots[j] ≤ x < knots[j + 1]) whose polynomial holds x, the ends' extended
        private int SpanOf(double x)
        {
            int low = Degree, high = Count - 1;
            while (low < high)
            {
                int mid = (low + high + 1) / 2;
                if (_flat[mid] <= x)
                {
                    low = mid;
                }
                else
                {
                    high = mid - 1;
                }
            }

            return low;
        }
    }

    /// <summary>De Boor's scheme on models of the parameter, for curves at a model and for surfaces' patches.</summary>
    internal static class SplineSteps
    {
        // The weights of one de Boor level: α = (x − k_left)/(k_right − k_left) and 1 − α = (k_right − x)/(k_right −
        // k_left), as models of x, the second at index degree + 1 + i; the knots moved by the periods
        public static Taylor[]? Alphas(TaylorSpace space, in Taylor x, KnotVector knots, int span, int r, int period)
        {
            int degree = knots.Degree;
            var alphas = new Taylor[2 * (degree + 1)];
            Taylor minusX = space.Scale(x, Enclosure.Of(-1));
            for (int i = degree; i >= r; i--)
            {
                int l = span - degree + i, h = span + 1 + i - r;
                Enclosure denominator = knots.Width(l, h);
                if (!denominator.ExcludesZero)
                {
                    return null;
                }

                Enclosure inverse = Enclosure.Of(1) / denominator;
                alphas[i] = space.Scale(space.Add(x, TaylorSpace.Negate(knots.Knot(l, period))), inverse);
                alphas[degree + 1 + i] = space.Scale(space.Add(minusX, knots.Knot(h, period)), inverse);
            }

            return alphas;
        }

        // A model with no remainder and no term past τ¹
        private static bool IsAffine(in Taylor f)
        {
            if (f.Rest.Low != 0 || f.Rest.High != 0)
            {
                return false;
            }

            for (int k = 2; k < f.Terms.Length; k++)
            {
                if (f.Terms[k].Low != 0 || f.Terms[k].High != 0)
                {
                    return false;
                }
            }

            return true;
        }

        // One level r of de Boor's scheme, in place
        public static void Level(TaylorSpace space, Taylor[][] d, Taylor[] alphas, int degree, int r, int components)
        {
            for (int i = degree; i >= r; i--)
            {
                // (1 − α)·d[i − 1] + α·d[i]: see SplineModel. Where the parameter is affine in τ (a line on the
                // surface), so are α and 1 − α, and the cheaper product serves
                Taylor alpha = alphas[i], beta = alphas[degree + 1 + i];
                bool affine = IsAffine(alpha) && IsAffine(beta);
                for (int c = 0; c < components; c++)
                {
                    d[i][c] = affine
                        ? space.Add(space.MultiplyAffine(d[i - 1][c], beta.Terms[0], beta.Terms[1]), space.MultiplyAffine(d[i][c], alpha.Terms[0], alpha.Terms[1]))
                        : space.Add(space.Multiply(beta, d[i - 1][c]), space.Multiply(alpha, d[i][c]));
                }
            }
        }
    }
}
