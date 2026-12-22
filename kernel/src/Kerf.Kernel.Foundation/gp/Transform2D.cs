// Port of: src/FoundationClasses/TKMath/gp/gp_Trsf2d.hxx
// Port of: src/FoundationClasses/TKMath/gp/gp_Trsf2d.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using static Kerf.Geometry.TransformForm;

namespace Kerf.Geometry;

/// <summary>
/// A non-persistent transformation in 2D space: a rigid motion, mirror or uniform scale, or a combination.
/// It maps P to <c>scale * matrix * P + loc</c>.
/// </summary>
/// <remarks>
/// <c>new Transform2D()</c> is the identity, as in OCCT; <c>default(Transform2D)</c> is not valid. Build one with the
/// static factories (<see cref="Rotation(in Point2D, double)"/>, <see cref="Translation(in Vector2D)"/>, ...) or the
/// <c>With</c> methods, which mirror OCCT's <c>Set</c> methods.
/// </remarks>
public readonly partial struct Transform2D : IEquatable<Transform2D>
{
    internal readonly double _scale;
    internal readonly TransformForm _shape;
    internal readonly Matrix2x2 _matrix;
    internal readonly Xy _loc;

    /// <summary>A value of the fields as they are (unit 10G: the returning forms build their results with it).</summary>
    internal Transform2D(double scale, TransformForm shape, in Matrix2x2 matrix, in Xy loc)
    {
        _scale = scale;
        _shape = shape;
        _matrix = matrix;
        _loc = loc;
    }

    /// <summary>The fields, for the returning forms that take a whole value back.</summary>
    private void Deconstruct(out double scale, out TransformForm shape, out Matrix2x2 matrix, out Xy loc)
    {
        scale = _scale;
        shape = _shape;
        matrix = _matrix;
        loc = _loc;
    }

    /// <summary>The identity.</summary>
    public Transform2D()
    {
        _scale = 1.0;
        _shape = TransformForm.Identity;
        _matrix = new Matrix2x2();
        _loc = new Xy(0.0, 0.0);
        _matrix.SetIdentity();
    }

    /// <summary>The 2D part of a 3D transformation: its translation and the upper-left 2x2 of its matrix.</summary>
    public Transform2D(in Transform3D transform)
    {
        _scale = transform.ScaleFactor;
        _shape = transform.Form;
        _matrix = new Matrix2x2();
        _loc = new Xy(transform.TranslationXyz().X(), transform.TranslationXyz().Y());
        Matrix3x3 m = transform.RotationPart;
        _matrix.ChangeValue(1, 1) = m[1, 1];
        _matrix.ChangeValue(1, 2) = m[1, 2];
        _matrix.ChangeValue(2, 1) = m[2, 1];
        _matrix.ChangeValue(2, 2) = m[2, 2];
    }

    // Static factories: a new transformation with one of OCCT's Set methods applied

    /// <summary>The central symmetry about a point.</summary>
    public static Transform2D Mirror(in Point2D point) => new Transform2D().WithMirror(point);

    /// <summary>The reflection in an axis.</summary>
    public static Transform2D Mirror(in Axis2D axis) => new Transform2D().WithMirror(axis);

    /// <summary>The rotation about <paramref name="point"/> by <paramref name="angle"/>, anticlockwise.</summary>
    public static Transform2D Rotation(in Point2D point, Angle angle)
        => Rotation(point, angle.Radians);

    /// <summary>The rotation about <paramref name="point"/> by <paramref name="angle"/> radians, anticlockwise.</summary>
    internal static Transform2D Rotation(in Point2D point, double angle) => new Transform2D().WithRotation(point, angle);

    /// <summary>The uniform scale about <paramref name="point"/>. Unlike 3D's, a factor of zero isn't refused.</summary>
    public static Transform2D Scale(in Point2D point, double factor) => new Transform2D().WithScale(point, factor);

    /// <summary>What re-expresses coordinates in the right-handed frame of <paramref name="from"/> as coordinates in that of <paramref name="to"/>, each axis being its frame's X axis.</summary>
    public static Transform2D ChangeOfCoordinates(in Axis2D from, in Axis2D to)
        => new Transform2D().WithChangeOfCoordinates(from, to);

    /// <summary>What re-expresses absolute coordinates as coordinates in the right-handed frame whose X axis is <paramref name="axis"/>.</summary>
    public static Transform2D ChangeOfCoordinates(in Axis2D axis) => new Transform2D().WithChangeOfCoordinates(axis);

    /// <summary>The translation by <paramref name="vector"/>.</summary>
    public static Transform2D Translation(in Vector2D vector) => new Transform2D().WithTranslation(vector);

    /// <summary>The translation by the vector from <paramref name="point1"/> to <paramref name="point2"/>.</summary>
    public static Transform2D Translation(in Point2D point1, in Point2D point2) => new Transform2D().WithTranslation(point1, point2);

    /// <summary>The transformation from a 2 by 3 matrix given row by row, the last column being the translation: as <see cref="WithValues"/>.</summary>
    /// <exception cref="ArgumentException">The 2 by 2 part is singular or not a similarity.</exception>
    public static Transform2D FromValues(double a11, double a12, double a13, double a21, double a22, double a23)
        => new Transform2D().WithValues(a11, a12, a13, a21, a22, a23);

    // Copies

    /// <summary>The central symmetry through <paramref name="point"/>. It replaces this value rather than composing with it.</summary>
    public readonly Transform2D WithMirror(in Point2D point)
    {
        double scale = _scale;
        TransformForm shape = _shape;
        Matrix2x2 matrix = _matrix;
        Xy loc = _loc;
        shape = PointMirror;
        scale = -1.0;
        matrix.SetIdentity();
        loc = point.XY();
        loc.Multiply(2.0);
        return new Transform2D(scale, shape, matrix, loc);
    }

    /// <summary>The reflection in the line <paramref name="axis"/>, with a scale factor of -1. It replaces this value rather than composing with it.</summary>
    public readonly Transform2D WithMirror(in Axis2D axis)
    {
        double scale = _scale;
        TransformForm shape = _shape;
        Matrix2x2 matrix = _matrix;
        Xy loc = _loc;
        shape = AxisMirror;
        scale = -1.0;
        Direction2D v = axis.Direction;
        Point2D p = axis.Origin;
        double vx = v.X;
        double vy = v.Y;
        double x0 = p.X;
        double y0 = p.Y;
        matrix.SetCol(1, new Xy(1.0 - 2.0 * vx * vx, -2.0 * vx * vy));
        matrix.SetCol(2, new Xy(-2.0 * vx * vy, 1.0 - 2.0 * vy * vy));

        loc.SetCoord(-2.0 * ((vx * vx - 1.0) * x0 + (vx * vy * y0)),
                     -2.0 * ((vx * vy * x0) + (vy * vy - 1.0) * y0));
        return new Transform2D(scale, shape, matrix, loc);
    }

    /// <summary>The rotation about <paramref name="point"/> by <paramref name="angle"/>, anticlockwise. It replaces this value rather than composing with it.</summary>
    public readonly Transform2D WithRotation(in Point2D point, Angle angle)
        => WithRotation(point, angle.Radians);

    /// <summary>The rotation about <paramref name="point"/> by <paramref name="angle"/> radians, anticlockwise. It replaces this value rather than composing with it.</summary>
    internal readonly Transform2D WithRotation(in Point2D point, double angle)
    {
        double scale = _scale;
        TransformForm shape = _shape;
        Matrix2x2 matrix = _matrix;
        Xy loc = _loc;
        shape = global::Kerf.Geometry.TransformForm.Rotation;
        scale = 1.0;
        loc = point.XY();
        loc.Reverse();
        matrix.SetRotation(angle);
        loc.Multiply(matrix);
        loc.Add(point.XY());
        return new Transform2D(scale, shape, matrix, loc);
    }

    /// <summary>The uniform scale about <paramref name="point"/>. It replaces this value rather than composing with it.</summary>
    public readonly Transform2D WithScale(in Point2D point, double factor)
    {
        double scale = _scale;
        TransformForm shape = _shape;
        Matrix2x2 matrix = _matrix;
        Xy loc = _loc;
        shape = global::Kerf.Geometry.TransformForm.Scale;
        scale = factor;
        matrix.SetIdentity();
        loc = point.XY();
        loc.Multiply(1.0 - factor);
        return new Transform2D(scale, shape, matrix, loc);
    }

    /// <summary>What re-expresses coordinates in the right-handed frame of <paramref name="from"/> as coordinates in that of <paramref name="to"/>. It replaces this value rather than composing with it.</summary>
    public readonly Transform2D WithChangeOfCoordinates(in Axis2D from, in Axis2D to)
    {
        double scale = _scale;
        TransformForm shape = _shape;
        Matrix2x2 newMatrix = _matrix;
        Xy loc = _loc;
        shape = Composite;
        scale = 1.0;
        // matrix from XOY to ToA2
        Xy v1 = to.Direction.XY();
        Xy v2 = new(-v1.Y(), v1.X());
        newMatrix.SetCol(1, v1);
        newMatrix.SetCol(2, v2);
        loc = to.Origin.XY();
        newMatrix.Transpose();
        loc.Multiply(newMatrix);
        loc.Reverse();
        // matrix FromA1 to XOY
        Xy v3 = from.Direction.XY();
        Xy v4 = new(-v3.Y(), v3.X());
        Matrix2x2 ma1 = new(v3, v4);
        Xy ma1loc = from.Origin.XY();
        // matrix * MA1 => FromA1 ToA2
        ma1loc.Multiply(newMatrix);
        loc.Add(ma1loc);
        newMatrix.Multiply(ma1);
        return new Transform2D(scale, shape, newMatrix, loc);
    }

    /// <summary>What re-expresses absolute coordinates as coordinates in the right-handed frame whose X axis is <paramref name="axis"/>. It replaces this value rather than composing with it.</summary>
    public readonly Transform2D WithChangeOfCoordinates(in Axis2D axis)
    {
        double scale = _scale;
        TransformForm shape = _shape;
        Matrix2x2 matrix = _matrix;
        Xy loc = _loc;
        shape = Composite;
        scale = 1.0;
        Xy v1 = axis.Direction.XY();
        Xy v2 = new(-v1.Y(), v1.X());
        matrix.SetCol(1, v1);
        matrix.SetCol(2, v2);
        loc = axis.Origin.XY();
        matrix.Transpose();
        loc.Multiply(matrix);
        loc.Reverse();
        return new Transform2D(scale, shape, matrix, loc);
    }

    /// <summary>The translation by <paramref name="vector"/>. It replaces this value rather than composing with it.</summary>
    public readonly Transform2D WithTranslation(in Vector2D vector)
    {
        double scale = _scale;
        TransformForm shape = _shape;
        Matrix2x2 matrix = _matrix;
        Xy loc = _loc;
        shape = global::Kerf.Geometry.TransformForm.Translation;
        scale = 1.0;
        matrix.SetIdentity();
        loc = vector.XY();
        return new Transform2D(scale, shape, matrix, loc);
    }

    /// <summary>The translation by the vector from <paramref name="point1"/> to <paramref name="point2"/>. It replaces this value rather than composing with it.</summary>
    public readonly Transform2D WithTranslation(in Point2D point1, in Point2D point2)
    {
        double scale = _scale;
        TransformForm shape = _shape;
        Matrix2x2 matrix = _matrix;
        Xy loc = _loc;
        shape = global::Kerf.Geometry.TransformForm.Translation;
        scale = 1.0;
        matrix.SetIdentity();
        loc = (point2.XY()).Subtracted(point1.XY());
        return new Transform2D(scale, shape, matrix, loc);
    }

    /// <summary>A copy with this translation part, keeping the rotation and scale. <see cref="Form"/> changes to match.</summary>
    public readonly Transform2D WithTranslationPart(in Vector2D vector)
    {
        TransformForm shape = _shape;
        Xy loc = _loc;
        loc = vector.XY();
        if (Math.Abs(loc.X()) <= Constants.Resolution() && Math.Abs(loc.Y()) <= Constants.Resolution())
        {
            if (shape == TransformForm.Identity || shape == PointMirror || shape == global::Kerf.Geometry.TransformForm.Scale || shape == global::Kerf.Geometry.TransformForm.Rotation
                || shape == AxisMirror)
            {
            }
            else if (shape == global::Kerf.Geometry.TransformForm.Translation)
            {
                shape = TransformForm.Identity;
            }
            else
            {
                shape = Composite;
            }
        }
        else
        {
            if (shape == global::Kerf.Geometry.TransformForm.Translation || shape == global::Kerf.Geometry.TransformForm.Scale || shape == PointMirror)
            {
            }
            else if (shape == TransformForm.Identity)
            {
                shape = global::Kerf.Geometry.TransformForm.Translation;
            }
            else
            {
                shape = Composite;
            }
        }
        return new Transform2D(_scale, shape, _matrix, loc);
    }

    /// <summary>A copy with this scale factor, keeping the rest. <see cref="Form"/> changes to match. Unlike 3D's, a factor of zero isn't refused.</summary>
    public readonly Transform2D WithScaleFactor(double factor)
    {
        double scale = _scale;
        TransformForm shape = _shape;
        if (factor == 1.0)
        {
            double x = _loc.X();
            if (x < 0)
            {
                x = -x;
            }

            double y = _loc.Y();
            if (y < 0)
            {
                y = -y;
            }

            if (x <= Constants.Resolution() && y <= Constants.Resolution())
            {
                if (shape == TransformForm.Identity || shape == global::Kerf.Geometry.TransformForm.Rotation)
                {
                }
                else if (shape == global::Kerf.Geometry.TransformForm.Scale)
                {
                    shape = TransformForm.Identity;
                }
                else if (shape == PointMirror)
                {
                    shape = global::Kerf.Geometry.TransformForm.Translation;
                }
                else
                {
                    shape = Composite;
                }
            }
            else
            {
                if (shape == TransformForm.Identity || shape == global::Kerf.Geometry.TransformForm.Rotation || shape == global::Kerf.Geometry.TransformForm.Scale)
                {
                }
                else if (shape == PointMirror)
                {
                    shape = global::Kerf.Geometry.TransformForm.Translation;
                }
                else
                {
                    shape = Composite;
                }
            }
        }
        else if (factor == -1)
        {
            if (shape == PointMirror || shape == AxisMirror)
            {
            }
            else if (shape == TransformForm.Identity || shape == global::Kerf.Geometry.TransformForm.Scale)
            {
                shape = PointMirror;
            }
            else
            {
                shape = Composite;
            }
        }
        else
        {
            if (shape == global::Kerf.Geometry.TransformForm.Scale)
            {
            }
            else if (shape == TransformForm.Identity || shape == global::Kerf.Geometry.TransformForm.Translation || shape == PointMirror)
            {
                shape = global::Kerf.Geometry.TransformForm.Scale;
            }
            else
            {
                shape = Composite;
            }
        }

        scale = factor;
        return new Transform2D(scale, shape, _matrix, _loc);
    }

    /// <summary>The transformation from a 2 by 3 matrix given row by row, the last column being the translation. The scale is the square root of the size of the 2 by 2 part's determinant, and that part is orthogonalised after dividing by it. It replaces this value rather than composing with it.</summary>
    /// <exception cref="ArgumentException">The 2 by 2 part is singular or not a similarity.</exception>
    public readonly Transform2D WithValues(double a11, double a12, double a13, double a21, double a22, double a23)
    {
        double scale = _scale;
        TransformForm shape = _shape;
        Matrix2x2 matrix = _matrix;
        Xy loc = _loc;
        Xy col1 = new(a11, a21);
        Xy col2 = new(a12, a22);
        Xy col3 = new(a13, a23);
        // compute the determinant
        Matrix2x2 m = new(col1, col2);
        double s = m.Determinant();
        Refusal.ArgumentIf(Math.Abs(s) < Constants.Resolution(), FailureKind.ConstructionError, "gp_Trsf2d::SetValues, null determinant");
        if (s > 0)
        {
            s = Math.Sqrt(s);
        }
        else
        {
            s = Math.Sqrt(-s);
        }

        m.Divide(s);

        scale = s;
        shape = Composite;

        matrix = m;
        try
        {
            matrix = Orthogonalized(matrix);
        }
        catch (FailureException failure)
        {
            throw Refusal.Argument(failure);
        }

        loc = col3;
        return new Transform2D(scale, shape, matrix, loc);
    }

    /// <summary>The matrix made orthogonal again (OCCT's <c>Orthogonalize</c>, which changed the transformation in place).</summary>
    private static Matrix2x2 Orthogonalized(Matrix2x2 tm)
    {
        Xy v1 = tm.Column(1);
        Xy v2 = tm.Column(2);

        v1.Normalize();

        v2 -= v1 * (v2.Dot(v1));
        v2.Normalize();

        tm.SetCols(v1, v2);

        v1 = tm.Row(1);
        v2 = tm.Row(2);

        v1.Normalize();

        v2 -= v1 * (v2.Dot(v1));
        v2.Normalize();

        tm.SetRows(v1, v2);
        return tm;
    }

    // Queries

    /// <summary>True when the determinant of the matrix is negative (the transformation mirrors).</summary>
    public readonly bool IsNegative => (_matrix.Determinant() < 0.0);

    /// <summary>The kind of transformation this is, which some algorithms use as a shortcut.</summary>
    public readonly TransformForm Form => _shape;

    /// <summary>The uniform scale: 1 for a rigid motion, and negative for a point or axis mirror.</summary>
    public readonly double ScaleFactor => _scale;

    internal readonly Xy TranslationXy() => _loc;

    /// <summary>The matrix multiplied by the scale factor.</summary>
    internal readonly Matrix2x2 VectorialPart
    {
        get
        {
            if (_scale == 1.0)
            {
                return _matrix;
            }

            Matrix2x2 m = _matrix;
            if (_shape == global::Kerf.Geometry.TransformForm.Scale || _shape == PointMirror)
            {
                m.SetDiagonal(_matrix.Value(1, 1) * _scale, _matrix.Value(2, 2) * _scale);
            }
            else
            {
                m.Multiply(_scale);
            }

            return m;
        }
    }

    /// <summary>The matrix without the scale factor.</summary>
    internal readonly Matrix2x2 RotationPart => _matrix;

    /// <summary>The angle of the rotation part, in (−180°, 180°].</summary>
    public readonly Angle RotationAngle => Angle.FromRadians(Math.Atan2(_matrix.Value(2, 1), _matrix.Value(1, 1)));

    /// <summary>The coefficient at a row (1 to 2) and column (1 to 3) of the 2x3 matrix, scale included.</summary>
    internal readonly double Value(int row, int col)
    {
        Refusal.RangeIf(row < 1 || row > 2 || col < 1 || col > 3, FailureKind.OutOfRange, " ");
        if (col < 3)
        {
            return _scale * _matrix.Value(row, col);
        }
        else
        {
            return _loc.Coord(row);
        }
    }

    /// <summary>The transformation that undoes this one.</summary>
    /// <exception cref="InvalidOperationException">The scale factor is within the resolution of zero.</exception>
    public readonly Transform2D Inverted()
    {
        double newScale = _scale;
        Matrix2x2 matrix = _matrix;
        Xy loc = _loc;
        //                                    -1
        //  X' = scale * R * X + T  =>  X = (R  / scale)  * ( X' - T)
        // A mirror through a point is its own inverse (OCCT 3270746444, after 8.0.1; decision 1778)
        if (_shape == TransformForm.Identity || _shape == PointMirror)
        {
        }
        else if (_shape == global::Kerf.Geometry.TransformForm.Translation)
        {
            loc.Reverse();
        }
        else if (_shape == global::Kerf.Geometry.TransformForm.Scale)
        {
            Refusal.StateIf(Math.Abs(newScale) <= Constants.Resolution(), FailureKind.ConstructionError, "gp_Trsf2d::Invert() - transformation has zero scale");
            newScale = 1.0 / newScale;
            loc.Multiply(-newScale);
        }
        else
        {
            Refusal.StateIf(Math.Abs(newScale) <= Constants.Resolution(), FailureKind.ConstructionError, "gp_Trsf2d::Invert() - transformation has zero scale");
            newScale = 1.0 / newScale;
            matrix.Transpose();
            loc.Multiply(matrix);
            loc.Multiply(-newScale);
        }
        return new Transform2D(newScale, _shape, matrix, loc);
    }

    /// <summary><c>this * theT</c>, which applies <paramref name="transform"/> first.</summary>
    public readonly Transform2D Multiplied(in Transform2D transform)
    {
        double scale = _scale;
        TransformForm shape = _shape;
        Matrix2x2 matrix = _matrix;
        Xy newLoc = _loc;
        if (transform._shape == TransformForm.Identity)
        {
        }
        else if (shape == TransformForm.Identity)
        {
            shape = transform._shape;
            scale = transform._scale;
            newLoc = transform._loc;
            matrix = transform._matrix;
        }
        else if (shape == global::Kerf.Geometry.TransformForm.Rotation && transform._shape == global::Kerf.Geometry.TransformForm.Rotation)
        {
            if (transform._loc.X() != 0.0 || transform._loc.Y() != 0.0)
            {
                newLoc.Add(transform._loc.Multiplied(matrix));
            }

            matrix.Multiply(transform._matrix);
        }
        else if (shape == global::Kerf.Geometry.TransformForm.Translation && transform._shape == global::Kerf.Geometry.TransformForm.Translation)
        {
            newLoc.Add(transform._loc);
        }
        else if (shape == global::Kerf.Geometry.TransformForm.Scale && transform._shape == global::Kerf.Geometry.TransformForm.Scale)
        {
            newLoc.Add(transform._loc.Multiplied(scale));
            scale = scale * transform._scale;
        }
        else if (shape == PointMirror && transform._shape == PointMirror)
        {
            scale = 1.0;
            shape = global::Kerf.Geometry.TransformForm.Translation;
            newLoc.Add(transform._loc.Reversed());
        }
        else if (shape == AxisMirror && transform._shape == AxisMirror)
        {
            shape = global::Kerf.Geometry.TransformForm.Rotation;
            Xy tloc = transform._loc;
            tloc.Multiply(matrix);
            tloc.Multiply(scale);
            scale = scale * transform._scale;
            newLoc.Add(tloc);
            matrix.Multiply(transform._matrix);
        }
        else if ((shape == Composite || shape == global::Kerf.Geometry.TransformForm.Rotation || shape == AxisMirror)
                 && transform._shape == global::Kerf.Geometry.TransformForm.Translation)
        {
            Xy tloc = transform._loc;
            tloc.Multiply(matrix);
            if (scale != 1.0)
            {
                tloc.Multiply(scale);
            }

            newLoc.Add(tloc);
        }
        else if ((shape == global::Kerf.Geometry.TransformForm.Scale || shape == PointMirror) && transform._shape == global::Kerf.Geometry.TransformForm.Translation)
        {
            Xy tloc = transform._loc;
            tloc.Multiply(scale);
            newLoc.Add(tloc);
        }
        else if (shape == global::Kerf.Geometry.TransformForm.Translation
                 && (transform._shape == Composite || transform._shape == global::Kerf.Geometry.TransformForm.Rotation || transform._shape == AxisMirror))
        {
            shape = Composite;
            scale = transform._scale;
            newLoc.Add(transform._loc);
            matrix = transform._matrix;
        }
        else if (shape == global::Kerf.Geometry.TransformForm.Translation && (transform._shape == global::Kerf.Geometry.TransformForm.Scale || transform._shape == PointMirror))
        {
            shape = transform._shape;
            newLoc.Add(transform._loc);
            scale = transform._scale;
        }
        else if ((shape == PointMirror || shape == global::Kerf.Geometry.TransformForm.Scale)
                 && (transform._shape == PointMirror || transform._shape == global::Kerf.Geometry.TransformForm.Scale))
        {
            shape = Composite;
            Xy tloc = transform._loc;
            tloc.Multiply(scale);
            newLoc.Add(tloc);
            scale = scale * transform._scale;
        }
        else if ((shape == Composite || shape == global::Kerf.Geometry.TransformForm.Rotation || shape == AxisMirror)
                 && (transform._shape == global::Kerf.Geometry.TransformForm.Scale || transform._shape == PointMirror))
        {
            shape = Composite;
            Xy tloc = transform._loc;
            tloc.Multiply(matrix);
            if (scale == 1.0)
            {
                scale = transform._scale;
            }
            else
            {
                tloc.Multiply(scale);
                scale = scale * transform._scale;
            }

            newLoc.Add(tloc);
        }
        else if ((transform._shape == Composite || transform._shape == global::Kerf.Geometry.TransformForm.Rotation || transform._shape == AxisMirror)
                 && (shape == global::Kerf.Geometry.TransformForm.Scale || shape == PointMirror))
        {
            shape = Composite;
            Xy tloc = transform._loc;
            tloc.Multiply(scale);
            scale = scale * transform._scale;
            newLoc.Add(tloc);
            matrix = transform._matrix;
        }
        else
        {
            shape = Composite;
            Xy tloc = transform._loc;
            tloc.Multiply(matrix);
            if (scale != 1.0)
            {
                tloc.Multiply(scale);
                scale = scale * transform._scale;
            }
            else
            {
                scale = transform._scale;
            }

            newLoc.Add(tloc);
            matrix.Multiply(transform._matrix);
        }
        return new Transform2D(scale, shape, matrix, newLoc);
    }

    /// <summary><c>theT * this</c>, which applies this transformation first.</summary>
    public readonly Transform2D PreMultiplied(in Transform2D transform)
    {
        double scale = _scale;
        TransformForm shape = _shape;
        Matrix2x2 matrix = _matrix;
        Xy loc = _loc;
        if (transform._shape == TransformForm.Identity)
        {
        }
        else if (shape == TransformForm.Identity)
        {
            shape = transform._shape;
            scale = transform._scale;
            loc = transform._loc;
            matrix = transform._matrix;
        }
        else if (shape == global::Kerf.Geometry.TransformForm.Rotation && transform._shape == global::Kerf.Geometry.TransformForm.Rotation)
        {
            loc.Multiply(transform._matrix);
            loc.Add(transform._loc);
            matrix.PreMultiply(transform._matrix);
        }
        else if (shape == global::Kerf.Geometry.TransformForm.Translation && transform._shape == global::Kerf.Geometry.TransformForm.Translation)
        {
            loc.Add(transform._loc);
        }
        else if (shape == global::Kerf.Geometry.TransformForm.Scale && transform._shape == global::Kerf.Geometry.TransformForm.Scale)
        {
            loc.Multiply(transform._scale);
            loc.Add(transform._loc);
            scale = scale * transform._scale;
        }
        else if (shape == PointMirror && transform._shape == PointMirror)
        {
            scale = 1.0;
            shape = global::Kerf.Geometry.TransformForm.Translation;
            loc.Reverse();
            loc.Add(transform._loc);
        }
        else if (shape == AxisMirror && transform._shape == AxisMirror)
        {
            shape = global::Kerf.Geometry.TransformForm.Rotation;
            loc.Multiply(transform._matrix);
            loc.Multiply(transform._scale);
            scale = scale * transform._scale;
            loc.Add(transform._loc);
            matrix.PreMultiply(transform._matrix);
        }
        else if ((shape == Composite || shape == global::Kerf.Geometry.TransformForm.Rotation || shape == AxisMirror)
                 && transform._shape == global::Kerf.Geometry.TransformForm.Translation)
        {
            loc.Add(transform._loc);
        }
        else if ((shape == global::Kerf.Geometry.TransformForm.Scale || shape == PointMirror) && transform._shape == global::Kerf.Geometry.TransformForm.Translation)
        {
            loc.Add(transform._loc);
        }
        else if (shape == global::Kerf.Geometry.TransformForm.Translation
                 && (transform._shape == Composite || transform._shape == global::Kerf.Geometry.TransformForm.Rotation || transform._shape == AxisMirror))
        {
            shape = Composite;
            matrix = transform._matrix;
            if (transform._scale == 1.0)
            {
                loc.Multiply(transform._matrix);
            }
            else
            {
                scale = transform._scale;
                loc.Multiply(matrix);
                loc.Multiply(scale);
            }

            loc.Add(transform._loc);
        }
        else if ((transform._shape == global::Kerf.Geometry.TransformForm.Scale || transform._shape == PointMirror) && shape == global::Kerf.Geometry.TransformForm.Translation)
        {
            loc.Multiply(transform._scale);
            loc.Add(transform._loc);
            scale = transform._scale;
            shape = transform._shape;
        }
        else if ((shape == PointMirror || shape == global::Kerf.Geometry.TransformForm.Scale)
                 && (transform._shape == PointMirror || transform._shape == global::Kerf.Geometry.TransformForm.Scale))
        {
            shape = Composite;
            loc.Multiply(transform._scale);
            loc.Add(transform._loc);
            scale = scale * transform._scale;
        }
        else if ((shape == Composite || shape == global::Kerf.Geometry.TransformForm.Rotation || shape == AxisMirror)
                 && (transform._shape == global::Kerf.Geometry.TransformForm.Scale || transform._shape == PointMirror))
        {
            shape = Composite;
            loc.Multiply(transform._scale);
            loc.Add(transform._loc);
            scale = scale * transform._scale;
        }
        else if ((transform._shape == Composite || transform._shape == global::Kerf.Geometry.TransformForm.Rotation || transform._shape == AxisMirror)
                 && (shape == global::Kerf.Geometry.TransformForm.Scale || shape == PointMirror))
        {
            shape = Composite;
            matrix = transform._matrix;
            if (transform._scale == 1.0)
            {
                loc.Multiply(transform._matrix);
            }
            else
            {
                loc.Multiply(matrix);
                loc.Multiply(transform._scale);
                scale = transform._scale * scale;
            }

            loc.Add(transform._loc);
        }
        else
        {
            shape = Composite;
            loc.Multiply(transform._matrix);
            if (transform._scale != 1.0)
            {
                loc.Multiply(transform._scale);
                scale = scale * transform._scale;
            }

            loc.Add(transform._loc);
            matrix.PreMultiply(transform._matrix);
        }
        return new Transform2D(scale, shape, matrix, loc);
    }

    /// <summary>This transformation composed with itself <paramref name="exponent"/> times: the identity for 0, and the inverse's powers for a negative <paramref name="exponent"/>.</summary>
    public readonly Transform2D Power(int exponent)
    {
        double newScale = _scale;
        TransformForm shape = _shape;
        Matrix2x2 matrix = _matrix;
        Xy loc = _loc;
        if (shape == TransformForm.Identity)
        {
        }
        else
        {
            if (exponent == 0)
            {
                newScale = 1.0;
                shape = TransformForm.Identity;
                matrix.SetIdentity();
                loc = new Xy(0.0, 0.0);
            }
            else if (exponent == 1)
            {
            }
            else if (exponent == -1)
            {
                (newScale, shape, matrix, loc) = new Transform2D(newScale, shape, matrix, loc).Inverted();
            }
            else
            {
                if (exponent < 0)
                {
                    (newScale, shape, matrix, loc) = new Transform2D(newScale, shape, matrix, loc).Inverted();
                }

                if (shape == global::Kerf.Geometry.TransformForm.Translation)
                {
                    int npower = exponent;
                    if (npower < 0)
                    {
                        npower = -npower;
                    }

                    npower--;
                    Xy temploc = loc;
                    for (;;)
                    {
                        if (IsOdd(npower))
                        {
                            loc.Add(temploc);
                        }

                        if (npower == 1)
                        {
                            break;
                        }

                        temploc.Add(temploc);
                        npower = npower / 2;
                    }
                }
                else if (shape == global::Kerf.Geometry.TransformForm.Scale)
                {
                    int npower = exponent;
                    if (npower < 0)
                    {
                        npower = -npower;
                    }

                    npower--;
                    Xy temploc = loc;
                    double tempscale = newScale;
                    for (;;)
                    {
                        if (IsOdd(npower))
                        {
                            loc.Add(temploc.Multiplied(newScale));
                            newScale = newScale * tempscale;
                        }

                        if (npower == 1)
                        {
                            break;
                        }

                        temploc.Add(temploc.Multiplied(tempscale));
                        tempscale = tempscale * tempscale;
                        npower = npower / 2;
                    }
                }
                else if (shape == global::Kerf.Geometry.TransformForm.Rotation)
                {
                    int npower = exponent;
                    if (npower < 0)
                    {
                        npower = -npower;
                    }

                    npower--;
                    Matrix2x2 tempmatrix = matrix;
                    if (loc.X() == 0.0 && loc.Y() == 0.0)
                    {
                        for (;;)
                        {
                            if (IsOdd(npower))
                            {
                                matrix.Multiply(tempmatrix);
                            }

                            if (npower == 1)
                            {
                                break;
                            }

                            tempmatrix.Multiply(tempmatrix);
                            npower = npower / 2;
                        }
                    }
                    else
                    {
                        Xy temploc = loc;
                        for (;;)
                        {
                            if (IsOdd(npower))
                            {
                                loc.Add(temploc.Multiplied(matrix));
                                matrix.Multiply(tempmatrix);
                            }

                            if (npower == 1)
                            {
                                break;
                            }

                            temploc.Add(temploc.Multiplied(tempmatrix));
                            tempmatrix.Multiply(tempmatrix);
                            npower = npower / 2;
                        }
                    }
                }
                else if (shape == PointMirror || shape == AxisMirror)
                {
                    if (IsEven(exponent))
                    {
                        shape = TransformForm.Identity;
                        newScale = 1.0;
                        matrix.SetIdentity();
                        loc.SetCoord(0.0, 0.0);
                    }
                }
                else
                {
                    shape = Composite;
                    int npower = exponent;
                    if (npower < 0)
                    {
                        npower = -npower;
                    }

                    npower--;
                    Xy temploc = loc;
                    double tempscale = newScale;
                    Matrix2x2 tempmatrix = matrix;
                    for (;;)
                    {
                        if (IsOdd(npower))
                        {
                            loc.Add((temploc.Multiplied(matrix)).Multiplied(newScale));
                            newScale = newScale * tempscale;
                            matrix.Multiply(tempmatrix);
                        }

                        if (npower == 1)
                        {
                            break;
                        }

                        // the square's translation takes the scale before it is squared (decision 1485)
                        temploc.Add((temploc.Multiplied(tempmatrix)).Multiplied(tempscale));
                        tempscale = tempscale * tempscale;
                        tempmatrix.Multiply(tempmatrix);
                        npower = npower / 2;
                    }
                }
            }
        }
        return new Transform2D(newScale, shape, matrix, loc);
    }

    internal readonly void Transforms(ref double x, ref double y)
    {
        Xy doublet = new(x, y);
        doublet.Multiply(_matrix);
        if (_scale != 1.0)
        {
            doublet.Multiply(_scale);
        }

        doublet.Add(_loc);
        doublet.Coord(out x, out y);
    }

    internal readonly void Transforms(ref Xy coord)
    {
        coord.Multiply(_matrix);
        if (_scale != 1.0)
        {
            coord.Multiply(_scale);
        }

        coord.Add(_loc);
    }

    /// <summary>The coordinates transformed: the non-ref form of <see cref="Transforms(ref Xy)"/>.</summary>
    internal readonly Xy Transformed(in Xy coord)
    {
        Xy aCoord = coord;
        Transforms(ref aCoord);
        return aCoord;
    }

    /// <summary>The composition: <paramref name="right"/> is applied first, then <paramref name="left"/>.</summary>
    public static Transform2D operator *(in Transform2D left, in Transform2D right) => left.Multiplied(right);

    /// <summary>True when every component is exactly equal: no tolerance is applied.</summary>
    public readonly bool Equals(Transform2D other)
        => _scale.Equals(other._scale) && _shape == other._shape && _matrix.Equals(other._matrix) && _loc.Equals(other._loc);

    /// <summary>True when <paramref name="obj"/> is a <see cref="Transform2D"/> exactly equal to this one.</summary>
    public override readonly bool Equals(object? obj) => obj is Transform2D other && Equals(other);

    /// <summary>A hash consistent with exact equality, so values that differ only by rounding hash differently.</summary>
    public override readonly int GetHashCode() => HashCode.Combine(_scale, _shape, _matrix, _loc);

    /// <summary>Exact equality: no tolerance is applied.</summary>
    public static bool operator ==(in Transform2D left, in Transform2D right) => left.Equals(right);

    /// <summary>Exact inequality: no tolerance is applied.</summary>
    public static bool operator !=(in Transform2D left, in Transform2D right) => !left.Equals(right);

    /// <summary>A readable form for logs and the debugger, not a format to parse.</summary>
    public override readonly string ToString() => $"Transform2D({_shape}, scale {_scale}, {_matrix}, {_loc})";
}
