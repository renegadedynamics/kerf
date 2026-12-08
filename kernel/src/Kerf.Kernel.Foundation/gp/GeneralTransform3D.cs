// Port of: src/FoundationClasses/TKMath/gp/gp_GTrsf.hxx
// Port of: src/FoundationClasses/TKMath/gp/gp_GTrsf.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using static Kerf.Geometry.TransformForm;

namespace Kerf.Geometry;

/// <summary>
/// A general transformation in 3D space: an affine map <c>P' = matrix * P + loc</c> whose vectorial part may be
/// any 3x3 matrix (affinities, non-uniform scales, ...). When <see cref="Form"/> is not <see cref="TransformForm.Other"/>, the
/// transformation is a <see cref="Transform3D"/> and its scale factor is kept apart from the matrix.
/// </summary>
/// <remarks><c>new GeneralTransform3D()</c> is the identity, as in OCCT; <c>default(GeneralTransform3D)</c> is not valid.</remarks>
public readonly partial struct GeneralTransform3D : IEquatable<GeneralTransform3D>
{
    private readonly Matrix3x3 _matrix;
    private readonly Xyz _loc;
    private readonly TransformForm _shape;
    private readonly double _scale;

    /// <summary>A value of the fields as they are (unit 10G: the returning forms build their results with it).</summary>
    private GeneralTransform3D(in Matrix3x3 matrix, in Xyz loc, TransformForm shape, double scale)
    {
        _matrix = matrix;
        _loc = loc;
        _shape = shape;
        _scale = scale;
    }

    /// <summary>The fields, for the returning forms that take a whole value back.</summary>
    private void Deconstruct(out Matrix3x3 matrix, out Xyz loc, out TransformForm shape, out double scale)
    {
        matrix = _matrix;
        loc = _loc;
        shape = _shape;
        scale = _scale;
    }

    /// <summary>The identity.</summary>
    public GeneralTransform3D()
    {
        _loc = new Xyz(0.0, 0.0, 0.0);
        _shape = Identity;
        _scale = 1.0;
        _matrix = new Matrix3x3();
        _matrix = _matrix.WithScale(1.0);
    }

    /// <summary>The same transformation as <paramref name="transform"/>.</summary>
    public GeneralTransform3D(in Transform3D transform)
    {
        _shape = transform.Form;
        _matrix = transform._matrix;
        _loc = transform.TranslationXyz();
        _scale = transform.ScaleFactor;
    }

    /// <summary>The transformation with vectorial part <paramref name="m"/> and translation part <paramref name="v"/>.</summary>
    internal GeneralTransform3D(in Matrix3x3 m, in Xyz v)
    {
        _matrix = m;
        _loc = v;
        _shape = Other;
        _scale = 0.0;
    }

    // Static factories: a new transformation with one of OCCT's Set methods applied

    /// <summary>The affinity of ratio <paramref name="ratio"/> about an axis.</summary>
    public static GeneralTransform3D ScaleAlong(in Axis3D axis, double ratio) => new GeneralTransform3D().WithScaleAlong(axis, ratio);

    /// <summary>The affinity of ratio <paramref name="ratio"/> about a plane.</summary>
    public static GeneralTransform3D ScaleAlong(in Frame3D frame, double ratio) => new GeneralTransform3D().WithScaleAlong(frame, ratio);

    /// <summary>The transformation from a 4x4 matrix given row by row (16 values; the last row is ignored).</summary>
    public static GeneralTransform3D FromMatrix4x4(ReadOnlySpan<double> matrix) => new GeneralTransform3D().WithMatrix4x4(matrix);

    // Copies

    /// <summary>The affinity that multiplies distances from <paramref name="axis"/> by <paramref name="ratio"/>, not a uniform scale. It replaces this value rather than composing with it.</summary>
    public readonly GeneralTransform3D WithScaleAlong(in Axis3D axis, double ratio)
    {
        Matrix3x3 matrix = _matrix;
        Xyz loc = _loc;
        TransformForm shape = _shape;
        double scale = _scale;
        shape = Other;
        scale = 0.0;
        matrix = matrix.WithDot(axis.Direction.XYZ());
        matrix = matrix.Multiplied(1.0 - ratio);
        matrix = matrix.WithDiagonal(matrix.Value(1, 1) + ratio,
                           matrix.Value(2, 2) + ratio,
                           matrix.Value(3, 3) + ratio);
        loc = axis.Origin.XYZ();
        loc.Reverse();
        loc.Multiply(matrix);
        loc.Add(axis.Origin.XYZ());
        return new GeneralTransform3D(matrix, loc, shape, scale);
    }

    /// <summary>The affinity that multiplies distances from the XY plane of <paramref name="frame"/> by <paramref name="ratio"/>, not a uniform scale. It replaces this value rather than composing with it.</summary>
    public readonly GeneralTransform3D WithScaleAlong(in Frame3D frame, double ratio)
    {
        Matrix3x3 matrix = _matrix;
        Xyz loc = _loc;
        TransformForm shape = _shape;
        double scale = _scale;
        shape = Other;
        scale = 0.0;
        matrix = matrix.WithDot(frame.ZDirection.XYZ());
        matrix = matrix.Multiplied(ratio - 1.0);
        loc = frame.Origin.XYZ();
        loc.Reverse();
        loc.Multiply(matrix);
        matrix = matrix.WithDiagonal(matrix.Value(1, 1) + 1.0, matrix.Value(2, 2) + 1.0, matrix.Value(3, 3) + 1.0);
        return new GeneralTransform3D(matrix, loc, shape, scale);
    }

    /// <summary>A copy with one coefficient of the 3x4 matrix replaced (row 1 to 3, column 1 to 4).</summary>
    internal readonly GeneralTransform3D WithValue(int row, int col, double value)
    {
        Matrix3x3 matrix = _matrix;
        Xyz loc = _loc;
        TransformForm shape = _shape;
        double scale = _scale;
        Refusal.RangeIf(row < 1 || row > 3 || col < 1 || col > 4, FailureKind.OutOfRange, " ");
        if (col == 4)
        {
            loc.SetCoord(row, value);
            if (shape == Identity)
            {
                shape = Translation;
            }

            return new GeneralTransform3D(matrix, loc, shape, scale);
        }
        else
        {
            if (!(shape == Other) && !(scale == 1.0))
            {
                matrix = matrix.Multiplied(scale);
            }

            matrix = matrix.WithValue(row, col, value);
            shape = Other;
            scale = 0.0;
            return new GeneralTransform3D(matrix, loc, shape, scale);
        }
    }

    /// <summary>A copy with this 3 by 3 part, keeping the translation. <see cref="Form"/> becomes <see cref="TransformForm.Other"/>.</summary>
    public readonly GeneralTransform3D WithLinearPart(in Matrix3x3 matrix)
    {
        Matrix3x3 newMatrix = _matrix;
        TransformForm shape = _shape;
        double scale = _scale;
        newMatrix = matrix;
        shape = Other;
        scale = 0.0;
        return new GeneralTransform3D(newMatrix, _loc, shape, scale);
    }

    internal readonly GeneralTransform3D WithTranslationPart(in Xyz coord)
    {
        Xyz loc = _loc;
        TransformForm shape = _shape;
        loc = coord;
        if (Form == Composite || Form == Other || Form == Translation)
        {
        }
        else if (Form == Identity)
        {
            shape = Translation;
        }
        else
        {
            shape = Composite;
        }
        return new GeneralTransform3D(_matrix, loc, shape, _scale);
    }

    /// <summary>The same transformation as <paramref name="transform"/>. It replaces this value rather than composing with it.</summary>
    public readonly GeneralTransform3D WithTransform(in Transform3D transform) => new(transform);

    /// <summary>A copy whose form is recomputed from its matrix (OCCT's <c>SetForm</c>).</summary>
    internal readonly GeneralTransform3D WithForm()
    {
        TransformForm shape = _shape;
        double tol = 1.0e-12; // Precision::Angular();
        //
        // don t trust the initial values !
        //
        Matrix3x3 m = _matrix;
        double s = m.Determinant;

        if (Math.Abs(s) < Constants.Resolution())
        {
            throw Refusal.State(new ConstructionErrorException("gp_GTrsf::SetForm, null determinant"));
        }

        if (s > 0)
        {
            s = Math.Pow(s, 1.0 / 3.0);
        }
        else
        {
            s = -Math.Pow(-s, 1.0 / 3.0);
        }

        m = m.Divided(s);

        // check if the matrix is an uniform matrix
        // the transposition should be the invert.
        Matrix3x3 tm = m;
        tm = tm.Transposed();
        tm = tm.Multiplied(m);
        Matrix3x3 identity = new Matrix3x3().WithIdentity();
        tm = tm.Subtracted(identity);
        if (shape == Other)
        {
            shape = Composite;
        }

        for (int i = 1; i <= 3; i++)
        {
            for (int j = 1; j <= 3; j++)
            {
                if (Math.Abs(tm.Value(i, j)) > tol)
                {
                    shape = Other;
                    return new GeneralTransform3D(_matrix, _loc, shape, _scale);
                }
            }
        }
        return new GeneralTransform3D(_matrix, _loc, shape, _scale);
    }

    /// <summary>The transformation from a 4 by 4 matrix given row by row: the last row is ignored. It replaces this value rather than composing with it.</summary>
    /// <exception cref="ArgumentException"><paramref name="matrix"/> has fewer than 16 values.</exception>
    public readonly GeneralTransform3D WithMatrix4x4(ReadOnlySpan<double> matrix)
    {
        Matrix3x3 newMatrix = _matrix;
        Xyz loc = _loc;
        TransformForm shape = _shape;
        double scale = _scale;
        if (matrix.Length < 16)
        {
            throw new KernelArgumentException("A 4x4 matrix needs 16 elements.", nameof(matrix));
        }

        shape = Other;
        scale = 0.0;
        newMatrix = newMatrix.WithValue(1, 1, matrix[0]);
        newMatrix = newMatrix.WithValue(1, 2, matrix[1]);
        newMatrix = newMatrix.WithValue(1, 3, matrix[2]);
        newMatrix = newMatrix.WithValue(2, 1, matrix[4]);
        newMatrix = newMatrix.WithValue(2, 2, matrix[5]);
        newMatrix = newMatrix.WithValue(2, 3, matrix[6]);
        newMatrix = newMatrix.WithValue(3, 1, matrix[8]);
        newMatrix = newMatrix.WithValue(3, 2, matrix[9]);
        newMatrix = newMatrix.WithValue(3, 3, matrix[10]);
        loc.SetCoord(matrix[3], matrix[7], matrix[11]);
        return new GeneralTransform3D(newMatrix, loc, shape, scale);
    }

    // Queries

    /// <summary>True when the determinant of the vectorial part is negative.</summary>
    public readonly bool IsNegative => _matrix.Determinant < 0.0;

    /// <summary>True when the vectorial part is singular, so the transformation cannot be inverted.</summary>
    public readonly bool IsSingular => _matrix.IsSingular;

    /// <summary><see cref="TransformForm.Other"/> unless this is really a <see cref="Transform3D"/>, as the kind of that.</summary>
    public readonly TransformForm Form => _shape;

    internal readonly Xyz TranslationXyz() => _loc;

    /// <summary>The 3x3 vectorial part, without the scale factor of a non-<see cref="TransformForm.Other"/> form.</summary>
    public readonly Matrix3x3 LinearPart => _matrix;

    /// <summary>The coefficient at a row (1 to 3) and column (1 to 4) of the 3x4 matrix, scale included.</summary>
    internal readonly double Value(int row, int col)
    {
        Refusal.RangeIf(row < 1 || row > 3 || col < 1 || col > 4, FailureKind.OutOfRange, " ");
        if (col == 4)
        {
            return _loc.Coord(row);
        }

        if (_shape == Other)
        {
            return _matrix.Value(row, col);
        }

        return _scale * _matrix.Value(row, col);
    }

    /// <summary>An element of the 3 by 4 matrix, scale included: rows run from 1 to 3 and columns from 1 to 4, the fourth being the translation.</summary>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="row"/> or <paramref name="column"/> is out of range.</exception>
    public readonly double this[int row, int column] => Value(row, column);

    /// <summary>The transformation that undoes this one.</summary>
    /// <exception cref="InvalidOperationException">The 3 by 3 part is singular.</exception>
    public readonly GeneralTransform3D Inverted()
    {
        Matrix3x3 matrix = _matrix;
        Xyz loc = _loc;
        TransformForm shape = _shape;
        double scale = _scale;
        if (shape == Other)
        {
            matrix = matrix.Inverted();
            loc.Multiply(matrix);
            loc.Reverse();
        }
        else
        {
            Transform3D t = ToTransform();
            t = t.Inverted();
            (matrix, loc, shape, scale) = new GeneralTransform3D(matrix, loc, shape, scale).WithTransform(t);
        }
        return new GeneralTransform3D(matrix, loc, shape, scale);
    }

    /// <summary><c>this * theT</c>, which applies <paramref name="transform"/> first.</summary>
    public readonly GeneralTransform3D Multiplied(in GeneralTransform3D transform)
    {
        Matrix3x3 matrix = _matrix;
        Xyz loc = _loc;
        TransformForm shape = _shape;
        double scale = _scale;
        if (Form == Other || transform.Form == Other)
        {
            shape = Other;
            loc.Add(transform._loc.Multiplied(matrix));
            matrix = matrix.Multiplied(transform._matrix);
        }
        else
        {
            Transform3D t1 = ToTransform();
            Transform3D t2 = transform.ToTransform();
            t1 = t1.Multiplied(t2);
            matrix = t1._matrix;
            loc = t1._loc;
            scale = t1._scale;
            shape = t1._shape;
        }
        return new GeneralTransform3D(matrix, loc, shape, scale);
    }

    /// <summary><c>theT * this</c>, which applies this transformation first.</summary>
    public readonly GeneralTransform3D PreMultiplied(in GeneralTransform3D transform)
    {
        Matrix3x3 matrix = _matrix;
        Xyz loc = _loc;
        TransformForm shape = _shape;
        double scale = _scale;
        if (Form == Other || transform.Form == Other)
        {
            shape = Other;
            loc.Multiply(transform._matrix);
            loc.Add(transform._loc);
            matrix = matrix.PreMultiplied(transform._matrix);
        }
        else
        {
            Transform3D t1 = ToTransform();
            Transform3D t2 = transform.ToTransform();
            t1 = t1.PreMultiplied(t2);
            matrix = t1._matrix;
            loc = t1._loc;
            scale = t1._scale;
            shape = t1._shape;
        }
        return new GeneralTransform3D(matrix, loc, shape, scale);
    }

    /// <summary>This transformation composed with itself <paramref name="exponent"/> times: the identity for 0, and the inverse's powers for a negative <paramref name="exponent"/>.</summary>
    public readonly GeneralTransform3D Power(int exponent)
    {
        Matrix3x3 matrix = _matrix;
        Xyz loc = _loc;
        TransformForm shape = _shape;
        double scale = _scale;
        if (exponent == 0)
        {
            scale = 1.0;
            shape = Identity;
            matrix = matrix.WithIdentity();
            loc = new Xyz(0.0, 0.0, 0.0);
        }
        else if (exponent == 1)
        {
        }
        else if (exponent == -1)
        {
            (matrix, loc, shape, scale) = new GeneralTransform3D(matrix, loc, shape, scale).Inverted();
        }
        else
        {
            if (shape == Other)
            {
                if (exponent < 0)
                {
                    (matrix, loc, shape, scale) = new GeneralTransform3D(matrix, loc, shape, scale).Inverted();
                }

                int npower = Math.Abs(exponent) - 1;
                Xyz temploc = loc;
                Matrix3x3 tempmatrix = matrix;
                for (;;)
                {
                    if (IsOdd(npower))
                    {
                        loc.Add(temploc.Multiplied(matrix));
                        matrix = matrix.Multiplied(tempmatrix);
                    }

                    if (npower == 1)
                    {
                        break;
                    }

                    temploc.Add(temploc.Multiplied(tempmatrix));
                    tempmatrix = tempmatrix.Multiplied(tempmatrix);
                    npower = npower / 2;
                }
            }
            else
            {
                Transform3D t = ToTransform();
                t = t.Power(exponent);
                (matrix, loc, shape, scale) = new GeneralTransform3D(matrix, loc, shape, scale).WithTransform(t);
            }
        }
        return new GeneralTransform3D(matrix, loc, shape, scale);
    }

    internal readonly void Transforms(ref Xyz coord)
    {
        coord.Multiply(_matrix);
        if (!(_shape == Other) && !(_scale == 1.0))
        {
            coord.Multiply(_scale);
        }

        coord.Add(_loc);
    }

    internal readonly void Transforms(ref double x, ref double y, ref double z)
    {
        Xyz triplet = new(x, y, z);
        triplet.Multiply(_matrix);
        if (!(_shape == Other) && !(_scale == 1.0))
        {
            triplet.Multiply(_scale);
        }

        triplet.Add(_loc);
        triplet.Coord(out x, out y, out z);
    }

    /// <summary>The coordinates transformed: the non-ref form of <see cref="Transforms(ref Xyz)"/>.</summary>
    internal readonly Xyz Transformed(in Xyz coord)
    {
        Xyz aCoord = coord;
        Transforms(ref aCoord);
        return aCoord;
    }

    /// <summary>This transformation as a <see cref="Transform3D"/>.</summary>
    /// <remarks>A matrix given as it is has the form <see cref="TransformForm.Other"/>, whatever it holds, so a rotation and a
    /// uniform scale from a 4 by 4 matrix are recognised from its values, where OCCT refuses them (#1355, decision 1931).</remarks>
    /// <exception cref="InvalidOperationException">The matrix isn't a rotation and a uniform scale.</exception>
    public readonly Transform3D ToTransform()
    {
        if (Form != Other)
        {
            return new Transform3D(_scale, _shape, _matrix, _loc);
        }

        double determinant = _matrix.Determinant;
        if (Math.Abs(determinant) >= Constants.Resolution())
        {
            double scale = Math.Sign(determinant) * Math.Pow(Math.Abs(determinant), 1.0 / 3.0);
            Matrix3x3 rotation = _matrix.Divided(scale);
            Matrix3x3 product = rotation.Transposed().Multiplied(rotation).Subtracted(new Matrix3x3().WithIdentity());
            bool orthogonal = true;
            for (int i = 1; i <= 3; i++)
            {
                for (int j = 1; j <= 3; j++)
                {
                    orthogonal &= Math.Abs(product.Value(i, j)) <= 1.0e-12;
                }
            }

            if (orthogonal)
            {
                return new Transform3D(scale, Composite, rotation, _loc);
            }
        }

        throw Refusal.State(new ConstructionErrorException("gp_GTrsf::Trsf() - non-orthogonal GTrsf"));
    }

    /// <summary>The 4x4 matrix, row by row, as OCCT's <c>GetMat4</c>.</summary>
    public readonly void CopyMatrix4x4To(Span<double> matrix)
    {
        if (matrix.Length < 16)
        {
            throw new KernelArgumentException("A 4x4 matrix needs 16 elements.", nameof(matrix));
        }

        if (_shape == Identity)
        {
            matrix[..16].Clear();
            matrix[0] = matrix[5] = matrix[10] = matrix[15] = 1.0;
            return;
        }

        for (int row = 1; row <= 3; row++)
        {
            for (int col = 1; col <= 4; col++)
            {
                matrix[(row - 1) * 4 + (col - 1)] = Value(row, col);
            }
        }

        matrix[12] = 0.0;
        matrix[13] = 0.0;
        matrix[14] = 0.0;
        matrix[15] = 1.0;
    }

    /// <summary>The composition: <paramref name="right"/> is applied first, then <paramref name="left"/>.</summary>
    public static GeneralTransform3D operator *(in GeneralTransform3D left, in GeneralTransform3D right) => left.Multiplied(right);

    /// <summary>True when every component is exactly equal: no tolerance is applied.</summary>
    public readonly bool Equals(GeneralTransform3D other)
        => _matrix.Equals(other._matrix) && _loc.Equals(other._loc) && _shape == other._shape && _scale.Equals(other._scale);

    /// <summary>True when <paramref name="obj"/> is a <see cref="GeneralTransform3D"/> exactly equal to this one.</summary>
    public override readonly bool Equals(object? obj) => obj is GeneralTransform3D other && Equals(other);

    /// <summary>A hash consistent with exact equality, so values that differ only by rounding hash differently.</summary>
    public override readonly int GetHashCode() => HashCode.Combine(_matrix, _loc, _shape, _scale);

    /// <summary>Exact equality: no tolerance is applied.</summary>
    public static bool operator ==(in GeneralTransform3D left, in GeneralTransform3D right) => left.Equals(right);

    /// <summary>Exact inequality: no tolerance is applied.</summary>
    public static bool operator !=(in GeneralTransform3D left, in GeneralTransform3D right) => !left.Equals(right);

    /// <summary>A readable form for logs and the debugger, not a format to parse.</summary>
    public override readonly string ToString() => $"GeneralTransform3D({_shape}, scale {_scale}, {_matrix}, {_loc})";
}
