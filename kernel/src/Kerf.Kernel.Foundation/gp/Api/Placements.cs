// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).
//
// Unit 10L1: the public surface the axes, frames and transforms add to OCCT's (docs/api/geometry.md). The constants are
// gp's (gp::OX(), gp::XOY()…) as static properties of their types.

using System.Numerics;

namespace Kerf.Geometry;

public readonly partial struct Axis3D : IGeometry
{
    /// <summary>The X axis: through the origin, along (1, 0, 0).</summary>
    public static Axis3D XAxis => new(Direction3D.D.X);

    /// <summary>The Y axis: through the origin, along (0, 1, 0).</summary>
    public static Axis3D YAxis => new(Direction3D.D.Y);

    /// <summary>The Z axis: through the origin, along (0, 0, 1).</summary>
    public static Axis3D ZAxis => new(Direction3D.D.Z);
}

public readonly partial struct Axis2D
{
    /// <summary>The X axis: through the origin, along (1, 0).</summary>
    public static Axis2D XAxis => new(Direction2D.D.X);

    /// <summary>The Y axis: through the origin, along (0, 1).</summary>
    public static Axis2D YAxis => new(Direction2D.D.Y);
}

public readonly partial struct Frame3D : IGeometry
{
    // The presets (unit R2, decision 45003): the six axis pairs and the four views with no axis-pair twin. Each is one
    // name for one frame (Top is XY, Front XZ, Right YZ; World was XY). Their components are exact: +0, never -0.

    /// <summary>The XY plane's frame: at the origin, X direction X, Y direction Y, normal Z (gp::XOY()).</summary>
    public static Frame3D XY => new(Direction3D.D.Z);

    /// <summary>The YZ plane's frame: at the origin, X direction Y, Y direction Z, normal X (gp::YOZ()).</summary>
    public static Frame3D YZ => new(Direction3D.D.X);

    /// <summary>The ZX plane's frame: at the origin, X direction Z, Y direction X, normal Y (gp::ZOX()).</summary>
    public static Frame3D ZX => new(Direction3D.D.Y);

    /// <summary>The XZ plane's frame, the front view: at the origin, X direction X, Y direction Z, normal -Y.</summary>
    public static Frame3D XZ => new(new Point3D(), Direction3D.D.NY, Direction3D.D.X);

    /// <summary>The YX plane's frame: at the origin, X direction Y, Y direction X, normal -Z.</summary>
    public static Frame3D YX => new(new Point3D(), Direction3D.D.NZ, Direction3D.D.Y);

    /// <summary>The ZY plane's frame: at the origin, X direction Z, Y direction Y, normal -X.</summary>
    public static Frame3D ZY => new(new Point3D(), Direction3D.D.NX, Direction3D.D.Z);

    /// <summary>The back view's frame: at the origin, X direction -X, Y direction Z, normal Y.</summary>
    public static Frame3D Back => new(new Point3D(), Direction3D.D.Y, Direction3D.D.NX);

    /// <summary>The left view's frame: at the origin, X direction -Y, Y direction Z, normal -X.</summary>
    public static Frame3D Left => new(new Point3D(), Direction3D.D.NX, Direction3D.D.NY);

    /// <summary>The bottom view's frame: at the origin, X direction X, Y direction -Y, normal -Z.</summary>
    public static Frame3D Bottom => new(new Point3D(), Direction3D.D.NZ, Direction3D.D.X);

    /// <summary>The isometric view's frame: at the origin, X direction (1, 1, 0)/√2, normal (1, -1, 1)/√3, Y direction
    /// (-1, 1, 2)/√6.</summary>
    public static Frame3D Isometric => new(new Point3D(),
        new Direction3D(new Vector3D(1 / Math.Sqrt(3), -1 / Math.Sqrt(3), 1 / Math.Sqrt(3)).Normalized().Normalized()),
        new Direction3D(new Vector3D(1 / Math.Sqrt(2), 1 / Math.Sqrt(2), 0).Normalized().Normalized()));
}

public readonly partial struct Frame2D
{
    /// <summary>The world frame: at the origin, X direction (1, 0), Y direction (0, 1).</summary>
    public static Frame2D World => new();
}

public readonly partial struct CoordinateSystem
{
    /// <summary>The world coordinate system: at the origin, main direction Z, X direction X.</summary>
    public static CoordinateSystem World => new();
}

public readonly partial struct Transform3D
{
    /// <summary>The identity transformation. <c>default(Transform3D)</c> is not valid: start from this.</summary>
    public static Transform3D Identity => new();

    /// <summary>The translation part: where the transformation takes the origin.</summary>
    public Vector3D TranslationPart => new(_loc);

    /// <summary>A rotation given by Euler angles, in the order <paramref name="sequence"/> names.</summary>
    public static Transform3D Rotation(EulerSequence sequence, Angle alpha, Angle beta, Angle gamma)
        => Rotation(sequence, alpha.Radians, beta.Radians, gamma.Radians);

    /// <summary>A rotation given by Euler angles, in radians, in the order <paramref name="sequence"/> names.</summary>
    internal static Transform3D Rotation(EulerSequence sequence, double alpha, double beta, double gamma)
        => Rotation(Kerf.Engine.Geometry.Quaternion3.FromEulerAngles(sequence, alpha, beta, gamma));

    /// <summary>The rotation part's Euler angles, in the order <paramref name="sequence"/> names.</summary>
    public (Angle Alpha, Angle Beta, Angle Gamma) ToEulerAngles(EulerSequence sequence)
    {
        GetRotation().GetEulerAngles(sequence, out double alpha, out double beta, out double gamma);
        return (Angle.FromRadians(alpha), Angle.FromRadians(beta), Angle.FromRadians(gamma));
    }

    /// <summary>The rotation part as a unit quaternion (OCCT's <c>gp_Quaternion</c> of the matrix).</summary>
    public (double X, double Y, double Z, double W) ToQuaternion()
    {
        Kerf.Engine.Geometry.Quaternion3 q = GetRotation();
        return (q.X(), q.Y(), q.Z(), q.W());
    }

    /// <summary>The rotation part alone, about the origin: this transformation's quaternion as a rotation, without
    /// its translation or scale.</summary>
    public Transform3D ToRotation() => Rotation(GetRotation());

    /// <summary>The transformation as a single-precision 4×4 matrix, for viewers (row vectors, as System.Numerics).</summary>
    public Matrix4x4 ToMatrix4x4()
    {
        Span<double> m = stackalloc double[16];
        GetMat4(m);
        // GetMat4 is OCCT's: column vectors, row by row. System.Numerics multiplies row vectors: the transpose
        return new Matrix4x4((float)m[0], (float)m[4], (float)m[8], (float)m[12],
                             (float)m[1], (float)m[5], (float)m[9], (float)m[13],
                             (float)m[2], (float)m[6], (float)m[10], (float)m[14],
                             (float)m[3], (float)m[7], (float)m[11], (float)m[15]);
    }

    /// <summary>The point transformed.</summary>
    public static Point3D operator *(in Transform3D transform, in Point3D point) => point.Transformed(transform);

    /// <summary>The vector transformed (the translation doesn't apply).</summary>
    public static Vector3D operator *(in Transform3D transform, in Vector3D vector) => vector.Transformed(transform);

    /// <summary>The direction transformed (the translation and the scale don't apply).</summary>
    public static Direction3D operator *(in Transform3D transform, in Direction3D direction) => direction.Transformed(transform);
}

public readonly partial struct Transform2D
{
    /// <summary>The identity transformation. <c>default(Transform2D)</c> is not valid: start from this.</summary>
    public static Transform2D Identity => new();

    /// <summary>The translation part: where the transformation takes the origin.</summary>
    public Vector2D TranslationPart => new(TranslationXy());

    /// <summary>The point transformed.</summary>
    public static Point2D operator *(in Transform2D transform, in Point2D point) => point.Transformed(transform);

    /// <summary>The vector transformed (the translation doesn't apply).</summary>
    public static Vector2D operator *(in Transform2D transform, in Vector2D vector) => vector.Transformed(transform);

    /// <summary>The direction transformed (the translation and the scale don't apply).</summary>
    public static Direction2D operator *(in Transform2D transform, in Direction2D direction) => direction.Transformed(transform);
}

public readonly partial struct GeneralTransform3D
{
    /// <summary>The translation part: where the transformation takes the origin.</summary>
    public Vector3D TranslationPart => new(TranslationXyz());

    /// <summary>The point transformed: the matrix, then the translation, applied to its coordinates (OCCT's
    /// <c>gp_GTrsf::Transforms</c>), so any affine transformation applies, not only a similarity.</summary>
    public static Point3D operator *(in GeneralTransform3D transform, in Point3D point) => new(transform.Transformed(point.XYZ()));
}

public readonly partial struct GeneralTransform2D
{
    /// <summary>The translation part: where the transformation takes the origin.</summary>
    public Vector2D TranslationPart => new(TranslationXy());
}
