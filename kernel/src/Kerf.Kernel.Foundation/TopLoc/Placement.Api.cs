// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).
//
// Unit R2 (decision 45001): the placement a script writes. Kerf.Modeling's Location, Translation and Rotation merged into
// Placement, which keeps the datum identity Location wrapped: shapes moved by one placement stay the same shape
// (Shape.IsSame). Each factory builds the transformation as Location's constructor did, so the bits are the same.

using Kerf.Geometry;

namespace Kerf.Topology;

public readonly partial struct Placement : IGeometry
{
    /// <summary>The identity: no translation or rotation, and no datum. <c>default(Placement)</c> and
    /// <c>new Placement()</c> are the same value.</summary>
    public static Placement Identity => new();

    /// <summary>A translation by (<paramref name="x"/>, <paramref name="y"/>, <paramref name="z"/>), as a new datum. With
    /// <c>using static Kerf.Topology.Placement;</c> a script writes <c>Translation(0, 0, 7) * part</c>.</summary>
    public static Placement Translation(double x = 0, double y = 0, double z = 0) => At(new Point3D(x, y, z));

    /// <summary>A translation by <paramref name="offset"/>, as a new datum.</summary>
    public static Placement Translation(in Vector3D offset) => At(new Point3D(offset.X, offset.Y, offset.Z));

    /// <summary>A rotation about the origin by Euler angles applied in <paramref name="sequence"/> (by default
    /// intrinsic X, then Y, then Z), as a new datum. An angle left out is zero.</summary>
    public static Placement Rotation(Angle x = default, Angle y = default, Angle z = default,
                                     EulerSequence sequence = EulerSequence.IntrinsicXYZ)
        => At(new Point3D(0, 0, 0), x, y, z, sequence);

    /// <summary>A rotation about <paramref name="axis"/> by <paramref name="angle"/>, as a new datum.</summary>
    public static Placement Rotation(in Axis3D axis, Angle angle)
    {
        var transform = new Transform3D();
        if (angle.Radians != 0.0)
        {
            transform = transform.WithRotation(axis, angle);
        }

        return new Placement(transform);
    }

    /// <summary>The shortest rotation that turns <paramref name="from"/> onto <paramref name="to"/>, about the origin, as a
    /// new datum: <see cref="Transform3D.Rotation(in Direction3D, in Direction3D)"/> as a placement, with its rule for
    /// exactly opposite directions.</summary>
    /// <exception cref="ArgumentException"><paramref name="from"/> or <paramref name="to"/> is <c>default</c>, all zero.</exception>
    public static Placement Rotation(in Direction3D from, in Direction3D to) => new(Transform3D.Rotation(from, to));

    /// <summary>A placement at <paramref name="origin"/>, without rotation, as a new datum.</summary>
    public static Placement At(in Point3D origin)
        => new(new Transform3D().WithTranslationPart(new Vector3D(origin.X, origin.Y, origin.Z)));

    /// <summary>A placement at <paramref name="origin"/>, turned by Euler angles applied in <paramref name="sequence"/>
    /// (by default intrinsic X, then Y, then Z), as a new datum.</summary>
    public static Placement At(in Point3D origin, Angle x = default, Angle y = default, Angle z = default,
                               EulerSequence sequence = EulerSequence.IntrinsicXYZ)
        => new(Transform3D.Rotation(sequence, x, y, z).WithTranslationPart(new Vector3D(origin.X, origin.Y, origin.Z)));

    /// <summary>The placement of a frame, as a new datum: the world frame (<see cref="Frame3D.XY"/>) moved onto
    /// <paramref name="frame"/>, at its origin with its axes.</summary>
    public static Placement FromFrame(in Frame3D frame)
    {
        var system = new CoordinateSystem(frame.Origin, frame.ZDirection, frame.XDirection);
        return new(new Transform3D().WithChangeOfCoordinates(system).Inverted());
    }

    /// <summary>The placement of a transformation, as a new datum: the same as <c>new Placement(transform)</c>.</summary>
    public static Placement FromTransform(in Transform3D transform) => new(transform);

    /// <summary>Where the placement takes the origin: its translation part.</summary>
    public readonly Point3D Origin
    {
        get
        {
            Vector3D t = Transform.TranslationPart;
            return new Point3D(t.X, t.Y, t.Z);
        }
    }

    /// <summary>The world frame placed: at <see cref="Origin"/>, with X and Z the world's X and Z directions turned. It
    /// is right-handed, Y being Z × X.</summary>
    public readonly Frame3D Frame
    {
        get
        {
            Transform3D transform = Transform;
            Vector3D x = new Direction3D(1, 0, 0).Transformed(transform);
            Vector3D normal = x.Cross(new Direction3D(0, 1, 0).Transformed(transform));
            return new Frame3D(Origin, new Direction3D(normal.Normalized()), new Direction3D(x.Normalized()));
        }
    }

    /// <summary>This placement moved to <paramref name="origin"/>, its rotation kept, as a new datum.</summary>
    public readonly Placement WithOrigin(in Point3D origin)
    {
        var position = new Transform3D().WithTranslationPart(new Vector3D(origin.X, origin.Y, origin.Z));
        return new(position.Multiplied(Transform.ToRotation()));
    }

    /// <summary>The rotation's Euler angles in <paramref name="sequence"/> (by default intrinsic X, then Y, then Z),
    /// computed from its quaternion: an angle given as 30° may read 29.999999999999996°.</summary>
    public readonly (Angle Alpha, Angle Beta, Angle Gamma) ToEulerAngles(EulerSequence sequence = EulerSequence.IntrinsicXYZ)
        => Transform.ToEulerAngles(sequence);

    /// <summary>This placement turned to Euler angles applied in <paramref name="sequence"/> (by default intrinsic X,
    /// then Y, then Z), its origin kept, as a new datum.</summary>
    public readonly Placement WithEulerAngles(Angle alpha, Angle beta, Angle gamma,
                                              EulerSequence sequence = EulerSequence.IntrinsicXYZ)
    {
        var position = new Transform3D().WithTranslationPart(Transform.TranslationPart);
        return new(position.Multiplied(Transform3D.Rotation(sequence, alpha, beta, gamma)));
    }

    /// <summary>
    /// This placement mirrored across <paramref name="mirror"/>'s plane, as a new datum. A true mirror image is
    /// left-handed, so the frame's X and Z directions are mirrored and Y is Z × X, keeping it right-handed.
    /// </summary>
    public readonly Placement Mirrored(in Frame3D mirror)
    {
        Vector3D normal = mirror.ZDirection;
        Vector3D Mirror(Vector3D v) => v - 2 * v.Dot(normal) * normal;

        Point3D origin = Origin;
        double distance = (origin - mirror.Origin).Dot(normal);
        Point3D position = origin - 2 * distance * normal;
        Frame3D frame = Frame;
        Vector3D z = Mirror(frame.ZDirection).Normalized();
        Vector3D x = Mirror(frame.XDirection).Normalized();
        return FromFrame(new Frame3D(position, new Direction3D(z), new Direction3D(x)));
    }
}
