// Port of: src/ModelingData/TKG3d/Geom/Geom_Geometry.hxx
// Port of: src/ModelingData/TKG3d/Geom/Geom_Geometry.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

namespace Kerf.Geometry;

/// <summary>
/// The root of the geometric objects of the Geom package (points, vectors, axes, curves, surfaces). Only
/// transformations that keep the nature of the geometry apply: translations, rotations, symmetries, scales and
/// their compositions (<see cref="Transform3D"/>).
/// </summary>
/// <remarks>
/// Geom objects are immutable to callers: <see cref="Transformed"/>, <see cref="Mirrored(in Point3D)"/>,
/// <see cref="Rotated(in Axis3D, Angle)"/>, ... and the <c>With</c> methods of the derived classes return changed copies. Inside
/// Kerf the in-place mutators remain (internal), and throw <see cref="ImmutableObjectException"/> once the
/// object is frozen (shared, for instance by topology). <see cref="Copy"/> always returns an unfrozen object.
/// </remarks>
public abstract class Geometry3D : ITransient
{
    // The engine's handle protocol (ITransient) and Kerf's freezing, as Transient has them: the public geometry derives
    // from no engine type (rename spec B.6, unit R1)
    private FreezeFlag _freeze;

    /// <summary>The object's type, as OCCT's <c>DynamicType()</c>.</summary>
    internal Type DynamicType() => GetType();

    /// <summary>The name of the object's type, as OCCT's <c>DynamicType()->Name()</c>.</summary>
    internal string DynamicTypeName() => OcctTypeNames.Of(GetType());

    /// <summary>True if this object is of the type or derives from it, as OCCT's <c>IsKind</c>.</summary>
    internal bool IsKind(Type type) => type.IsInstanceOfType(this);

    internal bool IsKind<T>() => this is T;

    /// <summary>True if this object is exactly of the type, as OCCT's <c>IsInstance</c>.</summary>
    internal bool IsInstance(Type type) => GetType() == type;

    /// <summary>True once the object can no longer change.</summary>
    internal bool IsFrozen => _freeze.IsFrozen;

    /// <summary>Makes the object unchangeable from now on. Idempotent and thread-safe.</summary>
    internal void Freeze()
    {
        if (!_freeze.IsFrozen)
        {
            OnFreezing();
            _freeze.MarkFrozen();
        }
    }

    /// <summary>Called on the object as it's frozen, if it wasn't yet, perhaps by several threads: any change has to leave it reading the same.</summary>
    private protected virtual void OnFreezing()
    {
    }

    /// <summary>Throws <see cref="ImmutableObjectException"/> if the object is frozen: the first line of every mutator.</summary>
    internal void CheckMutable() => _freeze.CheckMutable(GetType());

    Type ITransient.DynamicType() => DynamicType();

    string ITransient.DynamicTypeName() => DynamicTypeName();

    bool ITransient.IsKind(Type type) => IsKind(type);

    bool ITransient.IsInstance(Type type) => IsInstance(type);

    bool ITransient.IsFrozen => IsFrozen;

    void ITransient.Freeze() => Freeze();

    void ITransient.CheckMutable() => CheckMutable();

    /// <summary>Only the kernel derives from it.</summary>
    private protected Geometry3D()
    {
    }

    /// <summary>Mirrors this geometry about the point P.</summary>
    internal void Mirror(in Point3D p)
    {
        CheckMutable();
        Transform3D t = new Transform3D().WithMirror(p);
        Transform(t);
    }

    /// <summary>Mirrors this geometry about the axis A1.</summary>
    internal void Mirror(in Axis3D a1)
    {
        CheckMutable();
        Transform3D t = new Transform3D().WithMirror(a1);
        Transform(t);
    }

    /// <summary>Mirrors this geometry about the plane (Location, XDirection, YDirection) of A2.</summary>
    internal void Mirror(in Frame3D a2)
    {
        CheckMutable();
        Transform3D t = new Transform3D().WithMirror(a2);
        Transform(t);
    }

    /// <summary>Rotates this geometry by Ang radians about the axis A1.</summary>
    internal void Rotate(in Axis3D a1, double ang)
    {
        CheckMutable();
        Transform3D t = new Transform3D().WithRotation(a1, ang);
        Transform(t);
    }

    /// <summary>Scales this geometry by S about the point P.</summary>
    internal void Scale(in Point3D p, double s)
    {
        CheckMutable();
        Transform3D t = new Transform3D().WithScale(p, s);
        Transform(t);
    }

    /// <summary>Translates this geometry by V.</summary>
    internal void Translate(in Vector3D v)
    {
        CheckMutable();
        Transform3D t = new Transform3D().WithTranslation(v);
        Transform(t);
    }

    /// <summary>Translates this geometry from P1 to P2.</summary>
    internal void Translate(in Point3D p1, in Point3D p2)
    {
        CheckMutable();
        Vector3D v = new Vector3D(p1, p2);
        Translate(v);
    }

    /// <summary>
    /// Transforms this geometry in place. Every concrete class implements it, starting with
    /// <see cref="Transient.CheckMutable"/>; the other transformations go through it.
    /// </summary>
    protected internal abstract void Transform(in Transform3D transform);

    /// <summary>A copy mirrored about the point P.</summary>
    public Geometry3D Mirrored(in Point3D point)
    {
        Geometry3D g = Copy();
        g.Mirror(point);
        return g;
    }

    /// <summary>A copy mirrored about the axis A1.</summary>
    public Geometry3D Mirrored(in Axis3D axis)
    {
        Geometry3D g = Copy();
        g.Mirror(axis);
        return g;
    }

    /// <summary>A copy mirrored about the plane of A2.</summary>
    public Geometry3D Mirrored(in Frame3D frame)
    {
        Geometry3D g = Copy();
        g.Mirror(frame);
        return g;
    }

    /// <summary>A copy rotated by <paramref name="angle"/> about <paramref name="axis"/>.</summary>
    public Geometry3D Rotated(in Axis3D axis, Angle angle)
        => Rotated(axis, angle.Radians);

    /// <summary>A copy rotated by <paramref name="angle"/> radians about <paramref name="axis"/>.</summary>
    internal Geometry3D Rotated(in Axis3D axis, double angle)
    {
        Geometry3D g = Copy();
        g.Rotate(axis, angle);
        return g;
    }

    /// <summary>A copy scaled by S about P.</summary>
    public Geometry3D Scaled(double factor, in Point3D center)
    {
        Geometry3D g = Copy();
        g.Scale(center, factor);
        return g;
    }

    /// <summary>A copy transformed by T.</summary>
    public Geometry3D Transformed(in Transform3D transform)
    {
        Geometry3D g = Copy();
        g.Transform(transform);
        return g;
    }

    /// <summary>A copy translated by V.</summary>
    public Geometry3D Translated(in Vector3D vector)
    {
        Geometry3D g = Copy();
        g.Translate(vector);
        return g;
    }

    /// <summary>A copy translated from P1 to P2.</summary>
    public Geometry3D Translated(in Point3D point1, in Point3D point2)
    {
        Geometry3D g = Copy();
        g.Translate(point1, point2);
        return g;
    }

    /// <summary>A new object equal to this one, and not frozen even if this one is.</summary>
    /// <remarks>
    /// Pure virtual in OCCT, which also defines a body that throws <see cref="ConstructionErrorException"/>;
    /// no class calls that body, so the port leaves it out.
    /// </remarks>
    public abstract Geometry3D Copy();
}
