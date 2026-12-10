// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Foundation;

/// <summary>
/// What the engine asks of a handle (OCCT's <c>Standard_Transient</c>): its type, and Kerf's freezing. <see cref="Transient"/>
/// is the base of the engine's own classes; the public geometry (<c>Geometry2D</c>, <c>Geometry3D</c>) implements this
/// instead, so that no engine type is public (rename spec B.6, unit R1).
/// </summary>
internal interface ITransient
{
    /// <summary>The object's type, as OCCT's <c>DynamicType()</c>.</summary>
    Type DynamicType();

    /// <summary>The name of the object's type, as OCCT's <c>DynamicType()->Name()</c>.</summary>
    string DynamicTypeName();

    /// <summary>True if this object is of the type or derives from it, as OCCT's <c>IsKind</c>.</summary>
    bool IsKind(Type type);

    /// <summary>True if this object is exactly of the type, as OCCT's <c>IsInstance</c>.</summary>
    bool IsInstance(Type type);

    /// <summary>True once the object can no longer change.</summary>
    bool IsFrozen { get; }

    /// <summary>Makes the object unchangeable from now on.</summary>
    void Freeze();

    /// <summary>Throws <see cref="ImmutableObjectException"/> if the object is frozen.</summary>
    void CheckMutable();
}

/// <summary>
/// The freezing state of an object that isn't a <see cref="Transient"/> (the public geometry): the same rules, held in a
/// field. Freezing is one-way and thread-safe.
/// </summary>
internal struct FreezeFlag
{
    private volatile bool _isFrozen;

    public readonly bool IsFrozen => _isFrozen;

    /// <summary>
    /// Marks the object frozen. Its owner tests <see cref="IsFrozen"/> and calls its own freezing hook first, as
    /// <see cref="Transient.Freeze"/> does: taking the hook as a delegate built one on every call, frozen or not, and
    /// geometry is frozen again at every attach (decision 68001).
    /// </summary>
    public void MarkFrozen() => _isFrozen = true;

    public readonly void CheckMutable(Type type)
    {
        if (_isFrozen)
        {
            throw new ImmutableObjectException($"{OcctTypeNames.Of(type)} is frozen: it is shared, so it cannot change. Change a copy.");
        }
    }
}
