// Port of: src/FoundationClasses/TKMath/TopLoc/TopLoc_Location.hxx
// Port of: src/FoundationClasses/TKMath/TopLoc/TopLoc_Location.lxx
// Port of: src/FoundationClasses/TKMath/TopLoc/TopLoc_Location.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1990-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using System.Runtime.CompilerServices;

namespace Kerf.Topology;

/// <summary>
/// A composite transition: a series of elementary coordinate systems (<see cref="Datum3D"/>s), each raised
/// to a power. <c>this = NextLocation() * FirstDatum() ^ FirstPower()</c>.
/// </summary>
/// <remarks>
/// <para>
/// <see cref="Equals(Placement)"/>, <see cref="GetHashCode"/>, <c>==</c> and <c>!=</c> compare the transformations' values,
/// exactly: the same scale, matrix and translation, however each was built (a zero rotation equals the identity; decision
/// 45011), with a hash that agrees. The engine compares locations as OCCT does, by the <b>identity</b> of their
/// datums (<see cref="IsEqual"/>, <see cref="HashCode"/>, <see cref="PlacementIdentityComparer"/>): two locations built
/// separately from the same <see cref="Transform3D"/> are different there, and whether two shapes are the same
/// (<c>Shape.IsSame</c>) depends on it.
/// </para>
/// <para>
/// A struct holding one reference to a shared, immutable list, as OCCT's class is. <c>default(TopLoc_Location)</c>
/// and <c>new TopLoc_Location()</c> are both the identity. It is a readonly struct: OCCT's
/// <c>Identity</c> and <c>Clear</c>, which dropped the list, are <c>new TopLoc_Location()</c>.
/// </para>
/// </remarks>
public readonly partial struct Placement : IEquatable<Placement>
{
    private readonly SListOfItemLocation _items;

    private static readonly Transform3D THE_IDENTITY_TRSF = new Transform3D();

    /// <summary>The identity ("empty" location).</summary>
    public Placement() => _items = new SListOfItemLocation();

    /// <summary>The location of a new datum built from T.</summary>
    public Placement(in Transform3D transform)
    {
        Datum3D d = new Datum3D(transform);
        _items = new SListOfItemLocation();
        _items.Construct(new ItemLocation(d, 1));
    }

    /// <summary>The location of the datum D.</summary>
    internal Placement(Datum3D d)
    {
        _items = new SListOfItemLocation();
        _items.Construct(new ItemLocation(d, 1));
    }

    // NextLocation: OCCT reinterprets the tail list as a location.
    private Placement(in SListOfItemLocation items) => _items = items;

    /// <summary>True if this location is the identity.</summary>
    public readonly bool IsIdentity => _items.IsEmpty;

    /// <summary>The first elementary datum. Use <see cref="NextLocation"/> to reach the others.</summary>
    /// <exception cref="NoSuchObjectException">This location is the identity.</exception>
    internal readonly Datum3D FirstDatum() => _items.Value()._datum;

    /// <summary>The power of the first elementary datum.</summary>
    /// <exception cref="NoSuchObjectException">This location is the identity.</exception>
    internal readonly int FirstPower() => _items.Value()._power;

    /// <summary>This location without its first datum: <c>this = NextLocation() * FirstDatum() ^ FirstPower()</c>.</summary>
    /// <remarks>OCCT documents a Standard_NoSuchObject for the identity, but returns the identity, as the port does.</remarks>
    internal readonly Placement NextLocation() => new Placement(_items.Tail());

    /// <summary>The transformation of this location.</summary>
    public readonly Transform3D Transform
    {
        get
        {
            if (IsIdentity)
            {
                return THE_IDENTITY_TRSF;
            }
            else
            {
                return _items.Value()._trsf;
            }
        }
    }

    /// <summary>The transformation of the location, as OCCT's conversion operator to gp_Trsf.</summary>
    /// <remarks>Explicit: the port has no implicit conversions.</remarks>
    public static explicit operator Transform3D(in Placement location) => location.Transform;

    /// <summary>The inverse of this location: the datums in reverse order with opposite powers.</summary>
    public readonly Placement Inverted()
    {
        if (IsIdentity)
        {
            return this;
        }

        //
        // the inverse of a Location is a chain in revert order
        // with opposite powers and same Local
        //
        SListNodeOfItemLocation head = _items._node!;
        SListNodeOfItemLocation? known = Volatile.Read(ref head._inverse);
        if (known is not null)
        {
            SListOfItemLocation inverse = new SListOfItemLocation { _node = known };
            return new Placement(inverse);
        }

        SListOfItemLocation result = new SListOfItemLocation();
        SListOfItemLocation items = _items;
        while (items.More())
        {
            result.Construct(new ItemLocation(items.Value()._datum, -items.Value()._power));
            items.Next();
        }

        Volatile.Write(ref head._inverse, result._node);
        return new Placement(result);
    }

    /// <summary><c>this * Other</c>: the datums are concatenated, and powers of the same datum meeting at the join are added (dropped if they cancel).</summary>
    /// <exception cref="ArgumentException">The powers added would pass what an item holds (decision 2699).</exception>
    public readonly Placement Multiplied(in Placement other)
    {
        // prepend the chain Other in front of this
        // cancelling null exponents

        if (IsIdentity)
        {
            return other;
        }

        if (other.IsIdentity)
        {
            return this;
        }

        return MultipliedAt(other, 0);
    }

    // Kerf: OCCT recurses once for each item of Other, and a shape moved a few thousand times overflows the stack, which
    // ends the process (decision 1853). Short chains, nearly all of them, stay on the stack; a long one goes in an array.
    private const int MaxChainRecursion = 64;

    private readonly Placement MultipliedAt(in Placement other, int depth)
    {
        if (other.IsIdentity)
        {
            return this;
        }

        if (ProductMemo.TryGet(_items._node!, other._items._node!, out Placement known))
        {
            return known;
        }

        // prepend the queue of Other
        Placement head = depth < MaxChainRecursion ? MultipliedAt(other.NextLocation(), depth + 1) : MultipliedAlong(other.NextLocation());
        Placement product = Joined(head, other);
        ProductMemo.Set(_items._node!, other._items._node!, product);
        return product;
    }

    // Kerf: from this length a chain is folded into one datum of the same transformation. Each move of a shape copies the
    // whole of its chain, so 30,000 moves took 54 s, and 1,024 keeps it linear (decision 1853). Shapes' identity reads
    // the chain, so a shape moved further than this is no longer the same as one moved back; nothing real gets here.
    private const int MaxChain = 1024;

    private readonly Placement MultipliedAlong(in Placement other)
    {
        var chain = new List<Placement>();
        for (var item = other; !item.IsIdentity; item = item.NextLocation())
        {
            chain.Add(item);
            if (chain.Count + MaxChainRecursion > MaxChain)
            {
                chain.Clear();
                chain.Add(new Placement(other.Transform));
                break;
            }
        }

        Placement head = this;
        for (int i = chain.Count - 1; i >= 0; i--)
        {
            head = Joined(head, chain[i]);
        }

        return head;
    }

    private static Placement Joined(in Placement head, in Placement other)
    {
        SListOfItemLocation result = head._items;
        // does the head of Other cancel the head of result

        int p = other.FirstPower();
        if (!head.IsIdentity)
        {
            if (other.FirstDatum() == head.FirstDatum())
            {
                // Kerf: added in 64 bits, as an item holds 32 (decision 2699): OCCT wraps past it without a word
                p = PowerOverflowException.Checked((long)p + head.FirstPower());
                result.ToTail();
            }
        }

        if (p != 0)
        {
            result.Construct(new ItemLocation(other.FirstDatum(), p));
        }

        return new Placement(result);
    }

    [ThreadStatic]
    private static ItemLocation[]? s_productItems;

    /// <summary>
    /// <c>(left * right).Transformation</c>, the same bits, without building the product's chain.
    /// </summary>
    /// <remarks>
    /// Kerf: a validity check asks for the transformation of an edge's placement times a representation's, for each
    /// edge and representation, and each product was a new node of about 170 bytes (a placed, meshed compound's check,
    /// bug26701). A chain's transformation depends only on its items: each node's is its own item's, premultiplied by its
    /// tail's. So this joins <paramref name="right"/>'s items onto <paramref name="left"/>'s as <see cref="Multiplied"/>
    /// does, deepest first, cancelling a datum that meets itself, and folds the transformations in the same order, on a
    /// scratch stack. A chain as long as <see cref="MaxChainRecursion"/>, which <see cref="Multiplied"/> treats apart,
    /// takes the product itself.
    /// </remarks>
    internal static Transform3D ProductTransformation(in Placement left, in Placement right)
    {
        if (right.IsIdentity)
        {
            return left.Transform;
        }

        if (left.IsIdentity)
        {
            return right.Transform;
        }

        int count = 0;
        for (SListOfItemLocation it = right._items; it.More(); it.Next())
        {
            if (++count >= MaxChainRecursion)
            {
                return left.Multiplied(right).Transform;
            }
        }

        // right's items, head first, at [0, count); the product's new items above them, as a stack
        ItemLocation[] items = s_productItems ??= new ItemLocation[2 * MaxChainRecursion];
        int n = 0;
        for (SListOfItemLocation it = right._items; it.More(); it.Next())
        {
            items[n++] = it.Value();
        }

        SListOfItemLocation below = left._items;
        int top = count;
        for (int i = count - 1; i >= 0; i--)
        {
            Datum3D datum = items[i]._datum;
            int power = items[i]._power;
            if (top > count)
            {
                if (items[top - 1]._datum == datum)
                {
                    power = PowerOverflowException.Checked((long)power + items[top - 1]._power);
                    top--;
                }
            }
            else if (!below.IsEmpty && below.Value()._datum == datum)
            {
                power = PowerOverflowException.Checked((long)power + below.Value()._power);
                below.ToTail();
            }

            if (power != 0)
            {
                var item = new ItemLocation(datum, power);
                if (top > count)
                {
                    item._trsf = item._trsf.PreMultiplied(items[top - 1]._trsf);
                }
                else if (!below.IsEmpty)
                {
                    item._trsf = item._trsf.PreMultiplied(below.Value()._trsf);
                }

                items[top++] = item;
            }
        }

        Transform3D result = top > count ? items[top - 1]._trsf : below.IsEmpty ? THE_IDENTITY_TRSF : below.Value()._trsf;
        Array.Clear(items, 0, Math.Max(top, count));
        return result;
    }

    /// <summary>The composition, as <see cref="Multiplied"/>.</summary>
    public static Placement operator *(in Placement left, in Placement right)
        => left.Multiplied(right);

    /// <summary><c>this * Other.Inverted()</c>.</summary>
    public readonly Placement Divided(in Placement other) => Multiplied(other.Inverted());

    /// <summary>This placement composed with the other's inverse, as <see cref="Divided"/>.</summary>
    public static Placement operator /(in Placement left, in Placement right)
        => left.Divided(right);

    /// <summary><c>Other.Inverted() * this</c>.</summary>
    public readonly Placement LeftDivided(in Placement other)
    {
        if (other.IsIdentity)
        {
            return this;
        }

        if (IsIdentity)
        {
            return other.Inverted();
        }

        if (this.IsEqual(other))
        {
            return new Placement();
        }

        return other.Inverted().Multiplied(this);
    }

    /// <summary>This location to the power pwr; the identity for 0, and negative powers invert.</summary>
    /// <exception cref="ArgumentException">An item would be raised to a power past what it holds (decision 2699).</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="exponent"/> is <see cref="int.MinValue"/> on a placement
    /// that isn't the identity, as no item holds that power's negation (the exception holds the engine's overflow, with the
    /// power as asked).</exception>
    public readonly Placement Power(int exponent)
    {
        // The identity to any power is itself, a right answer, so it isn't refused
        if (IsIdentity)
        {
            return this;
        }

        // Kerf: refused alike on one item or several, with the power as asked (review 3's N1): -int.MinValue is itself, so
        // OCCT recursed until the stack ran out on several items, and on one the power's negation can't be held either
        if (exponent == int.MinValue)
        {
            throw Refusal.Range(new PowerOverflowException(exponent));
        }

        if (exponent == 1)
        {
            return this;
        }

        if (exponent == 0)
        {
            return new Placement();
        }

        // optimisation when just one element
        if (_items.Tail().IsEmpty)
        {
            // Kerf: multiplied in 64 bits, as an item holds 32 (decision 2699): OCCT wraps past it without a word
            SListOfItemLocation result = new SListOfItemLocation();
            result.Construct(new ItemLocation(FirstDatum(), PowerOverflowException.Checked((long)FirstPower() * exponent)));
            return new Placement(result);
        }

        if (exponent > 0)
        {
            // Kerf: a loop, where OCCT recurses once for each power
            Placement result = this;
            for (int i = 1; i < exponent; i++)
            {
                result = Multiplied(result);
            }

            return result;
        }
        else
        {
            // int.MinValue was refused above, so its negation is held
            return Inverted().Power(-exponent);
        }
    }

    /// <summary>A hash of the datums (by identity) and powers, consistent with <see cref="IsEqual"/>; 0 for the identity.</summary>
    /// <remarks>
    /// OCCT combines the datums' addresses and the powers with MurmurHash into a <c>size_t</c>; the port combines the
    /// datums' runtime hash codes and the powers in the same order with <see cref="System.HashCode"/>. Both values
    /// depend on the process, so only the structure is kept.
    /// </remarks>
    internal readonly int HashCode()
    {
        if (_items.IsEmpty)
        {
            return 0;
        }

        int hash = OptimalSeed;
        for (SListOfItemLocation iter = _items; iter.More(); iter.Next())
        {
            ItemLocation item = iter.Value();
            hash = System.HashCode.Combine(RuntimeHelpers.GetHashCode(item._datum), item._power, hash);
        }

        return hash;
    }

    /// <summary>
    /// The first node of the chain, which identifies it (null for the identity): a key for memoising what depends only on
    /// the chain's items, such as their number (Kerf, decision 2694: a read's counts of its walks).
    /// </summary>
    internal readonly object? Chain => _items._node;

    // opencascade::MurmurHash::optimalSeed<size_t>() (0xA329F1D3A586), truncated to an int
    private const int OptimalSeed = unchecked((int)0xF1D3A586);

    /// <summary>
    /// True if both locations have the same series of datums (by identity) and powers. Locations with equal
    /// transformations built from different datums are not equal.
    /// </summary>
    internal readonly bool IsEqual(in Placement other)
    {
        if (ReferenceEquals(_items._node, other._items._node))
        {
            return true;
        }

        // Iterate through both lists in parallel.
        SListOfItemLocation iter1 = _items;
        SListOfItemLocation iter2 = other._items;
        while (iter1.More() && iter2.More())
        {
            ItemLocation item1 = iter1.Value();
            ItemLocation item2 = iter2.Value();
            if (item1._datum != item2._datum)
            {
                return false;
            }

            if (item1._power != item2._power)
            {
                return false;
            }

            iter1.Next();
            iter2.Next();
        }

        // Both lists should be exhausted at the same time for equality.
        return !iter1.More() && !iter2.More();
    }

    /// <summary>The negation of <see cref="IsEqual"/>.</summary>
    internal readonly bool IsDifferent(in Placement other) => !IsEqual(other);

    /// <summary>Writes the powers and datums of this location to S.</summary>
    internal readonly void ShallowDump(TextWriter s)
    {
        s.Write("TopLoc_Location : ");
        SListOfItemLocation items = _items;
        if (items.IsEmpty)
        {
            s.Write("Identity" + '\n');
        }

        while (items.More())
        {
            s.Write("\n");
            s.Write("       Exponent : " + items.Value()._power + '\n');
            items.Value()._datum.ShallowDump(s);
            items.Next();
        }

        s.Write("\n");
    }

    /// <summary>The precision of scale factors, 1e-14.</summary>
    internal static double ScalePrec() => 1.0e-14;

    // Public equality is by value (decision 1349, 62): the transformations, exactly. The engine uses IsEqual (identity)

    /// <summary>True if both placements transform every point alike, exactly (the same scale, matrix and translation),
    /// however they were built: the identity, a zero translation and a zero rotation are equal. This is value equality.
    /// Whether two placements are the same datum is identity, which Kerf keeps internal: it decides <c>Shape.IsSame</c> and
    /// Kerf.Modeling's <c>IsSame</c> and <c>==</c> (the same shape at the same placement), so two shapes placed by
    /// placements built separately are equal here and not the same shape.</summary>
    public readonly bool Equals(Placement other) => IsEqual(other) || Transform.ValueEquals(other.Transform);

    /// <inheritdoc cref="Equals(Placement)"/>
    public override readonly bool Equals(object? obj) => obj is Placement other && Equals(other);

    /// <summary>A hash of the transformation's values, consistent with <see cref="Equals(Placement)"/>: equal placements,
    /// the identity among them, hash alike.</summary>
    public override readonly int GetHashCode() => Transform.ValueHashCode();

    /// <summary>True if both placements transform every point alike, exactly (see <see cref="Equals(Placement)"/>).</summary>
    public static bool operator ==(in Placement left, in Placement right) => left.Equals(right);

    /// <summary>True unless both placements transform every point alike, exactly.</summary>
    public static bool operator !=(in Placement left, in Placement right) => !left.Equals(right);

    /// <summary>A readable form for logs and the debugger, not a format to parse.</summary>
    public override readonly string ToString()
        => IsIdentity ? "Placement(Identity)" : $"Placement({Transform})";
}

/// <summary>
/// The last few products this thread made (unit 11Q, sixth slice). Placing a shape's sub-shapes multiplies the same two chains
/// over and over, and each new chain is a node of about 170 bytes that a kept shape then holds: nearly half of a patterned
/// shape, where 1,158 nodes held 137 distinct chains. A product depends only on its two chains, which never change, so a
/// shared one reads the same as a new one. Four chains a thread stay alive for the thread's life.
/// </summary>
internal static class ProductMemo
{
    private const int Size = 4;

    [ThreadStatic]
    private static Entry[]? s_entries;

    [ThreadStatic]
    private static int s_next;

    internal static bool TryGet(SListNodeOfItemLocation left, SListNodeOfItemLocation right, out Placement product)
    {
        Entry[]? entries = s_entries;
        if (entries is not null)
        {
            foreach (ref readonly Entry entry in entries.AsSpan())
            {
                if (ReferenceEquals(entry.Left, left) && ReferenceEquals(entry.Right, right))
                {
                    product = entry.Product;
                    return true;
                }
            }
        }

        product = default;
        return false;
    }

    internal static void Set(SListNodeOfItemLocation left, SListNodeOfItemLocation right, in Placement product)
    {
        Entry[] entries = s_entries ??= new Entry[Size];
        entries[s_next] = new Entry(left, right, product);
        s_next = (s_next + 1) % Size;
    }

    private readonly struct Entry(SListNodeOfItemLocation left, SListNodeOfItemLocation right, in Placement product)
    {
        public readonly SListNodeOfItemLocation Left = left;
        public readonly SListNodeOfItemLocation Right = right;
        public readonly Placement Product = product;
    }
}

/// <summary>
/// Compares placements as OCCT does, by the identity of their datums (<see cref="Placement.IsEqual"/>): the engine's
/// maps of locations (the BREP writers' location tables) keep OCCT's behaviour with it.
/// </summary>
internal sealed class PlacementIdentityComparer : IEqualityComparer<Placement>
{
    public static PlacementIdentityComparer Instance { get; } = new();

    public bool Equals(Placement x, Placement y) => x.IsEqual(y);

    public int GetHashCode(Placement obj) => obj.HashCode();
}
