// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.InteropServices;

namespace Kerf.Construction;

internal static partial class SurfaceFolds
{
    // Kerf (decision 84703, placeholder): the work a search for crossings may take, in steps: a pair of triangles compared is
    // one, and everything else is charged at about what it costs beside one; and the most pairs kept to be asked
    private const long MostWork = 1L << 32;
    private const int MostKept = 1 << 25;

    // In steps: a point of a surface with its derivatives, a projection onto a surface, two cells' finer triangles tested
    // against each other, a crossing or near pair kept (put in order twice), a near pair or an edge's cell asked beside its points
    private const int PointCost = 16, ProjectionCost = 1024, ConfirmCost = 1024, KeptCost = 8, ApproachCost = 16;

    // A crossing pair waiting to be confirmed takes as much as three near pairs, and counts as four, so that the list of
    // as many as may wait, which grows by doubling, is full at a power of two
    private const int WaitingSize = 4;

    // The most cells whose finer triangles are kept at once (about 9 KB each)
    private const int MostFine = 4096;

    /// <summary>
    /// Kerf (decision 84703, placeholder): the work done in looking for crossings in one shape, against its limits. The
    /// count, not a clock, so that a shape is checked alike on every machine. Past a limit the search stops, and the shape
    /// is reported as not known to be sound.
    /// </summary>
    internal sealed class Work(long most = MostWork, int mostKept = MostKept)
    {
        public long Most { get; } = most;
        public int MostKept { get; } = mostKept;
        public long Done { get; private set; }

        /// <summary>The most pairs kept at once.</summary>
        public int Kept { get; private set; }

        public bool Spent => Done > Most || Kept > MostKept;

        /// <summary>Whether the search may go on after this much more work.</summary>
        public bool Spend(long steps)
        {
            Done += steps;
            return Done <= Most;
        }

        /// <summary>Counts work already done; <see cref="Spent"/> says whether it was too much.</summary>
        public void Charge(long steps) => Done += steps;

        /// <summary>Whether this many pairs may be kept.</summary>
        public bool Keep(int pairs)
        {
            Kept = Math.Max(Kept, pairs);
            return pairs <= MostKept;
        }

        public Finding Stopped => new(0, default, "") { Unfinished = this };
    }

    /// <summary>
    /// Kerf (decision 84701, placeholder): boxes found by where they are: a binary tree, halved at the median of the boxes'
    /// centres along their widest axis. Each box is in it once, however long, so it takes a fixed amount a box; the cubes it
    /// replaces held a box in every cube it touched, (L/r)³ of them for a flat face of length L beside a corner of radius r.
    /// <para>
    /// The cubes also set the order pairs were compared in, and so which crossing is reported where there are several.
    /// <see cref="Turn"/> gives that order without them (decision 84702, placeholder).
    /// </para>
    /// </summary>
    internal sealed class BoxTree
    {
        private const int Leaf = 4;

        private readonly Box[] _boxes;
        private readonly double _cube;
        private readonly double _pad;
        private readonly int[] _items;
        private readonly Node[] _nodes;
        private int _count;

        // Of the items from Lo up to Hi: the box of their boxes, and their least and greatest numbers. A branch's first half
        // is the node after it, its second is Second; a leaf's Second is 0
        private record struct Node(Box Box, int Lo, int Hi, int Second, int Least, int Greatest);

        /// <param name="boxes">The boxes, as they were entered in the cubes.</param>
        /// <param name="cube">The cubes' width, for their order.</param>
        /// <param name="pad">How far apart two boxes may be and still be found (<see cref="After"/>).</param>
        public BoxTree(Box[] boxes, double cube, double pad = 0)
        {
            (_boxes, _cube, _pad) = (boxes, cube, pad);
            // A box that isn't a number comes near nothing, and would hide its neighbours in the tree
            _items = [.. Enumerable.Range(0, boxes.Length).Where(i => IsNumber(boxes[i]))];
            _nodes = new Node[Math.Max(1, 2 * _items.Length)];
            if (_items.Length > 0)
            {
                Build(0, _items.Length, new double[_items.Length]);
            }
        }

        private static bool IsNumber(in Box b) =>
            !double.IsNaN(b.X0) && !double.IsNaN(b.X1) && !double.IsNaN(b.Y0) && !double.IsNaN(b.Y1) && !double.IsNaN(b.Z0) && !double.IsNaN(b.Z1);

        // Twice the middle; of a side without ends, 0
        private static double Middle(double from, double to) => from + to is var sum && double.IsNaN(sum) ? 0 : sum;

        private int Build(int lo, int hi, double[] centres)
        {
            Cancellation.ThrowIfRequested();
            int at = _count++;
            Box all = _boxes[_items[lo]];
            int least = _items[lo], greatest = least;
            double x0 = double.PositiveInfinity, y0 = x0, z0 = x0, x1 = double.NegativeInfinity, y1 = x1, z1 = x1;
            for (int i = lo; i < hi; i++)
            {
                int item = _items[i];
                ref readonly Box b = ref _boxes[item];
                all = all.With(b);
                (least, greatest) = (Math.Min(least, item), Math.Max(greatest, item));
                double x = Middle(b.X0, b.X1), y = Middle(b.Y0, b.Y1), z = Middle(b.Z0, b.Z1);
                (x0, y0, z0, x1, y1, z1) = (Math.Min(x0, x), Math.Min(y0, y), Math.Min(z0, z), Math.Max(x1, x), Math.Max(y1, y), Math.Max(z1, z));
            }

            int second = 0;
            if (hi - lo > Leaf)
            {
                double wx = x1 - x0, wy = y1 - y0, wz = z1 - z0;
                int axis = wx >= wy && wx >= wz ? 0 : wy >= wz ? 1 : 2;
                for (int i = lo; i < hi; i++)
                {
                    ref readonly Box b = ref _boxes[_items[i]];
                    centres[i] = axis == 0 ? Middle(b.X0, b.X1) : axis == 1 ? Middle(b.Y0, b.Y1) : Middle(b.Z0, b.Z1);
                }

                int middle = lo + (hi - lo) / 2;
                Halve(centres, lo, hi, middle);
                Build(lo, middle, centres);
                second = Build(middle, hi, centres);
            }

            _nodes[at] = new Node(all, lo, hi, second, least, greatest);
            return at;
        }

        // Puts the items from lo up to hi so that none before the middle one lies past it and none after it before it: a few
        // times quicker than sorting them. Sorted all the same where the halves come out uneven too often
        private void Halve(double[] centres, int lo, int hi, int middle)
        {
            hi--;
            for (int rounds = 0; lo < hi; rounds++)
            {
                if (rounds > 64)
                {
                    Array.Sort(centres, _items, lo, hi - lo + 1);
                    return;
                }

                double x = centres[lo], y = centres[lo + (hi - lo) / 2], z = centres[hi];
                double pivot = Math.Max(Math.Min(x, y), Math.Min(Math.Max(x, y), z));
                int a = lo, b = hi;
                while (a <= b)
                {
                    while (centres[a] < pivot)
                    {
                        a++;
                    }

                    while (centres[b] > pivot)
                    {
                        b--;
                    }

                    if (a <= b)
                    {
                        (centres[a], centres[b]) = (centres[b], centres[a]);
                        (_items[a], _items[b]) = (_items[b], _items[a]);
                        a++;
                        b--;
                    }
                }

                // Up to b none past the pivot, from a on none before it, and between them the pivot
                if (middle <= b)
                {
                    hi = b;
                }
                else if (middle >= a)
                {
                    lo = a;
                }
                else
                {
                    return;
                }
            }
        }

        /// <summary>The items numbered after <paramref name="item"/> whose boxes come within the pad of its own, in no set order.</summary>
        public void After(int item, List<int> found)
        {
            found.Clear();
            Box box = _boxes[item];
            if (_count == 0 || !IsNumber(box))
            {
                return;
            }

            // Halving 2³¹ items goes 31 deep at most, and each step down leaves one node to come back to
            Span<int> todo = stackalloc int[64];
            int left = 0;
            todo[left++] = 0;
            while (left > 0)
            {
                int at = todo[--left];
                ref readonly Node node = ref _nodes[at];
                if (node.Greatest <= item || !Box.Within(box, node.Box, _pad))
                {
                    continue;
                }

                if (node.Second > 0)
                {
                    todo[left++] = node.Second;
                    todo[left++] = at + 1;
                    continue;
                }

                for (int i = node.Lo; i < node.Hi; i++)
                {
                    if (_items[i] > item && Box.Within(box, _boxes[_items[i]], _pad))
                    {
                        found.Add(_items[i]);
                    }
                }
            }
        }

        /// <summary>
        /// The items whose boxes touch <paramref name="box"/>, in the cubes' order: by the first cube both touch, by its x,
        /// its y and its z, then by their numbers.
        /// </summary>
        public void Touching(in Box box, List<(long X, long Y, long Z, int Item)> found)
        {
            found.Clear();
            if (_count == 0 || !IsNumber(box))
            {
                return;
            }

            var from = Key(box.X0, box.Y0, box.Z0);
            Span<int> todo = stackalloc int[64];
            int left = 0;
            todo[left++] = 0;
            while (left > 0)
            {
                int at = todo[--left];
                ref readonly Node node = ref _nodes[at];
                if (!Box.Within(box, node.Box, 0))
                {
                    continue;
                }

                if (node.Second > 0)
                {
                    todo[left++] = node.Second;
                    todo[left++] = at + 1;
                    continue;
                }

                for (int i = node.Lo; i < node.Hi; i++)
                {
                    ref readonly Box b = ref _boxes[_items[i]];
                    if (Box.Within(box, b, 0))
                    {
                        var own = Key(b.X0, b.Y0, b.Z0);
                        found.Add((Math.Max(from.X, own.X), Math.Max(from.Y, own.Y), Math.Max(from.Z, own.Z), _items[i]));
                    }
                }
            }

            found.Sort(ByCube);
        }

        /// <summary>
        /// When the cubes came to a pair: by the cube the two share that was made first, then by their numbers; null where
        /// they share none. The items made their cubes in turn, each its own by x, y and z; so of the cubes a pair shares, the
        /// first made is one made by the item of the least number touching any of them, and of those the one of the least x, y
        /// and z.
        /// </summary>
        public Place? Turn(int s, int t)
        {
            ref readonly Box a = ref _boxes[s];
            ref readonly Box b = ref _boxes[t];
            var (ax0, ay0, az0) = Key(a.X0, a.Y0, a.Z0);
            var (ax1, ay1, az1) = Key(a.X1, a.Y1, a.Z1);
            var (bx0, by0, bz0) = Key(b.X0, b.Y0, b.Z0);
            var (bx1, by1, bz1) = Key(b.X1, b.Y1, b.Z1);
            long x0 = Math.Max(ax0, bx0), y0 = Math.Max(ay0, by0), z0 = Math.Max(az0, bz0);
            long x1 = Math.Min(ax1, bx1), y1 = Math.Min(ay1, by1), z1 = Math.Min(az1, bz1);
            if (x0 > x1 || y0 > y1 || z0 > z1)
            {
                return null;
            }

            int maker = Math.Min(s, t);
            Span<int> todo = stackalloc int[64];
            int left = 0;
            todo[left++] = 0;
            while (left > 0)
            {
                int at = todo[--left];
                ref readonly Node node = ref _nodes[at];
                if (node.Least >= maker || !Shares(node.Box))
                {
                    continue;
                }

                if (node.Second > 0)
                {
                    // The half with the lesser number first: it settles the other sooner
                    bool swap = _nodes[node.Second].Least < _nodes[at + 1].Least;
                    todo[left++] = swap ? at + 1 : node.Second;
                    todo[left++] = swap ? node.Second : at + 1;
                    continue;
                }

                for (int i = node.Lo; i < node.Hi; i++)
                {
                    if (_items[i] < maker && Shares(_boxes[_items[i]]))
                    {
                        maker = _items[i];
                    }
                }
            }

            ref readonly Box m = ref _boxes[maker];
            var (mx, my, mz) = Key(m.X0, m.Y0, m.Z0);
            return new Place(maker, Math.Max(x0, mx), Math.Max(y0, my), Math.Max(z0, mz), Math.Min(s, t), Math.Max(s, t));

            bool Shares(in Box box)
            {
                var (kx0, ky0, kz0) = Key(box.X0, box.Y0, box.Z0);
                var (kx1, ky1, kz1) = Key(box.X1, box.Y1, box.Z1);
                return kx0 <= x1 && kx1 >= x0 && ky0 <= y1 && ky1 >= y0 && kz0 <= z1 && kz1 >= z0;
            }
        }

        /// <summary>
        /// The items in the order of the earliest <see cref="Turn"/> a pair of theirs with a later item could have, and that:
        /// all the pairs before it are of the items given already. Each item is come to by the first item it shares a cube
        /// with, by the first cube they share: no pair of its own is of an earlier maker, nor of that maker by an earlier cube.
        /// </summary>
        public IEnumerable<(int Item, Place From)> InTurn()
        {
            // Of each node: how many items under it are still to come, and the cubes its box touches
            var left = new int[_count];
            var under = new Cubes[_count];
            for (int at = 0; at < _count; at++)
            {
                left[at] = _nodes[at].Hi - _nodes[at].Lo;
                under[at] = Range(_nodes[at].Box);
            }

            var taken = new bool[_boxes.Length];
            var come = new List<(long X, long Y, long Z, int Item)>();
            for (int maker = 0; maker < _boxes.Length && _count > 0 && left[0] > 0; maker++)
            {
                Cancellation.ThrowIfRequested();
                if (!IsNumber(_boxes[maker]))
                {
                    continue;
                }

                come.Clear();
                Come(0, Range(_boxes[maker]), left, under, taken, come);
                come.Sort(ByCube);
                foreach (var (x, y, z, item) in come)
                {
                    yield return (item, new Place(maker, x, y, z, item, 0));
                }
            }
        }

        // The items under a node not come to before that share a cube with the range, and the first they share; how many
        private int Come(int at, in Cubes range, int[] left, Cubes[] under, bool[] taken, List<(long X, long Y, long Z, int Item)> come)
        {
            if (left[at] == 0 || !under[at].Shares(range))
            {
                return 0;
            }

            ref readonly Node node = ref _nodes[at];
            int count = 0;
            if (node.Second > 0)
            {
                count = Come(at + 1, range, left, under, taken, come) + Come(node.Second, range, left, under, taken, come);
            }
            else
            {
                for (int i = node.Lo; i < node.Hi; i++)
                {
                    int item = _items[i];
                    if (!taken[item] && Range(_boxes[item]) is var own && own.Shares(range))
                    {
                        taken[item] = true;
                        count++;
                        come.Add((Math.Max(own.X0, range.X0), Math.Max(own.Y0, range.Y0), Math.Max(own.Z0, range.Z0), item));
                    }
                }
            }

            left[at] -= count;
            return count;
        }

        private static int ByCube((long X, long Y, long Z, int Item) a, (long X, long Y, long Z, int Item) b) =>
            a.X != b.X ? a.X.CompareTo(b.X) : a.Y != b.Y ? a.Y.CompareTo(b.Y) : a.Z != b.Z ? a.Z.CompareTo(b.Z) : a.Item.CompareTo(b.Item);

        // The cubes a box touches
        private Cubes Range(in Box box)
        {
            var (x0, y0, z0) = Key(box.X0, box.Y0, box.Z0);
            var (x1, y1, z1) = Key(box.X1, box.Y1, box.Z1);
            return new Cubes(x0, y0, z0, x1, y1, z1);
        }

        private readonly record struct Cubes(long X0, long Y0, long Z0, long X1, long Y1, long Z1)
        {
            public bool Shares(in Cubes other) =>
                X0 <= other.X1 && X1 >= other.X0 && Y0 <= other.Y1 && Y1 >= other.Y0 && Z0 <= other.Z1 && Z1 >= other.Z0;
        }

        private (long X, long Y, long Z) Key(double x, double y, double z) =>
            ((long)Math.Floor(x / _cube), (long)Math.Floor(y / _cube), (long)Math.Floor(z / _cube));
    }

    // Where a pair stood in the cubes' order: the item that made the cube, the cube, and the two items
    internal readonly record struct Place(int Maker, long X, long Y, long Z, int S, int T) : IComparable<Place>
    {
        public int CompareTo(Place other)
        {
            int by = Maker.CompareTo(other.Maker);
            by = by != 0 ? by : X.CompareTo(other.X);
            by = by != 0 ? by : Y.CompareTo(other.Y);
            by = by != 0 ? by : Z.CompareTo(other.Z);
            by = by != 0 ? by : S.CompareTo(other.S);
            return by != 0 ? by : T.CompareTo(other.T);
        }
    }

    // The most items sorted between two looks at cancelling
    private const int SortBlock = 1 << 14;

    /// <summary>
    /// Sorts in place, with a look at cancelling every <see cref="SortBlock"/> items or so: halved about an item that is the
    /// middle one of nine until a part is that small, then as the runtime does. No two items may be equal, so the order
    /// is the runtime's. (A look inside the comparison reaches the caller as another exception.)
    /// </summary>
    internal static void Sort<T>(List<T> list, Comparison<T> compare)
    {
        var parts = new Stack<(int Lo, int Hi)>();
        parts.Push((0, list.Count));
        Span<T> items = CollectionsMarshal.AsSpan(list);
        // Where the nine are taken moves on by a fixed rule, so that no order there is by chance makes every part uneven
        uint turn = 1;
        while (parts.TryPop(out var part))
        {
            var (lo, hi) = part;
            Cancellation.ThrowIfRequested();
            if (hi - lo <= SortBlock)
            {
                items[lo..hi].Sort(compare);
                continue;
            }

            Span<T> nine = new T[9];
            for (int i = 0; i < 9; i++)
            {
                turn = turn * 1664525 + 1013904223;
                nine[i] = items[lo + (int)(turn % (uint)(hi - lo))];
            }

            nine.Sort(compare);
            T middle = nine[4];
            int a = lo, b = hi - 1;
            for (int looks = 0; a <= b; looks++)
            {
                if (looks % SortBlock == 0)
                {
                    Cancellation.ThrowIfRequested();
                }

                if (compare(items[a], middle) < 0)
                {
                    a++;
                }
                else if (compare(items[b], middle) > 0)
                {
                    b--;
                }
                else
                {
                    (items[a], items[b]) = (items[b], items[a]);
                    a++;
                    b--;
                }
            }

            // Before a: none after the middle one; from a on: none before it
            parts.Push((lo, a));
            parts.Push((a, hi));
        }
    }
}
