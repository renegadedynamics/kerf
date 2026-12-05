// New in Kerf (Swarf's request 70, decision 7003): the bound on the shapes a STEP read expands one place at a time.
// Not a port.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Topology;

namespace Kerf.Engine.Exchange.Step;

/// <summary>
/// What a STEP read may still expand where the data shares a shape in many places: the copies a placement with a scale
/// needs (each sub-shape of the copied shape counted at every place it is used, which is what the copy holds), and the
/// walks that visit every place a shared sub-shape is used. Charged before the work is done; past the limit the read is
/// refused with <see cref="ReadLimitExceededException"/>. In force for one read (<see cref="Enter"/>), on the flow of
/// execution that reads, as the cancellation is; a transfer outside a read (no budget) is unbounded, as OCCT's.
/// </summary>
internal sealed class ReadBudget
{
    private static readonly ContextKey<ReadBudget?> Key = new("STEP.ReadBudget", null);

    // The sub-shapes of each TShape counted at every place they are used (its uses), worked out once a TShape: the count
    // depends only on the TShape, not on where it is placed
    private readonly Dictionary<object, long> _uses = new(ReferenceEqualityComparer.Instance);
    private readonly object _lock = new(); // a plain object, never System.Threading.Lock (decision 2476)
    private long _spent;

    private ReadBudget(long limit) => Limit = limit;

    /// <summary>The most sub-shapes the read may expand (<c>ReadLimits.MaxExpandedShapes</c>).</summary>
    public long Limit { get; }

    /// <summary>The sub-shapes charged so far.</summary>
    public long Spent
    {
        get
        {
            lock (_lock)
            {
                return _spent;
            }
        }
    }

    /// <summary>The budget of the read in progress on this flow, or null outside a read.</summary>
    public static ReadBudget? Current => Key.Value;

    /// <summary>A budget of <paramref name="limit"/> sub-shapes for the read that runs until the scope is disposed.</summary>
    public static OperationContext.Scope Enter(long limit) => OperationContext.Begin(Key, new ReadBudget(limit));

    /// <summary>
    /// The sub-shapes of <paramref name="shape"/>, itself among them, each counted at every place it is used: the shapes a
    /// copy of it holds, and the visits of a walk that goes everywhere below it. Linear in its distinct sub-shapes, as a
    /// shared one is counted once and multiplied; saturates at <see cref="long.MaxValue"/>. Hears the cancellation.
    /// </summary>
    public long Uses(in Shape shape)
    {
        if (shape.IsNull)
        {
            return 0;
        }

        lock (_lock)
        {
            object root = shape.TShape()!;
            if (_uses.TryGetValue(root, out long known))
            {
                return known;
            }

            // Iterative, children before their parent: a depth the data chooses never reaches the stack
            var stack = new Stack<(Shape Shape, bool Expanded)>();
            stack.Push((shape, false));
            int steps = 0;
            while (stack.Count > 0)
            {
                (Shape current, bool expanded) = stack.Pop();
                object tshape = current.TShape()!;
                if (_uses.ContainsKey(tshape))
                {
                    continue;
                }

                if ((++steps & 0xFFF) == 0)
                {
                    Cancellation.ThrowIfRequested();
                }

                if (!expanded)
                {
                    stack.Push((current, true));
                    for (var it = new Iterator(current); it.More(); it.Next())
                    {
                        if (!_uses.ContainsKey(it.Value().TShape()!))
                        {
                            stack.Push((it.Value(), false));
                        }
                    }

                    continue;
                }

                long uses = 1;
                for (var it = new Iterator(current); it.More(); it.Next())
                {
                    uses = Add(uses, _uses[it.Value().TShape()!]);
                }

                _uses[tshape] = uses;
            }

            return _uses[root];
        }
    }

    /// <summary>
    /// Charges the copy of <paramref name="shape"/> that a placement with a scale makes (decision 2452): its
    /// <see cref="Uses"/>, refused past the limit.
    /// </summary>
    /// <exception cref="ReadLimitExceededException">The read's expansions pass the limit.</exception>
    public void ChargeCopy(in Shape shape) => Charge(Uses(shape), "copied as geometry, as a mapped item or a placement with a scale is");

    /// <summary>Charges a walk that visits every place a shared sub-shape is used: <paramref name="visits"/>.</summary>
    /// <exception cref="ReadLimitExceededException">The read's expansions pass the limit.</exception>
    public void ChargeWalk(long visits) => Charge(visits, "walked one place at a time, as a representation listing a shape and a piece of it is");

    private void Charge(long count, string how)
    {
        long spent;
        lock (_lock)
        {
            _spent = Add(_spent, count);
            spent = _spent;
        }

        if (spent > Limit)
        {
            throw new ReadLimitExceededException(Diagnostic.Error(global::Kerf.Exchange.ExchangeTree.LimitExceeded, FormattableString.Invariant(
                    $"The STEP data needs at least {spent} sub-shapes {how}, each counted at every place it is used, more than the limit of {Limit} (ReadLimits.MaxExpandedShapes): a shape placed many times is expanded once a place there, and copies of copies multiply. Data this small that needs so much may be made to fill memory; a real model this large can be read with a higher limit."))
                .WithValue("count", spent).WithValue(DiagnosticValue.Limit, Limit));
        }
    }

    private static long Add(long a, long b) => a > long.MaxValue - b ? long.MaxValue : a + b;
}

/// <summary>
/// A STEP read refused past one of its limits deep in the translation: it passes the catches that turn an entity's
/// failure into a missing entity (<see cref="Import.ImportRoot.CaughtBySignals"/>, the transfer's), and <c>Step.Read</c>
/// gives its <see cref="Diagnostic"/> as the read's failure.
/// </summary>
internal sealed class ReadLimitExceededException(Diagnostic diagnostic) : Exception(diagnostic.Message)
{
    /// <summary>The read's failure: <c>exchange.limit-exceeded</c> with the <c>count</c> and the <c>limit</c>.</summary>
    public Diagnostic Diagnostic { get; } = diagnostic;
}
