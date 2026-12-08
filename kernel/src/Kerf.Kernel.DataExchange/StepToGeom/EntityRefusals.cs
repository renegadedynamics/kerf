// New in Kerf (lane U2, decisions 2956 and 2957): the entities a STEP read's translation refused, with why, for the read
// to name. Not a port.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;

namespace Kerf.Engine.Exchange.Step;

/// <summary>
/// The entities of the STEP data that the translation refused to make, each with why: a B-spline whose data can't be a
/// spline's (decision 2956), and an element of a geometric set that made nothing (decision 2957). OCCT returns no curve
/// or surface for these and, outside a solid, leaves only a warning in the transient process, which no read reports, so
/// a free curve went missing without a word. In force for one read (<see cref="Enter"/>), on the flow of execution that
/// reads, as <see cref="ReadBudget"/> is; outside a read a refusal is noted nowhere and the translation is as before.
/// </summary>
internal sealed class EntityRefusals
{
    private static readonly ContextKey<EntityRefusals?> Key = new("STEP.EntityRefusals", null);

    private readonly object _lock = new(); // a plain object, never System.Threading.Lock (decision 2476)
    private readonly List<(Transient Entity, string Why)> _refused = [];
    private readonly HashSet<Transient> _seen = new(ReferenceEqualityComparer.Instance);

    private EntityRefusals()
    {
    }

    /// <summary>The refusals of the read in progress on this flow, or null outside a read.</summary>
    public static EntityRefusals? Current => Key.Value;

    /// <summary>Notes the refusals of the read that runs until the scope is disposed.</summary>
    public static OperationContext.Scope Enter() => OperationContext.Begin(Key, new EntityRefusals());

    /// <summary>
    /// Notes that <paramref name="entity"/> was refused, saying <paramref name="why"/> (a sentence without its full stop),
    /// in the read in progress; the first reason given for an entity is kept. Nothing outside a read.
    /// </summary>
    public static void Note(Transient? entity, string why)
    {
        if (entity is null || Current is not { } refusals)
        {
            return;
        }

        lock (refusals._lock)
        {
            if (refusals._seen.Add(entity))
            {
                refusals._refused.Add((entity, why));
            }
        }
    }

    /// <summary>The entities refused so far, in the order they were first refused, each with its first reason.</summary>
    public IReadOnlyList<(Transient Entity, string Why)> Refused
    {
        get
        {
            lock (_lock)
            {
                return [.. _refused];
            }
        }
    }
}
