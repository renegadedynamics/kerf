// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Domain.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Domain.lxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Domain.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Topology;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Measurement;

/// <summary>
/// Arc iterator over the boundary of a face: the edges of the face, forward, skipping INTERNAL and EXTERNAL edges after
/// the first, in an undigested order.
/// </summary>
/// <remarks>
/// A working object, as OCCT's (an explorer): its iteration methods change it. Kerf (decision 2257): a domain made to
/// close gaps gives, after the face's edges, an arc across each gap its boundary has inside a vertex's tolerance
/// (<see cref="GapClosures"/>); OCCT's has none, and neither has one made without.
/// </remarks>
internal sealed class Domain
{
    private Explorer _explorer;
    private readonly bool _closeGaps;
    private readonly double _smallestGap = global::Kerf.Engine.Foundation.Precision.Confusion();
    private List<Edge>? _closures;
    private int _closure;

    /// <summary>An empty domain.</summary>
    public Domain() => _explorer = new Explorer();

    /// <summary>An empty domain, which closes the gaps of the faces it's given if <paramref name="closeGaps"/> says so.</summary>
    public Domain(bool closeGaps)
    {
        _explorer = new Explorer();
        _closeGaps = closeGaps;
    }

    /// <summary>
    /// An empty domain that closes the gaps of the faces it's given longer than <paramref name="smallestGap"/>, where that is
    /// below the model's precision at every vertex (<see cref="GapClosures.SmallestGap(in Shape)"/>; decision 90401, placeholder).
    /// </summary>
    public Domain(bool closeGaps, double smallestGap)
        : this(closeGaps) => _smallestGap = smallestGap;

    /// <summary>The domain of the face.</summary>
    public Domain(in Face f) => _explorer = new Explorer(f.Oriented(Forward), ShapeKind.Edge);

    /// <summary>Initializes the domain with the face.</summary>
    public void Init(in Face f)
    {
        _explorer.Init(f.Oriented(Forward), ShapeKind.Edge);
        _closures = _closeGaps ? GapClosures.Of(f, _smallestGap) : null;
        _closure = 0;
    }

    /// <summary>True if there is another arc of curve in the list.</summary>
    public bool More() => _explorer.More() || (_closures is not null && _closure < _closures.Count);

    /// <summary>A domain of its own over <paramref name="f"/>, closing gaps as this one does (decision 3091).</summary>
    public Domain Restarted(in Face f)
    {
        var domain = new Domain(_closeGaps, _smallestGap);
        domain.Init(f);
        return domain;
    }

    /// <summary>Restarts the exploration of the face already set.</summary>
    public void Init()
    {
        _explorer.ReInit();
        _closure = 0;
    }

    /// <summary>The current edge.</summary>
    public Edge Value() => _explorer.More() ? ShapeCasts.Edge(_explorer.Current()) : _closures![_closure];

    /// <summary>Moves to the next FORWARD or REVERSED edge.</summary>
    public void Next()
    {
        if (!_explorer.More())
        {
            _closure++;
            return;
        }

        // skip INTERNAL and EXTERNAL edges
        _explorer.Next();
        while (_explorer.More())
        {
            Orientation or = _explorer.Current().Orientation;
            if ((or == Forward) || (or == Reversed))
            {
                return;
            }

            _explorer.Next();
        }
    }
}
