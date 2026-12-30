// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>A fillet refused for nothing but patches near enough to be kept where nothing else builds it, to be made again with them (decision 95903).</summary>
/// <param name="solid">What it is of.</param>
/// <param name="specs">Its edges and radii, as settled.</param>
/// <param name="refused">What ChFi3d built and refused; null where it reported something as it was built (<see cref="InexactFits"/>, <see cref="BoxFallbacks"/>,
/// <see cref="WalkBounds"/>), so that it is built again and the result warns of it.</param>
/// <param name="patches">Whether corners of both kinds were left to ChFi3d's patch.</param>
internal sealed class KeptPatches(Shape solid, EdgeFillet[] specs, MakeFillet? refused, bool patches)
{
    private MakeFillet? _refused = refused;

    /// <summary>Whether corners of both kinds are left to ChFi3d's patch as well, as in the try that was refused.</summary>
    public bool Patches => patches;

    /// <summary>The fillet with those patches kept, from what was built already, where this is the same one; null where it isn't, or has been taken.</summary>
    public MakeFillet? Take(Shape of, EdgeFillet[] by)
    {
        if (_refused is not { } fillet || !of.IsSame(solid) || of.Orientation != solid.Orientation || !by.SequenceEqual(specs))
        {
            return null;
        }
        _refused = null;
        fillet.KeepNearPatches();
        return fillet;
    }
}
