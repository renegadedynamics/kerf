// Kerf: the faces' classifiers one operation's Boolean checks hand on to the next (not a port of an OCCT file; decision 3124).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Properties;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Intersection.CurveSurface;
using Kerf.Engine.Numerics;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Classification;

/// <summary>
/// The faces' intersectors and 2D classifiers that one operation's Boolean checks hand on, each check to the next, for as
/// long as the operation's scope is open (<see cref="Kerf.Booleans.BooleanChecks.Use"/>, decision 3124). A
/// check that remakes a Boolean asks the same inputs again, and a result that is made again keeps many of the first one's
/// faces, so the next check would otherwise make each of those faces' work again.
/// </summary>
/// <remarks>
/// <para>
/// A check takes a face's work out when it first asks the face (<see cref="Take"/>, <see cref="Take2D"/>) and uses it alone,
/// as one it made (<see cref="FaceIntersectors"/>, decision 3028; <c>BooleanVolumes.FaceClassifiers</c>, 3029); at its end,
/// one that finished cleanly puts back what it held (<see cref="Keep"/>), in place of everything here before. So what's held
/// between checks is one check's work at most, and two checks at once never share a face's: the second finds it gone and
/// makes its own. Nothing here is used by two threads at once, and nothing waits but for the lock round a take or a keep.
/// </para>
/// <para>
/// What is put back is only what can't have changed and has nothing left to say: the work of a face whose TShape was frozen
/// (and so its whole graph, its surfaces and curves) when the work was made, outside a working overlay (where a frozen
/// TShape can read as its working copy; <see cref="KeptClassifiers"/>' rule), from a check that ran to its end, met no
/// failure in a classification, and saw no report made to the scopes an operation warns from (<see cref="ScopeReports"/>):
/// work whose making reported would report again when made again, and read again it wouldn't. It is put back with the
/// settings it was made under, and a check under others doesn't use it (<see cref="Fits"/>).
/// </para>
/// <para>
/// When the operation's scope ends, everything held is dropped (<see cref="Close"/>), and a check still running then puts
/// back nothing: nothing outlives the operation (the owner's ruling for the bottle lane, decision 3025).
/// </para>
/// </remarks>
internal sealed class CheckWork
{
    // Taken round every read and write of what follows: a plain object, never a Lock (decision 2476: a contended Lock fails
    // in multithreaded WebAssembly), and private, so that nothing else (a test holding the work) can take it
    private readonly object _gate = new();

    // IsEqual: the same TShape, placement and orientation
    private Dictionary<Shape, CurveSurfaceIntersector>? _intersectors;
    private Dictionary<Shape, FaceClassifier2D>? _classifiers;

    // What each face contributes to the volume about the two points last asked of, those points, and the settings then (decision 89214)
    private Dictionary<Shape, (double AboutLow, double AboutHigh)>? _contributions;
    private (Point3D Low, Point3D High, Settings Under) _about;

    // For the tests: contributions read back in this process
    internal static int s_contributionsRead;

    // The settings what's held was made under
    private Settings _settings;
    private bool _closed;

    /// <summary>Whether the operation's scope has ended.</summary>
    internal bool IsClosed
    {
        get
        {
            lock (_gate)
            {
                return _closed;
            }
        }
    }

    /// <summary>The faces' intersectors and 2D classifiers held now, for the tests.</summary>
    internal (int Intersectors, int Classifiers) Held
    {
        get
        {
            lock (_gate)
            {
                return (_intersectors?.Count ?? 0, _classifiers?.Count ?? 0);
            }
        }
    }

    /// <summary>
    /// Whether a check starting now may take work from here and put it back: the scope open, outside a working overlay, and
    /// under the settings what's held was made under (the context's, and the tests' native and undone scopes, which can change
    /// what's made).
    /// </summary>
    internal bool Fits()
    {
        if (WorkingOverlay.Current is not null)
        {
            return false;
        }
        Settings now = Settings.Now();
        lock (_gate)
        {
            return !_closed && (_intersectors is null && _classifiers is null || _settings == now);
        }
    }

    /// <summary>The intersector of <paramref name="face"/> an earlier check put back, taken out; null for none.</summary>
    internal CurveSurfaceIntersector? Take(in Face face)
    {
        lock (_gate)
        {
            return _intersectors is { } held && held.Remove(face, out CurveSurfaceIntersector? taken) ? taken : null;
        }
    }

    /// <summary>The 2D classifier of <paramref name="face"/> an earlier check put back, taken out; null for none.</summary>
    internal FaceClassifier2D? Take2D(in Face face)
    {
        lock (_gate)
        {
            return _classifiers is { } held && held.Remove(face, out FaceClassifier2D? taken) ? taken : null;
        }
    }

    /// <summary>
    /// What <paramref name="face"/> contributes to the volume about each of the two points, as an earlier check integrated it
    /// (decision 89214); null for none. A check made again, or made of the result cleaned, asks about the same corners of the
    /// same box, of the inputs' faces and those the result kept.
    /// </summary>
    internal (double AboutLow, double AboutHigh)? Contribution(in Face face, in Point3D low, in Point3D high)
    {
        Settings now = Settings.Now();
        lock (_gate)
        {
            if (_contributions is not { } held || !IsAbout(low, high, now) || !held.TryGetValue(face, out (double, double) kept))
            {
                return null;
            }
            Interlocked.Increment(ref s_contributionsRead);
            return kept;
        }
    }

    /// <summary>Holds what faces contribute about two points, in place of those about any other two; nothing once the scope has ended.</summary>
    internal void KeepContributions(List<(Face Face, double AboutLow, double AboutHigh)> made, in Point3D low, in Point3D high)
    {
        Settings now = Settings.Now();
        lock (_gate)
        {
            if (_closed)
            {
                return;
            }
            if (_contributions is null || !IsAbout(low, high, now))
            {
                (_contributions, _about) = (new Dictionary<Shape, (double, double)>(EqualityComparer<Shape>.Default), (low, high, now));
            }
            foreach ((Face face, double aboutLow, double aboutHigh) in made)
            {
                _contributions[face] = (aboutLow, aboutHigh);
            }
        }
    }

    private bool IsAbout(in Point3D low, in Point3D high, Settings now) => _about.Under == now && SameBits(_about.Low, low) && SameBits(_about.High, high);

    private static bool SameBits(in Point3D a, in Point3D b) =>
        BitConverter.DoubleToInt64Bits(a.X) == BitConverter.DoubleToInt64Bits(b.X)
        && BitConverter.DoubleToInt64Bits(a.Y) == BitConverter.DoubleToInt64Bits(b.Y)
        && BitConverter.DoubleToInt64Bits(a.Z) == BitConverter.DoubleToInt64Bits(b.Z);

    /// <summary>
    /// What a check that finished cleanly held, made under the settings in force now, for the next check, in place of
    /// everything held before; nothing once the scope has ended.
    /// </summary>
    internal void Keep(Dictionary<Shape, CurveSurfaceIntersector> intersectors, Dictionary<Shape, FaceClassifier2D> classifiers)
    {
        Settings now = Settings.Now();
        lock (_gate)
        {
            if (!_closed)
            {
                (_intersectors, _classifiers, _settings) = (intersectors, classifiers, now);
            }
        }
    }

    /// <summary>Drops everything held, and anything put back after: the end of the operation's scope.</summary>
    internal void Close()
    {
        lock (_gate)
        {
            _closed = true;
            (_intersectors, _classifiers, _contributions) = (null, null, null);
        }
    }

    /// <summary>
    /// Whether a face's work, made now, may be put back: its TShape frozen, and no working overlay open, where a frozen TShape
    /// can read as its working copy. A check starts and ends outside one (<see cref="Fits"/>), but one opened and closed within
    /// it would otherwise let work made under it go on; <c>CurveSurfaceIntersector</c> keeps its 2D tolerances by the same rule.
    /// </summary>
    internal static bool Keepable(in Face face) => face.TShape() is { IsFrozen: true } && WorkingOverlay.Current is null;

    // The context and the tests' scopes that change what the engine makes (the native roots and inflections, the fixes
    // undone): compared by identity and value. Left out on purpose, as only tests set them and none inside a scope a check
    // compares against: CurveSurfaceIntersector.s_boxUnknown (what a face's box is; a box it makes unknown reports through
    // BoxFallbacks, which blocks the put-back anyway), CurveSurfaceIntersector.s_parallelCarriedOver (Perform's flags),
    // SolidExplorer.s_indexFrom and RayProof.s_proveNothing. A setting added later that changes what a face's work holds,
    // and that a caller can set, belongs here
    private readonly record struct Settings(Kerf.Engine.Foundation.OperationContext Context, bool Roots, bool Inflections, bool Undone)
    {
        public static Settings Now() =>
            new(Kerf.Engine.Foundation.OperationContext.Current, NativeSampledRoots.IsNative, NativeInflections.IsNative, UndoneFixes.AreUndone);
    }
}
