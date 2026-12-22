// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass/BRepClass_FClassifier.hxx
// Port of: src/ModelingAlgorithms/TKTopAlgo/BRepClass/BRepClass_FClassifier.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1992-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification.Topological;
using Kerf.Engine.Foundation;

using Kerf.Engine.Intersection.TwoD;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Classification;

/// <summary>Classifies a 2D point in a face explored by a <see cref="FaceExplorer"/>.</summary>
/// <remarks>A working object (decision 21). The body is TopClass_FaceClassifier's (decision 285).</remarks>
internal class FClassifier
{
    protected readonly FClass2dOfFClassifier _classifier = new();
    protected ClassifierEdge _edge = new();
    protected double _edgeParameter;
    protected Position2D _position;
    protected bool _rejected;
    protected bool _nowires;
    private bool _untold, _undecided; // Kerf: see FaceExplorer.IsUndecided; and the point isn't at a corner

    /// <summary>An undefined classifier.</summary>
    public FClassifier()
    {
        _edgeParameter = 0.0;
        _rejected = false;
        _nowires = true;
    }

    /// <summary>Classifies <paramref name="p"/> with the tolerance <paramref name="tol"/> in the face explored by <paramref name="f"/>.</summary>
    public FClassifier(FaceExplorer f, in Point2D p, double tol)
    {
        _edgeParameter = 0.0;
        _rejected = false;
        _nowires = true;
        Perform(f, p, tol);
    }

    /// <summary>Classifies <paramref name="p"/> with the tolerance <paramref name="tol"/> in the face explored by <paramref name="f"/>.</summary>
    public void Perform(FaceExplorer f, in Point2D p, double tol)
    {
        Point2D at = p;
        f.Rescale(ref at, ref tol);
        TopologicalFaceClassifier.Perform(out _rejected,
                                        ref _nowires,
                                        _classifier,
                                        ref _edge,
                                        ref _position,
                                        ref _edgeParameter,
                                        f,
                                        at,
                                        tol);
        _untold = f.IsUndecided(_nowires);
        _undecided = _untold && !f.IsAtCorner(at, tol);
    }

    /// <summary>
    /// The result of the classification. Kerf (decision 89555): ON where corners are avoided and no half-line told the side,
    /// never a side nothing showed.
    /// </summary>
    public Containment State() => _untold ? Containment.On : TopologicalFaceClassifier.State(_rejected, _nowires, _classifier);

    /// <summary>Kerf (decision 89555): the state is ON because no half-line told the side, not because the point is on an edge.</summary>
    internal bool IsUndecided => _undecided;

    /// <summary>True when the state was found by a rejection: it is OUT.</summary>
    public bool Rejected() => _rejected;

    /// <summary>True if the face has no wire: the state is IN.</summary>
    public bool NoWires() => _nowires;

    /// <summary>The edge that decided the classification; when the state is ON, the edge holding the point.</summary>
    /// <exception cref="DomainErrorException">The point was rejected.</exception>
    public ClassifierEdge Edge() => TopologicalFaceClassifier.Edge(_rejected, _edge);

    /// <summary>The parameter on <see cref="Edge"/> that decided the classification.</summary>
    /// <exception cref="DomainErrorException">The point was rejected.</exception>
    public double EdgeParameter() => TopologicalFaceClassifier.EdgeParameter(_rejected, _edgeParameter);

    /// <summary>The position of the point on <see cref="Edge"/>.</summary>
    public Position2D Position() => _position;
}
