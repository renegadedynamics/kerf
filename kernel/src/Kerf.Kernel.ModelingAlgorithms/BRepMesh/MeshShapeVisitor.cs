// Port of: src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_ShapeVisitor.hxx
// Port of: src/ModelingAlgorithms/TKMesh/BRepMesh/BRepMesh_ShapeVisitor.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2016-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Healing.Analysis;
using Kerf.Engine.Healing.Extend;
using Kerf.Engine.Meshing.Model;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Engine.Meshing.Model.StatusModel;
using static Kerf.Topology.Orientation;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Builds the discrete model of a shape by adding its faces and free edges: each face with its wires, the outer one
/// first, each wire's edges in the order ShapeAnalysis_Wire finds in the face's parametric space.
/// </summary>
/// <remarks>
/// Only reads the shape (ShapeAnalysis' checks work on frozen shapes, decision 515), except
/// <see cref="BrepTools.Update(in Face)"/>, which marks an unfrozen face checked after updating its UV points,
/// as in OCCT, and does nothing on a frozen face.
/// </remarks>
internal class MeshShapeVisitor : ShapeVisitor
{
    private readonly ModelModel _model;
    private readonly Dictionary<Shape, int> _dEdgeMap;

    /// <summary>A visitor filling the model.</summary>
    public MeshShapeVisitor(ModelModel model)
    {
        _model = model;
        _dEdgeMap = new Dictionary<Shape, int>(ShapeHasher.Instance);
    }

    /// <summary>Adds the edge to the model, once.</summary>
    public override void Visit(in Edge edge)
    {
        if (!_dEdgeMap.ContainsKey(edge))
        {
            _model.AddEdge(edge);
            _dEdgeMap[edge] = _model.EdgesNb() - 1;
        }
    }

    /// <summary>
    /// Adds the face to the model with its wires, the outer one first. A face whose outer wire can't be ordered gets
    /// <see cref="Failure"/>; an inner wire that can't is skipped, with
    /// <see cref="UnorientedWire"/>.
    /// </summary>
    public override void Visit(in Face face)
    {
        BrepTools.Update(face);
        FaceModel dFace = _model.AddFace(face);

        // Outer wire should always be the first in the model.
        Wire outerWire = OuterWire(face);
        if (!AddWire(outerWire, dFace))
        {
            dFace.SetStatus(StatusModel.Failure);
            return;
        }

        Explorer wireIt = new(face, ShapeKind.Wire);
        for (; wireIt.More(); wireIt.Next())
        {
            Wire wire = ShapeCasts.Wire(wireIt.Current());
            if (wire.IsSame(outerWire))
            {
                continue;
            }

            if (!AddWire(wire, dFace))
            {
                // If there is a failure on internal wire, just skip it.
                // The most significant is an outer wire.
                dFace.SetStatus(StatusModel.UnorientedWire);
            }
        }
    }

    // Kerf (decision 84405): ShapeAnalysis' outer wire, the first of no negative area in the parameters or else the last, unless
    // another of the face's wires bounds it. That area joins each edge to the next in the wire's list, so a sound outer wire
    // whose edges aren't listed in turn, as a Boolean leaves one, can come out negative, and a wire of internal edges, which
    // bounds nothing, was then meshed as the face's outline. Where the wire found bounds nothing, or bounds a hole, the first
    // with a positive area is taken, each edge's part of it summed by itself, which their order doesn't change. Only on a face
    // with a wire of internal edges: on another the wrong wire first changes only the nodes' order, and the mesh is OCCT's
    private static Wire OuterWire(in Face face)
    {
        Wire found = ShapeAnalysisAnalysis.OuterWire(face);
        Face forward = face;
        forward.Orient(Forward);
        Explorer wires = new(forward, ShapeKind.Wire);
        bool any = false;
        for (; wires.More() && !any; wires.Next())
        {
            any = IsInternal(wires.Current());
        }

        if (!any || Area(found, forward) > 0)
        {
            return found;
        }

        for (wires.Init(forward, ShapeKind.Wire); wires.More(); wires.Next())
        {
            Wire wire = ShapeCasts.Wire(wires.Current());
            if (Area(wire, forward) > 0)
            {
                return wire;
            }
        }

        return found;
    }

    // Whether no edge of the wire bounds the face
    private static bool IsInternal(in Shape wire)
    {
        for (Explorer edges = new(wire, ShapeKind.Edge); edges.More(); edges.Next())
        {
            if (edges.Current().Orientation is Forward or Reversed)
            {
                return false;
            }
        }

        return true;
    }

    // The area a wire bounds in the face's parameters, positive to its left; an internal edge bounds none
    private static double Area(in Wire wire, in Face face)
    {
        double area = 0.0;
        NCollection_Sequence<Point2D> points = new();
        for (Explorer edges = new(wire, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (edge.Orientation is not (Forward or Reversed) || Tool.CurveOnSurface(edge, face, out double first, out double last) is not { } curve)
            {
                continue;
            }

            points.Clear();
            CurveAnalysis.GetSamplePoints(curve, first, last, points);
            double part = 0.0;
            for (int i = 2; i <= points.Length(); i++)
            {
                Point2D p = points.Value(i - 1), q = points.Value(i);
                part += (p.X - q.X) * (p.Y + q.Y) / 2;
            }

            area += edge.Orientation == Reversed ? -part : part;
        }

        return area;
    }

    // Adds wire to face discrete model.
    private bool AddWire(in Wire wire, FaceModel dFace)
    {
        if (wire.IsDefault)
        {
            return false;
        }

        ExtendWireData wireData = new(wire, true, false);
        WireAnalysis wireTool = new(wireData, dFace.GetFace(), global::Kerf.Engine.Foundation.Precision.Confusion());

        WireOrderAnalysis orderTool = new();
        wireTool.CheckOrder(orderTool, true, false);
        if (wireTool.LastCheckStatus(ExtendStatus.Fail))
        {
            return false;
        }

        if (wireTool.LastCheckStatus(ExtendStatus.DONE3))
        {
            dFace.SetStatus(StatusModel.UnorientedWire);
        }

        int edgesNb = orderTool.EdgeCount;
        if (edgesNb != wireData.EdgeCount)
        {
            return false;
        }

        WireModel dWire = dFace.AddWire(wire, edgesNb);
        for (int i = 1; i <= edgesNb; ++i)
        {
            int edgeIndex = orderTool.Ordered(i);
            Edge edge = wireData.Edge(edgeIndex);
            if (edge.Orientation != External)
            {
                EdgeModel dEdge = _model.GetEdge(_dEdgeMap.GetValue(edge));

                dEdge.AddPCurve(dFace, edge.Orientation);
                dWire.AddEdge(dEdge, edge.Orientation);
            }
        }

        return true;
    }
}
