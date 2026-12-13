namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

/// <summary>
/// The kernel's loft (ThruSections) as 0.11's <c>Operations.Loft(sections, ruled, clean)</c> built it for sections without
/// holes: each section's faces' outer wires (a vertex as itself), lofted into a solid and cleaned. That entry is gone
/// (decision 90103: <see cref="Operations.Loft(IEnumerable{Shape}, ModelLoftOptions?)"/> is the one loft); this keeps the
/// geometry of tests whose subject is not the loft (fillets, chamfers, records on spline faces) as it was.
/// </summary>
internal static class KernelLoft
{
    public static Part Of(IEnumerable<IShape> sections, bool ruled = false)
    {
        var wires = new List<Shape>();
        foreach (var section in sections.Select(x => x.AsShape()))
            if (section.TryAs<Vertex>(out _))
                wires.Add(section);
            else
                foreach (var face in section.Faces())
                    wires.Add(face.OuterWire().ValueOrFailure());
        return new Part([TopoUtil.MakeLoft(wires, true, ruled, recoverable: true, forResult: true).Clean()]);
    }
}
