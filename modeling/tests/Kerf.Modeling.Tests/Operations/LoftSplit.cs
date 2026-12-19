namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

/// <summary>
/// Lofts made as decision 2712 cut them, a face between each two breakpoints, with the joins of decisions 94601 and 94602
/// turned off: for the tests that pin the columns' poles to the bit (their hashes read each face's surface), whose faces
/// a joined loop would merge. The joined faces are checked against these, surface by surface, in
/// <see cref="LoftOneFaceTests"/>.
/// </summary>
internal static class LoftSplit
{
    public static T Made<T>(Func<T> make)
    {
        var was = ControlledLoft.JoinsOff.Value;
        ControlledLoft.JoinsOff.Value = true;
        try
        {
            return make();
        }
        finally
        {
            ControlledLoft.JoinsOff.Value = was;
        }
    }
}
