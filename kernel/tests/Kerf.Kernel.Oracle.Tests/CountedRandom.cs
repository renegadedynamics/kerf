// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// A seeded <see cref="Random"/> whose draws are counted, so a test that passes over a known item of its recording
/// (<see cref="Tape.Item"/>, decision 5006) can draw on from where the recording's run was after it. Each member draws
/// one sample of the generator: <see cref="Random.Next(int, int)"/> does for a range under 2^31, as every range here is.
/// </summary>
internal sealed class CountedRandom(int theSeed) : Tape.IDraws
{
    private readonly Random myRandom = new(theSeed);

    public long Draws { get; private set; }

    public double NextDouble()
    {
        Draws++;
        return myRandom.NextDouble();
    }

    public int Next(int theMax)
    {
        Draws++;
        return myRandom.Next(theMax);
    }

    public int Next(int theMin, int theMax)
    {
        Draws++;
        return myRandom.Next(theMin, theMax);
    }

    public void DrawTo(long theDraws)
    {
        if (theDraws < Draws)
        {
            throw new InvalidOperationException($"{Draws} values already drawn, past the {theDraws} recorded");
        }
        while (Draws < theDraws)
        {
            NextDouble();
        }
    }
}
