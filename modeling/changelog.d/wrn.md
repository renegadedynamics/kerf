### Changed: `modeling.tolerance-large` only where the result needed the large default (lane WRN)

- **A large default tolerance is warned of only where the result's stated deviation can't show it held closer**
  (decision 99101, the owner's ruling of 21 Dec). Before, every patch, network, projected and section curve over about
  100 mm across warned, as their default (1e-5 of their size) passed 1e-3 mm, however close the result was: a 200 mm
  plane patch, deviation 2.8e-14, was warned of. Now a patch (its deviation `Measured`) is warned of only where its
  deviation is past `ModelingTolerances.WarningThreshold` too. Networks, projected and section curves, whose deviations are
  `AtLeast` (a coarser search; the truth may be larger), still warn past the threshold, as before. A tolerance given is
  never warned of; operations stating no deviation (fillet, chamfer, sweep, loft, offset, hollow, thicken, sewing,
  `ToSplines`) and failures warn as before.
- The warning's message names the deviation reached (or says the figure is at least that, or that none is stated), and
  it carries the value `deviation` where a figure is stated.
