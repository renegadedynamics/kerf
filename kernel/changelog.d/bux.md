### Fixed: Booleans of round wires and rings that ignored each other (lane BUX, issues 207 and 224)

- **Fixed: a bent round wire sunk into a ring could come out of a union as two solids, and a cut could take nothing off,
  with no error** (decision 84801). Where the curve in which two tori cross ran over a seam, its short piece past the seam
  could be missed. It is now found. OCCT 8.0.1 has the same fault.
- **Fixed: a straight wire through a ring could be left out of the union, or its hole not cut, where the ring's seam runs
  through the crossing** (issue 224; decisions 84801 and 84805). The same mend finds the short piece past the seam where a
  cylinder, cone or sphere crosses a torus or a spline surface. A line that stopped at a point another line had marked could
  also end on the wrong line, 3.0 away on a ring of 40 by 1.5; it now ends where it stopped. OCCT has this fault as well.
- **Fixed: a union of several solids could leave one of them whole through the others, with no error** (issue 224; decision
  84804): the check compares the volumes of all the inputs together, so what one tool shared hid what another didn't. It now
  also fails (`kerf.invalid-result`) where two solids of the result go through each other, unless the overlap is thinner than
  about 0.2% of the smaller solid's size, or a small corner.
- **Fixed: a small ring cut from, joined to or crossed with a larger one could take 7.13 too much**, by where its seam lay
  (issue 235; decision 84801).
- **Fixed: a small ball cut from the side of an oval bar could run on without end** (issue 241; decision 84802). It is now
  refused in about 2 s (`boolean.section-edge-lost`); the right cut still isn't made.
- **Fixed: a ring round an oval bar could be joined at one end of the oval only** (issue 243; decision 84801). Its cut, union
  and common are right.
- **Fixed: a ball half in a bar could be taken whole, and one of four ball feet left unjoined, with no error** (issues 242 and
  244; decision 84802). Both now fail with `boolean.section-edge-lost`; the feet joined one after another are right.
- **A ring and a shank as thick as its tube** (issue 248; decision 84802): rings of 8 by 2 and 12 by 3 now fail, and one of 8
  by 1 is right.
- **Known limit:** a union of several can still lose part of one tool with nothing said: a ring against a cylinder's side, with
  a pin elsewhere (one row of issue 236). Join them one at a time.
- **Fixed: a pipe shell round a right corner could leave the two tubes untrimmed, through each other** (decision 84801), where
  they cross over their seams, as an elliptic profile's can. OCCT 8.0.1 does this too.
- **A union, cut, common, split or partition whose faces cross but aren't divided there now fails**
  (`boolean.section-edge-lost`, checked or not; decision 84802). Before, the edge could be in the result without dividing
  anything, and the check took it for kept. Splits and partitions are now checked too, and an unchecked section fails where
  its curve stops while the faces go on crossing.
- **New warning `boolean.section-edge-undecided`** (`BooleanDiagnostics.SectionEdgeUndecided`; decision 84802): two faces cross
  where the result isn't divided, but the parts there are too thin to say whether anything is missing. The result stands.
- **Results change:** some Booleans that succeeded now fail. In nearly all we found, the earlier result was wrong; a few were
  right to within a sliver that wasn't divided (6e-7 of volume and less), or came from an input with very loose tolerances.
  Many more that failed, or were wrong, are now right.
- **Upgrading: if a Boolean that succeeded now fails with `boolean.section-edge-lost`**, its earlier result most
  likely wasn't divided where the message says the faces cross. So don't go back to the old result: compare its
  volume with what you expect. To get a right one:
  - leave `CheckResult` on, the default: a checked union, cut or common is made again in other ways before it fails;
  - look at the point the message names, and move or resize one input a little if the faces there only graze each other
    or nearly coincide;
  - if an input carries loose tolerances (an imported file with 1e-3 of its size, say), heal it or tighten them first;
  - try a small `FuzzyTolerance`, or cut and join in another order.
  - `TryGetInvalid` still gives the result as it was made, if you want to look at it.
- **Known limits** (decision 84803): a union with `CheckResult = false` can still take a solid that touches another for a hole
  in it. The checked union, the default, was right or refused in each case found.
