### Faster: Booleans on many-faced parts (lane PRF3)

- **An operation's lineage explores each shape's sub-shapes once** (decision 94102): a cut asked for the target's five
  times and the result's twice. Lineage, tags and `Select` answers are the same.
- Together with the kernel's two changes (decisions 94103 and 94104), the 81 cuts of a perforated plate take about
  7% less time (2.60 s to 2.41 s, median of three interleaved rounds), with the same results bit for bit.
