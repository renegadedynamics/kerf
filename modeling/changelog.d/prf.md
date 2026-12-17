### Faster: small operations (lane PRF)

- **`FillOutline` is about twice as fast** (decision 92201): its check that no edge given was left out of the face no
  longer measures distances for an edge the face holds on the same curve (four lines: 1.15 ms, now 0.63 ms). The faces,
  edges and errors are the same.
- **Every operation's record of what it made reads its result's and inputs' sub-shapes with less work** (decision
  92202). The records, tags and `Select` answers are the same.
