### Fixed: a point lost by STEP, and glTF contents passed over in silence (lane SWI5)

- **`Step.Write` lost a point nested in a compound with a face or a curve**, with nothing said (GitHub issue 129,
  decision 83501). It is now written. A piece with no STEP form, such as an edge with no curve, is still left out, and
  now said with the warning `exchange.part-not-written`.
