### Small follow-ups (unit FOLLOWUPS)

- **`Wire.Stitch`'s failure says what to do in Kerf.Modeling's words:** "Stitch adds this wire's edges, then the
  other's, each meeting the wire so far; `Wire.Make` takes edges in any order", where it relayed the kernel's advice,
  which names the kernel's own calls. The code (`construction.wire-not-connected`), the values and
  the rest of the message are the kernel's, as before.
- **`FilletRadiusBound` beside a wall of revolution cut at a tilt is 3 to 11 times faster**
  (kernel decision 49001), with the same limits and results: a torus cut 2° off square, 4.2 s to 0.41 s.
