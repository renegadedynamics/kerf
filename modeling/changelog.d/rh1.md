### Changed

- **Fixed: `Subtract` could run without end, deaf to cancellation, on a small round hole through the rounded rim of a
  large thin ring** (kernel decision 89402). It now finishes (up to two minutes on the case found, a ring of radius 500 with a rim
  round of 0.05) with the right result, and stops within a fraction of a second of `Cancellation` being asked. No
  other cut's result changes.
- **Fixed: `Fillet` could return a part with a boss missing**, valid and with no warning, where the round of a pocket's
  floor and the round of the boss's foot just touch (kernel decisions 89403, 89404). It is now refused
  (`modeling.fillet-failed`); with the rounds apart it builds as before. Fillets are also checked for a volume that
  moved the wrong way for their edges (concave edges only add, convex only take), and chamfers for the same on edges
  between flat faces.
