- **Results change: fillets, sweeps and helices are fitted to 1e-5 by default, from 1e-4** (decision 93201):
  `FilletTolerances.Approximation3D`, `SweepOptions.Tolerance` and `HelixOptions.Tolerance`. A cylinder-to-cylinder
  round comes 1.5e-6 from its true surface instead of 1.0e-5, a tube along a helix 9e-7 instead of 2.2e-5, at no
  measured cost; fitted surfaces have somewhat more poles (the round 531 → 669, the tube 132 → 204), and volumes and
  pinned hashes of such results move accordingly.
- **Fixed: a swept face stated a tolerance of 1e-7 however far its fitted surface was from the true sweep** (decision
  93202): it now states the error its fit reached, as do its edges and vertices. A fillet's surface states its fit's error
  plus the tolerance its sections were solved to, which OCCT left out: a round fitted to 1e-6 stated 6.3e-7 at 1.1e-6
  off.
