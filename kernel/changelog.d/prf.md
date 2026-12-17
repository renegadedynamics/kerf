### Faster: corner fillings' proof against their boundaries (lane PRF; needs the owner's ruling)

- **A fillet's three-edge corners prove their fillings within their edges with feet found locally** (decision 92203).
  The global projection is now kept for when the local search fails, and the old proof for any boundary not proved
  within. SolidCraft's part 37 (a pyramid's 8 edges filleted) went from about 4,000 global projections to about 57.
- **It removes false warnings.** Some corner-stray warnings came from a global projection that had missed the nearest
  point, with figures of up to 0.007 mm where the filling lies within 1e-10. They are no longer given.
