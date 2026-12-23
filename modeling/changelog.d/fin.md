### Fixed: a fillet that threw

- **`Fillet` no longer throws on a corner filling it can't bound** (decision 97301; see the kernel's CHANGELOG): the
  corner is said as unmeasured, with its tolerance.
