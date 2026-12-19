### Fixed: a fillet that threw instead of returning a result (lane FIN)

- **A fillet whose corner filling couldn't be bounded no longer throws** (decision 97301). On a capped tube on rational
  circles with extreme weights, a fillet of a cap edge threw "the value 'largest' must be a finite number" from its
  corner warning. A corner whose distance from its edges has no finite proved bound is now said as unmeasured, with its
  tolerance, as other unproved approximations are. The same guard now covers a bridge curve's continuity failure at an
  end where the curve has no direction (it threw the wrong exception) and a sweep's measure against its sections.
