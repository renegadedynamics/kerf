- **Operations whose Booleans are checked several times are quicker, with the same results** (the kernel's decisions
  56201 to 56203): each operation's Boolean checks (of the result as cleaned and as made, of each Boolean made again
  after a check failed, of each of several Booleans in one call) hand each other the work they built for each face,
  and drop it when the operation returns. Each result, warning and error is the same, bit for bit, and a held result
  keeps no more memory. A call that makes one Boolean, checked once, is unchanged.
