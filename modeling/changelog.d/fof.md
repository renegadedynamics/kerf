### Fixed: `Fillet` beside another fillet it overlaps (lane FOF)

- **Fixed: `Fillet` at the foot of a boss, close to another whose foot was rounded already, could give a part that counted what the
  two fillets share twice**, valid and without a word (kernel decision 87102). It now gives the right part or fails with
  `modeling.fillet-failed`, whose message says that the two overlap and couldn't be joined. Making the larger fillet first
  often builds. The same goes for the rims of two holes.
- **The fillets of two round bosses that overlap can be made in one call**; they had to be made one after the other.
- The guide says which part to expect: the two fillets joined with a crease, or the smaller's ball rolled on up the larger's foot.
