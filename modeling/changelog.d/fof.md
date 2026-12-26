### Fixed: `Fillet` beside another fillet it overlaps (lane FOF)

- **Changed: the fillets at the feet of two bosses that overlap are always the two joined, with a crease between them**, whichever you make first and in one
  call or two (kernel decision 87101). With the larger first the smaller could run on up it instead, and the part could change from one to the other
  as you moved a boss. The same goes for the rims of two holes.
- **Fixed: such a fillet could count what the two share twice**, valid and without a word (kernel decision 87102). It now gives the right
  part or fails with `modeling.fillet-failed`, whose message says that the two overlap and couldn't be joined. That is mostly where they only just
  overlap: a radius a tenth larger often joins, and one a tenth smaller is often clear.
- **The fillets of bosses or holes that overlap can be made in one call**, round, square or slots; they had to be made one after the other.
- The guide says which part to expect.
