# Rules for helper agents

The standing rules given to the helper agents that work on Kerf, each phase's units read before their own brief.
`common-rules-19.md` holds phase 19's, the current ones. A new phase's rules go beside them, as
`common-rules-<phase>.md`, and the brief names the file to read.

Phases 15 to 18 had their own (`common-rules-15.md` to `common-rules-18.md`), kept outside the repository with the
owner's working scripts before those moved here (decision 32301); they aren't needed now, as each phase's rules
repeat what still holds of the last.

The rules name folders on the owner's machine, where the helpers run: the main checkout, the folder of worktrees, Swarf's
checkout and the folders not to touch. The tools they name are in the repository: `kernel/tools/merge/README.md`
describes the PR and merge tooling and the working folders, `kernel/tools/quiet-release.sh` the corpus run.
