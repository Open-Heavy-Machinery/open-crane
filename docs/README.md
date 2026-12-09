# open-crane's documents

The [README](../README.md) says what open-crane is and how to try it. This page lists everything else.

## Using open-crane

| Document | What it holds |
|---|---|
| [model.md](model.md) | the crane in MuJoCo: quick start, files, controls, the model, tests, pitfalls, known limits, sources and estimates |
| [with-open-crank.md](with-open-crank.md) | running it with open-crank: the puppet view, the MuJoCo crane as its peer, the virtual cab, step by step |
| [cosim.md](cosim.md) | the MuJoCo crane as open-crank's peer: the model, the link, the view and what the tests measured |
| [puppet-view.md](puppet-view.md) | the puppet view: the mapping between the two cranes, its limits and its tests |
| [cab.md](cab.md) | the virtual cab: its controls, its instruments, where the layout comes from and what the tests measured |
| [troubleshooting.md](troubleshooting.md) | what goes wrong, and what to do |

## For developers

What changed, what is next and why, for whoever works on open-crane. None of it is needed to use it.

| Document | What it holds |
|---|---|
| [CONTRIBUTING.md](../CONTRIBUTING.md) | how to check that the simulation still works before a pull request, and the rules that keep it working |
| [ROADMAP.md](../ROADMAP.md) | the milestones, done and planned, with their exit criteria |
| [measurements/](measurements/README.md) | the evidence CI cannot run: runs on real boards, each with its logs and a README that says how it was run |
| [ohm/vendor/SOURCES.md](../ohm/vendor/SOURCES.md) | the files taken from open-tick and open-crank, each pinned at a tag by SHA-256 |

Each release's changes are in its [release notes](https://github.com/Open-Heavy-Machinery/open-crane/releases). The findings (what broke, what was learnt, and the trap each one left) are in the family's [wiki](https://open-heavy-machinery.github.io/open-wiki/findings/).
