# Copies pinned by SHA-256

Two files of the family are copied here, each from a tag and pinned by its SHA-256, so that open-crane runs
without the other repositories checked out. `tests/test_cosim.py` checks both hashes; `tools/vendor.py --check
<open-tick> <open-crank>` compares them with the repositories at their tags. Both are Apache-2.0, as this one.

| File | From | Tag (commit) | SHA-256 |
|---|---|---|---|
| `otk_cosim.py` | open-tick `tools/cosim/otk_cosim.py`: the co-simulation link's reference peer (protocol v1, `docs/cosim-protocol.md`) | `v0.6.0` (`ad3c88987e762bfc156091b61588c56ad14bf837`) | `1e30396c8c2efc9bfd6ad49592e8cbf234e01a7608886530bbf6f2e9c33b2c88` |
| `boom60.yml` | open-crank `profiles/cranes/boom60.yml`: the crane whose shape the MuJoCo model takes (`gen_boom60.py`) | `v1.0.0` (`fcfba734fbe08cfe92ea4a854f59ad9b0cacc040`) | `c651da5b2841f33dcd1a619c48fa93ef39b59fbddbfb569c0822111d5cb905a5` |

To update one: copy the file at the new tag, put its tag and hash here and in `ohm/vendor/__init__.py`, and
regenerate the model (`gen_boom60.py`) if `boom60.yml` changed.
