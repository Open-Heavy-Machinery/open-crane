# Contributing to open-crane

Pull requests are welcome, from people and from AI agents. This page says how to check that the simulation still works before you open one, and the rules that keep it working. When something fails, see [docs/troubleshooting.md](docs/troubleshooting.md).

## Set up

```bash
unset PYTHONPATH            # only if your shell sets it, as ROS does; before pip, too
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
```

`PYTHONPATH` comes before the virtual environment's own packages, so it can put another MuJoCo first, whose bindings differ (see [troubleshooting](docs/troubleshooting.md#the-right-python-the-wrong-mujoco-pythonpath-ros-or-local-in-bashrc)). `drive_crane.py`, `ohm_view.py` and `ohm_cosim.py` stop with a message when that happens.

## Check that the simulation works

Run these before every pull request. CI runs the same on Ubuntu 22.04 (Python 3.10) and 24.04 (3.12), and its result is the reference.

| # | Command | Time | Passes when |
|---|---|---|---|
| 1 | `python -c "import pinned_mujoco"` | 1 s | prints nothing: the MuJoCo Python loads is the pinned one |
| 2 | `python -I tools/update_lock.py --check` (network) | ~2 s | `requirements.txt` matches PyPI |
| 3 | `python test_crane.py` | ~30 s | `ALL OK`: driving, set-up, slewing, the LMI, the demo |
| 4 | `python tests/test_ohm.py` | ~1 s | `ALL OK`: the codec, the replay, stale, the boundary, the headless view |
| 5 | `python drive_crane.py --selftest=selftest.png` | ~6 s | `selftest ok: …` and a frame saved |
| 6 | `python ohm_view.py --trace tests/data/movements_light.trace.csv.gz --selftest` | ~6 s | `selftest inputs ok: …` |
| 7 | `unshare -rn tests/vcan_check.sh <open-crank v1.0.0 build> python` | ~85 s | `vcan check: ALL OK` |
| 8 | `python tests/test_cosim.py` | ~12 s | `ALL OK`: the pins, `boom60`'s shape, the static load, the sway, `--state`, determinism and the real-time factor |
| 9 | `python tests/test_cab.py` | <1 s | `ALL OK`: the virtual cab's frames, the quiet page, the instruments, stale, one page in control, controller lost, the boundary |
| 10 | `python tests/test_held_cut.py` | <1 s | `ALL OK`: `tools/held_cut.py` on a reopened cut and a held one |
| 11 | `unshare -rn tests/cab_vcan_check.sh <open-crank v1.3.0 build> python crane crane_mj` | ~100 s | `cab vcan check: ALL OK` |
| 12 | `unshare -rn xvfb-run -a -s "-screen 0 1920x1080x24" tests/view_fps_check.sh python` | ~20 s | `view fps check: ALL OK` |

- **5 and 6 open a window.** Without a display, prefix them with `xvfb-run -a -s "-screen 0 1920x1080x24"`.
- **7 needs** the `vcan` kernel module loaded and open-crank `v1.0.0` built (`open-crank-run`, `open-crank-sil`, `open-crank-mc`). CI's `vcan` job builds it; to run it locally, see [docs/puppet-view.md](docs/puppet-view.md#tests). If you cannot run it, say so in the pull request.
- **11 needs** the `vcan` module and open-crank `v1.3.0` built (`open-crank-accept`, `open-crank-mc`); Chrome or Chromium for the page's check, which is skipped without one. CI's `cab` job builds it; to run it locally, see [docs/cab.md](docs/cab.md#tests-and-measurements). **12 needs** the `vcan` module and Xvfb: it checks that the view prints its frame rate when stopped by Ctrl+C. If you cannot run them, say so in the pull request.
- **Look at the result, not only the exit code.** Open the frame the self-test saved and check that the crane is drawn. If you changed the viewer, use it with the mouse and keyboard for a minute.

## Rules that keep it working

Each comes from a real failure.

1. **Pin, then check the binding on the installed version.** MuJoCo's Python bindings change between versions: `mjv_moveCamera` lost its scene argument between 3.1.6 and 3.17.0, and it broke only on the first mouse drag. Before calling a MuJoCo function, read its signature on the pinned version (`python -c "import mujoco; print(mujoco.<function>.__doc__)"`). A new version in `requirements.txt` is a pull request of its own, with steps 3 to 7 run against it.
2. **Every input path has a self-test.** A window, key or mouse callback that no test calls will break unseen. Extend `--selftest` (in `drive_crane.py` and `ohm_view.py`) whenever you add an input, and make it check the effect, not only that nothing crashed.
3. **Test in a shell like the users'.** A clean CI runner has no `PYTHONPATH`; a developer's shell often has one (ROS, `~/.local`). Run the commands as the README writes them, in your usual shell, not only with extra flags: the README's own quick start once failed that way, which is why `pinned_mujoco.py` checks the version.
4. **`requirements.txt` comes from the resolver.** Edit the pins in `tools/update_lock.py`, write the file with it, and take environment markers from pip's resolution or the package's `requires_dist`, never from memory. Check the install on 3.10 and 3.12, or let CI do it.
5. **The core does not know the OHM adapter.** `crane_core.py`, `drive_crane.py`, `gen_crane.py` and `test_crane.py` must work without open-crank. They import neither `ohm` nor `socket`. The adapter (`ohm/`, `ohm_view.py`) imports the core, never the reverse, and never sends on the bus. `tests/test_ohm.py` checks this.
6. **The views never run physics.** They write joint positions and call `mj_forward` or `mj_kinematics`, never `mj_step`. An equality a pose touches is closed by geometry and tested (`ohm/pose.py`). Only the peer, `ohm_cosim.py`, steps `boom60.xml`, and only when open-crank's bench sends a step: it reads no clock.
7. **Edit the generator, not the model.** `crane.xml` is written by `gen_crane.py`. After changing a parameter, run `python gen_crane.py` so the keyframes are settled again, then steps 3 to 7. `boom60.xml` is written by `gen_boom60.py` from `ohm/vendor/boom60.yml`; `gen_boom60.py --check` (step 8) fails when the two differ.
8. **Look before you write.** Check that a file does not exist before creating it (`git ls-files <path>`), and read `git diff` before committing: a file the change was not meant to touch must not be in it.
9. **Run scripts the way CI calls them.** Relative paths, no display, a clean `~/.cache`. A path that works only when absolute, or a test that only passes on your machine, fails in CI.
10. **Figures come from files.** A number in a pull request or a document is copied from the output or the file that holds it, with the run that produced it, never retyped from memory.
11. **Nothing stronger than the code.** What does not exist yet is marked *(planned)*.

## Pull requests

- **Repository files:** the maintainer's own files (`drive_crane.py`, `crane_core.py`, `gen_crane.py`, `crane.xml`, `README.md`, `docs/model.md`, `.gitignore`) change only when the pull request says exactly what changes and why, and the maintainer agrees.
- **Template:** a new pull request opens with the organisation's [template](https://github.com/Open-Heavy-Machinery/.github/blob/main/.github/PULL_REQUEST_TEMPLATE.md) (what changes, checks, public pages it makes stale, proposals); fill it in as below.
- **Description:** what changed and why, the checks above with their results (or which you could not run, and why), and what is left out on purpose. Write it in English.
- **Commits:** in English, in the repository's style. If an AI agent helped, say so with an `Assisted by:` trailer naming it.
- **Ready for review:** only once CI is green on the last commit.
