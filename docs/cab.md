# The virtual cab (v0.4)

A person operates [open-crank](https://github.com/Open-Heavy-Machinery/open-crank)'s crane from a page in their browser. The page has the levers, a hand throttle and a fault reset, and the instruments a cab shows. Everything travels over the CAN bus.

`ohm_cab.py` is one process with two sides:
- on the bus, it is a node of its own;
- on this machine only, it serves the page.

It needs open-crank [`v1.3.0`](https://github.com/Open-Heavy-Machinery/open-crank/releases/tag/v1.3.0), or `v1.2.0` without the held cut (below); its tests need `v1.3.0`. Its free operation (`--cab`) leaves the levers to another node and grades the run on what holds whatever the operator does ([acceptance.md](https://github.com/Open-Heavy-Machinery/open-crank/blob/v1.3.0/docs/acceptance.md#free-operation-v12)).

**To run it,** follow the steps in the [README](../README.md#with-open-crank-the-virtual-cab):
1. build open-crank `v1.3.0` next to this repository;
2. create `vcan0`;
3. start the reference controller;
4. start the 3D view (optional);
5. start the cab;
6. start the run (`open-crank-accept` with the free scenario and `--cab 0x31`);
7. operate;
8. stop with Ctrl+C on the run, which prints and writes its verdicts.

The engine starts from the scenario. `--machine crane` runs the same scenario on open-crank's kinematic crane, with no peer. On a real bus, use `can0` instead of `vcan0`, with the controller on its board instead of `open-crank-mc`.

`ohm_cab.py`'s options:

| Option | Meaning |
|---|---|
| `--address 0x31` | The cab's source address. Give the same to open-crank's `--cab`. |
| `--port 8765` | The page's port on 127.0.0.1. `0` takes any free port. |
| `--open` | Opens the page in your browser. |
| `--duration S` | Stops after S seconds. |
| `--log FILE` | Writes every frame the cab sends (`t_s,id,data`). |

## The boundary

Any CAN node that speaks open-crank's documented messages can operate the crane. The cab is one such node.
- **It adds no message of its own.** It sends OC_CRANE_LEVERS and OC_OPERATOR, and it reads only what the bus already carries ([bus-interface.md at v1.3.0](https://github.com/Open-Heavy-Machinery/open-crank/blob/v1.3.0/docs/bus-interface.md)).
- **It needs nothing from open-crank's `portable/`,** and no change to open-crank, open-tick or open-rig.
- **The view stays passive.** `ohm_view.py` and everything in `ohm/` send nothing; `tests/test_ohm.py` and `tests/test_cab.py` check it. The cab's core, `ohm/cab.py`, builds the frames, and only `ohm_cab.py` sends them.
- **No new dependency.** `ohm_cab.py` uses Python's standard library only, and the lock is unchanged.

### The address: 0x31

`0x31` (49) is "Cab Controller - Primary" in J1939's preferred-address table, as the ISO 11783 online data base lists it ([isobus.net, source addresses](https://www.isobus.net/isobus/sourceAddress)). The same table gives 39 (`0x27`) as "Management Computer #1", the address of open-crank's controller.

The cab refuses the addresses it must not take: the bench's (`0xFC`), the controller's (`0x27`), the engines' (`0x00`, `0x01`), the null address (`0xFE`) and the global address (`0xFF`). It does not claim its address with J1939-81. open-crank's free operation names the cab by its address, and the reference controller takes levers from any address.

## What it sends

Every 20 ms, as the bench sends them:

| Message | Content |
|---|---|
| OC_CRANE_LEVERS (`0x18FF5031`) | Hoist, luff, telescope, slew: 0.01 %/bit, offset −320 %, from −100 to 100 %. |
| OC_OPERATOR (`0x18FF2031`) | The hand throttle (0.125 rpm/bit; `0xFFFF` when off, 750 to 2100 rpm when on) and the fault reset. Its hoist-lever byte is ignored on the crane, so it is sent as not available (`0xFF`). |

**A quiet page.** The page posts its controls every 50 ms, and each post is its heartbeat. If nothing has come for 150 ms, the cab sends neutral levers and releases the fault reset. With one 20 ms period, they reach the bus within 200 ms; the tests measured 150 to 169 ms. This happens when the page is closed, when its tab is hidden (browsers slow a hidden tab's timers to once a second), or when it freezes. The hand throttle keeps its setting. If `ohm_cab.py` itself stops, nothing is sent, and the controller counts levers older than 200 ms as 0 (SR-42).

## The page

### The controls

Each side of the page is one master switch, as on a cab's armrests. The signs are open-crank's: positive raises the hook, raises the boom, extends the boom and slews anticlockwise seen from above.

| Control | Master switch 2, left | Master switch 1, right |
|---|---|---|
| Sliders | telescope, slew | hoist, luff |
| Keys | `W` out, `S` in, `A` slew left, `D` slew right | `↑` hoist down, `↓` hoist up, `←` boom up, `→` boom down |

How the controls behave:
- **A held key** ramps its lever to full in one second, and the lever springs back to 0 when the key is released. A slider stays where it is put.
- **Double-click** on a slider returns it to 0. **Neutral** (`Space`) returns every lever to 0.
- **The hand throttle:** `+` turns it on at 1000 rpm and then adds 50 rpm; `−` subtracts 50 rpm; `0` turns it off.
- **The fault reset** is pressed while its button or `R` is held.
- **When the page loses focus,** every held key is released.

### The instruments

Every instrument is read from the bus:

| Instrument | Message, sender | Resolution | Stale after |
|---|---|---|---|
| Engine speed | EEC1, engine A (`0x00`) | 0.125 rpm | 100 ms |
| Coolant temperature | ET1, engine A | 1 °C | 3 s (three of its 1000 ms) |
| Oil pressure | EFL/P1, engine A | 4 kPa | 1.5 s (three of its 500 ms) |
| Engine warning (amber), engine stop (red) | DM1, engine A, in one frame or as a BAM | on / off | 3 s |
| Controller fault (red) | DM1, the controller (`0x27`) | on / off | 3 s |
| The limiter's bar, pre-warning and overload lamps | OC_CRANE_VALVES, the controller: utilisation and state | 0.5 % | 100 ms |
| Boom angle, boom length, slew, rope out | OC_CRANE_SENSORS, the bench | 0.025°, 0.02 m, 0.01°, 0.1 m | 100 ms |
| Load, radius | Computed from OC_CRANE_SENSORS | see below | 100 ms |

How the instruments are drawn:
- **Each message's age** is listed on the page. A stale value is dimmed and marked.
- **The 100 ms threshold** applies to messages of 20 ms or faster, as the puppet view's sensors. The slower messages get three periods. A flat 100 ms would mark ET1 stale nine tenths of the time.
- **The bar** shows the controller's utilisation from 0 to 125 %, which is what OC_CRANE_VALVES can carry. Its bands are green to 90 %, yellow to 100 % and red beyond. Its colour and the two lamps follow the state the controller sends (normal, warning, stop), so the page shows what the board decided, not a threshold of its own.
- **The buzzer** sounds while the limiter is in its stop, the engine's red lamp is on, or the controller's red lamp is on. Its message must be fresh. Browsers start sound only after a click, so the page has a button for it.

**Load and radius.** OC_CRANE_SENSORS does not carry them. The cab computes them as open-crank's limiter does, with `boom60`'s calibration (`ohm/boom60.py`, read from the profile pinned in `ohm/vendor/`):
- the radius is the boom's length times the cosine of its angle, plus the pivot's offset (−1.0 m);
- the load comes from the luffing cylinder's holding pressure, minus the boom's own moment (`load_from_cylinder_t`).

The tests compare both with the same formulas at the values sent, within what half a step of each input can change them. Like the limiter's own figure, the load is the hook's load at rest. While the crane moves, the cylinder's pressure carries the dynamics too (see below).

## Where the layout comes from

Real cabs' operating manuals were read for the layout, and no brand's design is copied. What each source gave:

| Source | What it gave the page |
|---|---|
| Grove GRT655/GRT655L Operator Manual, Control # 654-04, published 2020-03-23 (Manitowoc; [PDF](https://www.manitowoc.com/sites/default/files/media/divers/file/2020-09/GRT655-OM-CTRL654-04.pdf)) | Two dual-axis controllers on the armrests (p. 3-11). On the right, boom lift (to the left raises the boom) and main hoist (pulled back raises the rope). On the left, swing and telescope (forward extends). An amber early-warning indicator between 90 and 100 % of capacity, and a red shutdown indicator above 100 % (pp. 3-9, 3-10). The engine's display shows engine speed and coolant temperature, an amber engine warning and a red engine stop that sounds the buzzer (pp. 4-38 to 4-40). An engine speed increment/decrement switch (p. 3-4), which the hand throttle's `+` and `−` follow. |
| Hirschmann IK 350 / 1368 operator's console, Operator's Manual, issue 10/2007 rev. D ([manualzz](https://www.manualzz.com/doc/8024976/)) | The utilisation bar in three sections: green 0 to 90 %, yellow 90 to 100 %, red above 100 % (p. 9). A yellow pre-warning lamp above 90 % and a red overload lamp at 100 %, with the alarm and the movements that increase the load moment stopped (pp. 10, 11). The data display shows load and geometry (p. 8). |
| US Army TM 5-3810-307-10, all-terrain crane AT422T ([LC display](https://constructioncranes.tpub.com/TM-5-3810-307-10/0776290281.htm), [lamps](https://constructioncranes.tpub.com/TM-5-3810-307-10/0776290282.htm)) | The same: a utilisation bar under green, yellow and red areas, and a red load moment limit light with the audible alarm. |
| open-crank, [bus-interface.md at v1.3.0](https://github.com/Open-Heavy-Machinery/open-crank/blob/v1.3.0/docs/bus-interface.md) | The levers follow the LTM 1130-5.1's two master switches (its operating instructions, BAL 4.01). The red zone of the speed gauge starts at the reference controller's overspeed fault, 2300 rpm. |

**Estimated or chosen, with no source:**
- a held key ramps to full in one second;
- the hand throttle starts at 1000 rpm and steps by 50 rpm;
- the speed gauge runs from 0 to 2500 rpm;
- the buzzer is a 2400 Hz square tone;
- oil pressure is shown as a number, because no manual read gives its place on the display.

The two manuals agree on the master switches. The GRT655's two controllers are laid out as open-crank's two master switches, with the same senses.

## What the cab showed

- **Into the cut with MuJoCo's dynamics** (`crane_mj`, the boom luffed down at full lever with 20 t; open-crank v1.2.0). Luffing down shows the warning at 90.5 %, then the cut.
  - When the boom stops, the cylinder's pressure jumps from about 203 to 252 bar. The load read from it reaches about 27.5 t, and the utilisation reaches the message's 125 %. The trace's own `crane.lmb_pct` peaks at 118.7 %.
  - When the pressure falls back below 100 %, the controller leaves its stop. The lever is still held down, so the boom luffs down again until the next cut.
  - In the vcan run, the limiter's state changed twice in 2 s, and the luff spool opened to −19.8 % between the stops.
  - open-crank's acceptance passes it: SR-38 asks that the cut hold from 100 %, which it does.
  - On the kinematic crane the cut holds at 100.0 % with no pressure spike, and the state does not change.
  - Whether a limiter should hold its cut until the lever goes back to neutral, or release it with a margin below 100 %, is a choice for open-crank's controller (`portable/machine_ctrl`). This repository only reports what it saw.
  - **open-crank v1.3.0 holds the cut** until the lever returns to neutral (SR-43, [open-crank #101](https://github.com/Open-Heavy-Machinery/open-crank/pull/101)). The limiter's state on the page still follows the utilisation, as sent: it can leave the stop while the lever is held. The luff spool stays at 0, and `tests/cab_check.py` now checks it. On the board, with a person at the cab, the cut spool reopened 15 and 10 times in two runs on v1.2.0 and never on v1.3.0 ([the demo](measurements/2026-12-08-demo-cut1-board/README.md), [the held cut](measurements/2026-12-08-lmb-hold-board/README.md)). Recorded again on v1.3.0, it never reopened with one page of the cab. With two pages open, the other page's neutral levers released the hold, as specified ([the demo on v1.3.0](measurements/2026-12-08-demo-v130-board/README.md)).
- **At start-up,** before the first OC_CRANE_SENSORS, the controller sends its limiter's stop with no utilisation: no sensors, so the limiter stops. The page then shows the overload lamp and sounds the buzzer for the fraction of a second it lasts. That is the controller's state, shown as sent.

## Tests and measurements

| Test | What it checks |
|---|---|
| `tests/test_cab.py` (CI, no bus) | The frames' layout. The addresses refused. The period. The quiet page's logic. Every instrument from hand-made frames, DM1 as a BAM included, and from open-crank's own frames (`tests/data`, within half a resolution and the trace's rounding). The load at the free scenario's start (20 t at 30 m and 60°: 19.999 t). The stale thresholds. The page's controls and that it loads nothing from outside. The boundary. |
| `tests/cab_vcan_check.sh` (CI job `cab`, in `unshare -rn`, against open-crank `v1.3.0`) | **Criterion 3:** 40 random values per message sent on vcan and read back from the page's event stream, each within its resolution, then each message stale after its own threshold. **Criterion 2:** ten times, neutral levers on the bus 150 to 169 ms after the page's last control. **The page in headless Chrome** (`tests/cab_browser_check.py`, through the DevTools protocol): a slider, all eight keys, the reset, the throttle, the page closed. **Criteria 1 and 4, per machine:** the reference controller, `open-crank-accept --cab 0x31` and the cab, driven through the page's own interface. Each lever's spool moves within 40 ms of the cab's first frame carrying it: 9.0 to 9.3 ms on `crane`, 1.6 to 1.7 ms on `crane_mj`. The first luff step is +0.50 %. Then the overload run: luffing down held for 2 s, the luff spool at 0 at every event (SR-43), then luffing up allowed. The run must pass all 15 criteria. |

Run them locally with open-crank `v1.3.0` built:

```bash
"$PY" tests/test_cab.py
unshare -rn tests/cab_vcan_check.sh <open-crank>/build "$PY" crane crane_mj
```

## Limits

- **The page is for one person.** Two pages open on one cab both post, and the last post wins.
- **The page is served on 127.0.0.1 only.** It refuses a request whose `Host` is not this machine, and it takes controls as JSON only, so another site cannot drive the cab through your browser. Nothing else is authenticated: anyone with a shell on this machine can post controls.
- **The cab trusts the bus.** It shows what arrives at the addresses it expects, as a real cab does.
- **No key and no engine start** from the cab: the scenario starts the engine. A key waits for a message of its own in open-crank.
- **Physical controls and instruments,** and the EEPROM for calibration and a black box, belong to the demo's second cut.
