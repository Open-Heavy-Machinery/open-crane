# The virtual cab (v0.4)

A person operates [open-crank](https://github.com/Open-Heavy-Machinery/open-crank)'s crane from a page in their browser. The page has the levers, a hand throttle and a fault reset, and the instruments a cab shows. Everything travels over the CAN bus.

`ohm_cab.py` is one process with two sides:
- on the bus, it is a node of its own;
- on this machine only, it serves the page.

It needs open-crank [`v1.3.0`](https://github.com/Open-Heavy-Machinery/open-crank/releases/tag/v1.3.0), or `v1.2.0` without the held cut (below); its tests need `v1.3.0`. Its free operation (`--cab`) leaves the levers to another node and grades the run on what holds whatever the operator does ([acceptance.md](https://github.com/Open-Heavy-Machinery/open-crank/blob/v1.3.0/docs/acceptance.md#free-operation-v12)).

**To run it in one command:** `tools/try.sh` (no sudo; it tells you how to create `vcan0` if it is missing).

**To run it step by step,** follow the steps in [with-open-crank.md](with-open-crank.md#with-open-crank-the-virtual-cab):
1. build open-crank `v1.3.0` next to this repository;
2. create `vcan0`;
3. start the reference controller;
4. start the 3D view (optional);
5. start the cab;
6. start the run (`open-crank-accept` with the free scenario and `--cab 0x31`);
7. operate;
8. stop with Ctrl+C on the run, which prints and writes its verdicts.

The engine starts from the scenario. `--machine crane` runs the same scenario on open-crank's kinematic crane, with no peer. On a real bus, use `can0` instead of `vcan0`, with the controller on its board instead of `open-crank-mc`: see [On the board](#on-the-board).

`ohm_cab.py`'s options:

| Option | Meaning |
|---|---|
| `--address 0x31` | The cab's source address. Give the same to open-crank's `--cab`. |
| `--port 8765` | The page's port on 127.0.0.1. `0` takes any free port. |
| `--open` | Opens the page in your browser. Leave it out when a page is already open: see [One page has the controls](#one-page-has-the-controls). |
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

**The bus goes down.** When the interface goes down or away (`ip link set can0 down`, a CANable unplugged, `vcan0` deleted), the socket reports it (`ENETDOWN`, `ENODEV`). The cab then:
- closes its socket and sends nothing;
- shows **bus down** on the page;
- tries to reopen the socket every 200 ms, and starts sending again when the interface is up.

Each fall and each reopening is logged with its time, and the summary at the end counts them (`vcan0 down 2 times, reopened 2 times`). Before this, the cab's receive thread died on the first error, and the process went on serving a page that showed nothing wrong (F-150 in [the demo's run2](measurements/2026-12-08-demo-cut1-board/README.md)). While the interface is down, no frame reaches the controller, so it counts the levers as 0 after 200 ms (SR-42).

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

### One page has the controls

Each page names itself with a random id in every post. The first page heard has the controls. Any other page opened on the same cab is **read-only**:
- its controls are refused (HTTP 409);
- it shows a banner, and its sliders, buttons and keys do nothing;
- it still shows every instrument.

**Take control** on a read-only page gives it the controls. It starts from neutral levers, with the cab's hand throttle kept, and the other page becomes read-only. The controls also pass without asking when the page that has them has been silent for 2 s: a closed tab, or a hidden one whose timers the browser has slowed further. A hidden tab that still posts once a second keeps them.

Before this, every page's controls were taken, and the last post won. In the demo on open-crank v1.3.0, an old tab left open by `--open` posted neutral levers every 50 ms. Its neutral levers released the held cut (SR-43) and reopened it five times in run3 ([the demo on v1.3.0](measurements/2026-12-08-demo-v130-board/README.md), F-156). Each handover is now logged (`the controls to page 3f2a9c1e (taken)`), and the summary counts the handovers and the refused posts.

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

**Controller lost.** Any frame from the controller's address (`0x27`) counts as hearing it. After 300 ms without one, the page shows **controller lost**, or **controller not heard** before its first frame. The limiter's bar, its two lamps and the controller's fault lamp turn grey, since only the controller can tell them. OC_CRANE_VALVES comes every 10 ms, so 300 ms is 30 missed frames. Before this, the page kept the controller's last lamps for up to 3 s when its CAN cable was pulled out (F-157). The controller cannot report a fault on a bus it is not on, so the cab says so itself.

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

## On the board

With open-crank's controller on the Level 1 board (a NUCLEO-G431KB on `can0`) in place of `open-crank-mc`. These steps come from the demo's recordings ([cut 1](measurements/2026-12-08-demo-cut1-board/README.md), [on v1.3.0](measurements/2026-12-08-demo-v130-board/README.md)). `<L1>` and `<L2>` are the boards' ST-LINK serials, from `/dev/serial/by-id/`.

1. **Flash the controller**, once, in open-crank `v1.3.0`'s directory: `tools/board/flash.sh demo-crane --serial <L1>`.
2. **Halt the Level 2 board** if it is on the bus, and again after every reconnection: `openocd -f interface/stlink.cfg -c "hla_serial <L2>" -f target/stm32g4x.cfg -c "init; reset halt; shutdown"`. Replugged, it boots its ECU firmware and sends EEC1 at `0x00` next to the bench's engine A. In one run that kept the controller out of RUN, and the host stopped receiving on `can0` ([run2](measurements/2026-12-08-demo-cut1-board/README.md), F-149). The demo does not need it on the bus.
3. **Reset the Level 1 board before every run:** `tools/board/reset.sh --serial <L1>` in open-crank's directory. A controller that lost its engine and its cab when the last run stopped is latched in FAULT (SR-7), and the next run starts with its red lamp on (F-158).
4. **Check who talks** before the run (step 6 of the [steps above](#the-virtual-cab-v04)): `timeout 3 candump -L can0`. Only `0x27` should talk, and its DM1 (`18FECA27`) should start with byte `00`, no red lamp. A frame from `0x00` means the Level 2 board is running: go back to step 2.
5. **Start the cab without `--open`,** and keep one page: `python ohm_cab.py can0`, then open `http://127.0.0.1:8765/` once. A page left over from an earlier run is read-only now, but close it anyway.
6. **The 3D view's window** (`ohm_view.py --state udp`) may open behind the others: the window manager places it, and the view does not raise itself (F-148). Look for it before the run starts, and do not touch it during the run. Handling the window can stall its loop.
7. **If the page shows "bus down"** (`can0` gone, the CANable unplugged), the cab reopens its socket by itself when `can0` is back. If the host stops receiving while the board's error counters stay at 0, restart `slcand` (F-149).

## Tests and measurements

| Test | What it checks |
|---|---|
| `tests/test_cab.py` (CI, no bus) | The frames' layout. The addresses refused. The period. The quiet page's logic. Every instrument from hand-made frames, DM1 as a BAM included, and from open-crank's own frames (`tests/data`, within half a resolution and the trace's rounding). The load at the free scenario's start (20 t at 30 m and 60°: 19.999 t). The stale thresholds. The page's controls and that it loads nothing from outside. The boundary. |
| `tests/test_cab.py`, checks 11 and 12 | One page has the controls: a second page's posts refused and its neutral levers never taken, Take control, the release after 2 s of silence, the handovers counted. The controller lost after 300 ms, from any of its frames and from no other source's. |
| `tests/cab_vcan_check.sh` (CI job `cab`, in `unshare -rn`, against open-crank `v1.3.0`) | **Criterion 3:** 40 random values per message sent on vcan and read back from the page's event stream, each within its resolution, then each message stale after its own threshold. **Criterion 2:** ten times, neutral levers on the bus 150 to 169 ms after the page's last control. **The page in headless Chrome** (`tests/cab_browser_check.py`, through the DevTools protocol): a slider, all eight keys, the reset, the throttle, "controller not heard" with the bar grey, another page taking the controls (this page read-only, its keys ignored) and Take control, the page closed. **Pages** (`cab_check.py pages`): page A holds the luff lever while page B posts neutral levers for 2 s; all 40 of B's posts are refused, and the bus carries A's lever in every frame. Then B takes the controls, and a third page claims them after 2 s of silence. The controller's frames stop, and "controller lost" shows 305 to 309 ms later. **The bus** (`cab_check.py bus`): `vcan0` deleted and created again, then set down and up, in the middle of a run. The page shows the bus down 17 to 47 ms later; the cab's levers are back on the bus 206 to 215 ms after the interface. The cab's summary counts two falls and two reopenings. **Criteria 1 and 4, per machine:** the reference controller, `open-crank-accept --cab 0x31` and the cab, driven through the page's own interface. Each lever's spool moves within 40 ms of the cab's first frame carrying it: 9.0 to 9.3 ms on `crane`, 1.6 to 1.7 ms on `crane_mj`. The first luff step is +0.50 %. Then the overload run: luffing down held for 2 s, the luff spool at 0 at every event (SR-43), then luffing up allowed. The run must pass all 15 criteria. |

Run them locally with open-crank `v1.3.0` built:

```bash
python tests/test_cab.py
unshare -rn tests/cab_vcan_check.sh <open-crank>/build python crane crane_mj
```

## Limits

- **One page has the controls.** It is not a login: any page on this machine can take them with Take control, by design, so that a person can always get the cab back.
- **The bus check is the socket's.** The cab sees an interface go down or away, not a bus that is up but silent. A silent controller shows as "controller lost". A broken adapter that still reports itself up shows as every message going stale.
- **The page is served on 127.0.0.1 only.** It refuses a request whose `Host` is not this machine, and it takes controls as JSON only, so another site cannot drive the cab through your browser. Nothing else is authenticated: anyone with a shell on this machine can post controls.
- **The cab trusts the bus.** It shows what arrives at the addresses it expects, as a real cab does.
- **No key and no engine start** from the cab: the scenario starts the engine. A key waits for a message of its own in open-crank.
- **Physical controls and instruments,** and the EEPROM for calibration and a black box, belong to the demo's second cut.
