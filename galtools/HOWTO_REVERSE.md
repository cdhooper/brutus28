# How to reverse engineer a GAL with Brutus-28

This guide takes you from a GAL16V8, GAL20V8 or GAL22V10 pulled from a board to CUPL
source and a JED that behaves the same. `galre.py` treats the chip as a
black box: it drives the pins, clocks the chip from state to state and
reads what comes back. It never reads the fuses, so a read-protected chip
works as well as an open one. It recovers:

- combinational logic and output enables;
- registered designs (state machines, counters), for every state reachable
  from power-up;
- the GAL22V10's asynchronous reset term;
- latches built from combinational feedback (set/reset and transparent
  latches, bits that set once), alone or in a registered design, where
  they can also read the clock pin.

[README.md](README.md) explains how each part works and lists every limit.
This guide covers what to do and how to read the result.

> **Status:** first board run on 2026-11-18: an ATF22V10 in the PLCC
> socket, a ROM-board state machine (19 pins enumerated, 6 states), came
> out the same as the analysis of its original JED, equation for equation.
> The asynchronous reset and latch paths have run only on the host, against
> the GAL simulator (the test suite builds `fw/capture.c` for the host).
> Keep the recording (`capture.jsonl`) of every board run: with it, the
> analysis can be redone and problems can be found without the chip.

## 1. What you need

- A Brutus-28 board and a USB-C cable.
- Firmware and galtools from the same commit. The host and the firmware
  share the `pld capture` command set, and new galtools versions use keys
  that older firmware rejects.
- Python 3.8 or newer. numpy is optional; with it, walk data decodes
  faster.
- A CUPL compiler: galre builds the JED with it and checks it against
  every capture. WinCUPL's `cupl` or a native build of it will do. galre
  finds it through `--cupl`, `$CUPL`, or `cupl` on the PATH, and runs it as
  `cupl -jaxm4 NAME.pld`. The `.pld` says so in a comment, and carries
  what else CUPL needs (the device mode, and a `MIN` statement for
  latches). A result that was not built is not checked, so `galre board`
  does not start without a compiler that builds a design for the device.
  With `--no-cupl` it records anyway; replay the recording where the
  compiler is (section 8).
- To build and install the firmware: `arm-none-eabi-gcc`, `make` and
  `dfu-util`.

## 2. Build and install the firmware

    git submodule update --init fw/libopencm3
    cd fw
    make

This builds `fw/objs/fw.bin`. To install it over USB:

1. Hold down the ABORT button, press and release RESET, and keep holding
   ABORT for three seconds. Or, if the board runs its firmware, type
   `reset dfu` on its console: that needs no hand on the board.
2. After about 10 seconds the board shows up as USB device `0483:df11`
   (STM Device in DFU Mode).
3. On Linux, run `make dfu` in `fw/`. It first installs udev rules into
   `/etc/udev/rules.d`, with sudo. On macOS (`brew install dfu-util`), or
   to skip the udev rules, run dfu-util yourself:

       dfu-util --device 0483:df11 --alt 0 --download objs/fw.bin --dfuse-address 0x08000000:leave

4. Press RESET if the green power LED does not come on. On a Linux host
   the board can stay listed as `0483:df11` after the download although
   the new firmware has started, because the host has not looked again:
   `usbreset 0483:df11` makes it, and the board comes back as `Brutus28`.

The board's serial port is `/dev/ttyACM0` or similar on Linux, and
`/dev/cu.usbmodemXXXX` on macOS. To check the firmware, type
`pld capture ?` on the board's console: the keys listed under `set` must
include `gray rot start skm skv avm avv quiet chk follow dclk ser`.

## 3. Put the chip in

Put the chip at the top of the 28-pin socket, pin 1 to socket pin 1. A
chip with fewer than 28 pins then has its highest pin on socket pin 28.
Set the jumpers:

| Chip | VCC jumper | GND jumper | galre option |
|---|---|---|---|
| GAL16V8 (DIP20) | socket pin 28 | socket pin 10 | `-d GAL16V8` |
| GAL20V8 (DIP24) | socket pin 28 | socket pin 12 | `-d GAL20V8` |
| GAL22V10 (DIP24) | socket pin 28 | socket pin 12 | `-d GAL22V10` |
| GAL20V8 or GAL22V10 (PLCC28, in the PLCC socket) | socket pin 28 | socket pin 14 | `-d GAL20V8 -s plcc28`, `-d GAL22V10 -s plcc28` |
| GAL16V8 (PLCC20, in the small PLCC socket) | socket pin 20 | socket pin 10 | `-d GAL16V8 -s plcc20` |
| GAL16V8 (PLCC20, in a PLCC20→DIP20 adapter in the 28-pin socket) | socket pin 28 | socket pin 10 | `-d GAL16V8 -s dip20` |

A PLCC20 part in a DIP20 adapter is electrically a DIP20 part: use the DIP
socket pins and `-s dip20`, and the PLCC20-at-5-V caution below does not
apply (its VCC is socket pin 28, which is 5 V tolerant). A whole board of
phase5 Blizzard GALs was read this way.

Set the supply jumper to 5 V.

**A 24-pin part whose type you do not know** (a protected chip, a label
that is gone): read it as a GAL22V10. A GAL20V8 has the same pins, and
read as a 22V10 it comes out complete, with pins 14 and 23 as inputs. A
22V10 read as a GAL20V8 does not: galre then cannot write what only a
22V10 can do. A 22V10 shows by any of these:

- pin 14 or 23 is driven;
- logic reads pin 1 or pin 13 in a design with registers;
- a register is low after power-up;
- the registers have an asynchronous reset.

Nothing shows a GAL20V8 from the outside (the label does, if it is still
there). If none of the above turns up, the chip may be one; a GAL22V10
programmed with the result does the same either way.

CUPL's "excessive number of product terms" at the end of a run does not
show a 22V10. It says that galre's equations do not fit the device, and
galre's equations are not the shortest: a PALCE20V8 with four latches
came out with sixteen product terms on one pin, and needs six.

**A PLCC20 part at 5 V: read this first.** The PLCC20 socket is wired
pin for pin to socket pins 1 to 20, so the part's VCC is socket pin 20,
not 28. On the rev 2 board every socket pin also goes straight to an
STM32 input, and those of socket pins 17 to 22 are PC0 to PC5, which
ST's pin table does not mark as 5 V tolerant (the others are). With the
VCC jumper on pin 20 and the supply jumper on 5 V, PC3 is tied to the
5 V rail through R13 and R14 (22 ohms each, in parallel) only. This
combination has not been run. A DIP part, or a PLCC20 part in a DIP
adapter, has its VCC on socket pin 28 (PC11, 5 V tolerant).

Before the first capture, galre checks the jumpers without switching the
supply on. With only the GND rail switched on, it drives each socket pin
high through its 1K resistor, finds the pins jumpered to VCC and GND, and
only then measures the supply. If the
jumpers do not suit the chip, it stops with exit code 2 and prints what it
expected and what it found. The chip only ever sees 1K-limited drives
until the jumpers are right.

Some parts tie socket pins that are none of their signal pins to the
rails inside. An ATF22V10C in a PLCC28 has VCC on pin 1 as well and GND
on pins 8, 15 and 22, where a GAL22V10 has no connection, and the check
finds them as jumpered. galre takes rails on such pins as they are, if
the VCC and GND pins themselves are found, and says so ("jumper check:
socket pin 1 (VCC) and socket pins 8, 15, 22 (GND): no pin of a
GAL22V10 in the plcc28 socket ..."). A rail on a pin of the device is
still refused.

## 4. Decide which pins to hold

galre walks every input combination of the pins it enumerates, so each
extra pin doubles the work. Some figures from the simulator's operation
count:

| Design | Pins enumerated | Board time |
|---|---|---|
| `designs/cnt16v8` (counter) | 14 | about 12 s |
| `designs/fsm22v10` (state machine) | 17 | about 110 s |
| A 22V10 ROM-board controller from the field | 19 | about 6 min |
| `designs/latch22v10` (three latches), 7 pins held | 11 | about 2 s |

With `--fix`, a pin is held at a fixed level and not enumerated:

    --fix 6-9=0,13=1

Hold a pin only if you know its level on the board the chip came from:
not connected there (hold it at 0), or tied high or low (hold it at that
level). The equations then take the held levels as given, so they match
the chip only with those pins at those levels. galre stops with "pin N is
held at V, but the GAL drives it" if a held pin turns out to be an output.

Leave pin 1 free. In a registered design it is the clock, and galre needs
it to move from state to state.

Without `--fix`, galre enumerates every signal pin. That works too, it
just takes longer. For latch designs, the learning on the host also grows
with the number of input combinations.

## 5. Run galre

    galtools/galre.py board -p /dev/ttyACM0 -d GAL22V10 -o out -t mychip --fix 6-9=0

`-t` names the design and its files (default `galre`). galre prints its
progress and keeps the same text in `out/report.txt`. A run goes like
this:

1. **Jumper check**, as above. Then galre checks that a power cycle
   resets the chip: it reads the pins after one of 20 ms (`--off`) and
   after one of a second, and makes the power cycles longer if the two
   differ.
2. **Power-up walk.** galre reads every pin for every input combination.
   Brutus drives every pin weakly, through 1K, so a pin the GAL drives
   reads the GAL's value instead of Brutus's. This finds the
   combinational outputs and the candidates for registers. The power-up
   state is then walked in six more orders, three of them with one pin
   changing at a time. A clocked design reads the same in all seven.
   Every other state is also walked a second time, one pin at a time.
3. **Clocked designs.** galre clocks every input combination into every
   state it finds, walks each new state, and returns to the state under
   test by a clocked path or by power-cycling. If a state falls back to
   the power-up state without a clock, it learns the GAL22V10's
   asynchronous reset term and explores again around it. Every sweep of
   clock edges is run twice, and must read the same (see "the chip does
   not answer the same every time" in section 6).
4. **Latches.** If the power-up walk reads differently in another order,
   the chip holds state without a clock. galre then walks the inputs in
   Gray code order (one pin changes per write) in many bit orders, and
   learns which outputs are latches and what sets and clears them.
5. **Latches in a clocked design.** If a pin changes without a clock in a
   clocked design, and it is not the reset term, galre takes it for a
   latch. It explores the registers again without that pin, then walks
   pin 1 together with the inputs, from every state, and learns the
   latches with pin 1 and the registers as their inputs. It also learns
   register inputs that read a latch, and latches on bidirectional pins.
6. **Outputs that do not settle.** If the same walk reads differently
   twice, a pin may be oscillating: an output that feeds back inverted.
   galre reads every vector many times, takes a pin for its own
   complement where it does not settle, and writes that. The source
   says in a comment which pin it is, and which outputs it took to
   follow it. A copy oscillates at its own frequency.

It writes:

- `out/mychip.pld`: the recovered design as CUPL source;
- `out/report.txt`: setup, pin roles, states, equations, checks and board
  work;
- `out/capture.jsonl`: the setup and every capture the board returned;
- with a CUPL compiler, `out/mychip.jed`, already checked against the
  captures.

## 6. Read the result

galre exits with:

| Code | Meaning |
|---|---|
| 0 | Design written; with a CUPL compiler, the JED matches every capture |
| 1 | The equations or the JED disagree with the captures |
| 2 | The jumper check failed; nothing was captured |
| 3 | The chip changes state without a clock in a way galre does not model; no equations written |

### A registered design

From `galre sim designs/fsm22v10.jed` (shortened):

    power-up walk: combinational [19, 20] (tri-state [20]), state candidates [14, 15, 16, 17, 18, 21, 22, 23] (never driven [14, 15, 16, 17, 18])
    3 states reachable from power-up; inputs [14, 15, 16, 17, 18], registered [21, 22, 23], combinational [19, 20]

    state ZZZZZ010  W=(0, 1, 0)  path []
    state ZZZZZ111  W=(1, 1, 1)  path [2083]
    state ZZZZZ000  W=(0, 0, 0)  path [2083, 2083]

    P19 = !P4 & P5 & P14
        # P4 & !P5;
    !P20 = P4 & !P22;
    P20.oe = P5;
    P21.d = P2 & P22 & !P23
        # !P3 & P23;
    !P22.d = P2 & !P22
        # P3 & P23;
    P22.oe = !P13;
    ...
    fsm.jed against the captures (3 states x 131072 input vectors): identical

- On a GAL16V8 or GAL20V8 the report may start with **"clock edges change
  what the chip drives: pin 13 is held low and read alone"** (pin 11 on a
  GAL16V8). With registers in such a chip, that pin enables their outputs
  and does nothing else, so galre holds it low and walks it alone: "pin
  13, walked alone, switches off pins 21, 22" names the registered pins.
  The source then has `Pin 13 = !OE;` and a comment that says so.
- The **power-up walk** line gives the pin roles. Pins that are never
  driven are inputs; pins whose value changes with the inputs are
  combinational outputs; tri-state ones have an output enable.
- Each **state** is listed with its register values `W` and the input
  vectors clocked in to reach it from power-up (`path`; bit b of each
  number drives the b-th enumerated pin, counted from the lowest pin).
- **Equations** use pin names `P<n>`. `.d` is a register input and `.oe`
  an output enable. On a GAL22V10, a negated `.d` (`!P22.d`) is a register
  whose output is active low: it is high at power-up and after a reset,
  and CUPL builds it that way.
- The last line is the check of the rebuilt JED. It must say `identical`.

**"the chip does not answer the same every time: clocked in from state S,
N of M input vectors read differently in 5 sweeps of the same vectors".**
galre runs every sweep of clock edges twice. Here the two differed, so it
ran the sweep five times and took each input vector to lead where most of
them said. The source says so in a comment and the run ends with a NOTE.
The JED is then checked against what most sweeps said, not against a chip
that answers the same every time: run galre again and compare the two
results, and look at the equations of the registers that the named
vectors change. Causes seen so far:

- several pins changing in one write, with firmware that has no `ser=`
  (section 10): a GAL in a PLCC28 loaded its registers, as on a clock
  edge, in one of 20 writes in which the pin that enables its outputs fell
  together with four inputs;
- a bad contact in the socket: reseat the chip.

`--once` runs every sweep once, as galre did before; a wrong reading then
passes for the chip's logic, or for a latch.

### An asynchronous reset term

From `galre sim designs/arlow22v10.jed`, whose reset input on pin 3 is
active low:

    asynchronous reset: the state 1 clocks from power-up (the last with P2=1 P3=1 P5=0) returns to the power-up state when !P3; exploring again around it
    4 states reachable from power-up; inputs [], registered [22, 23], combinational [21]
    the asynchronous reset term fires in 3 of them
    ...
    P22.ar = !P3;
    P23.ar = !P3;

The term is written as `.ar` on every register, since the GAL22V10 has one
reset term shared by all of them.

### Latches

From `galre sim designs/srnor16v8.jed`, a set/reset latch of two
cross-coupled NOR gates (pins 16 and 17), an exclusive OR of one of them
(pin 15), and a bit that sets once (pin 18):

    asynchronous behaviour: pin 18 read differently when the inputs are walked in descending order (...): the chip holds state without a clock, like a latch built from combinational feedback
    trying latches built from combinational feedback
    latch model: inputs [1, 2, 3, 4, 5], outputs [15, 16, 17, 18]
    latch model: latch pins [17, 18], combinational [15, 16], from 12 walks

    P15 = P4 & !P17
        # !P4 & P17;
    P16 = !P2 & !P17;
    P17 = P2 & !P3
        # !P3 & P17;
    P18 = P4 & P5
        # P18;

    srnor.jed against the captures (12 walks x 32 input vectors): identical
      11 walks start differently (galre does not model the latches' state at power-up), the first ...: the rebuilt chip powers up with pin 15 at 0, pin 16 at 1, pin 17 at 0, agrees from read 2

- The first line is not an error: it is how galre notices the latches.
- **Latch pins** are the outputs that hold state. Their equations read
  their own pin (`!P3 & P17` holds pin 17), as the original's do.
- **Combinational** outputs are functions of the inputs and the latch
  pins. Here pin 16, the second NOR gate, reads as `!P2 & !P17`, so one
  latch pin is enough for the pair.
- **"walks start differently"** is a note, not a failure. The state a
  latch takes at power-up is not modelled; in a cross-coupled pair it is a
  race. The rebuilt chip is checked from the first read where it agrees.

The result holds for inputs that change one at a time. Logic that reacts
only when two inputs change at the same moment is not captured.

### Latches in a registered design

From `galre sim designs/reglatch22v10.jed --fix 7-11=0,13-19=0`, two
registers (pins 22 and 23) and a latch (pin 21) that is set while the
clock is high, with an output of the latch on pin 20:

    asynchronous behaviour: reading the state 2 clocks from power-up (the last with ...) changed it: the chip changes state without a clock
    pin 21 changed: taking it for latches built from combinational feedback, or outputs of latches, and exploring the registers again without
    ...
    4 states reachable from power-up; inputs [], registered [22, 23], combinational []
    registers [22, 23]; walking pin 1 with the inputs for pins 20, 21
    latch model: latch pins [21], other outputs [20], from 20 walks with pin 1 enumerated

    P20 = P6 & P21;
    P20.oe = P4;
    P21 = CLK & !P3 & P4
        # CLK & P3 & P22
        # P3 & P22 & P21
        # CLK & P4 & P22;
    P22.d = P23;
    P23.d = P2 & !P22;
    P22.ar = !P5;
    P23.ar = !P5;

    rl22.jed against the captures (4 states x 32 input vectors, 20 walks with pin 1): identical

- The first two lines are not an error: this is how galre notices the
  latch. It may happen once per pin.
- **Latch pins** hold state; **other outputs** are functions of the
  inputs, the registers and the latch pins. Their equations may read
  `CLK`, pin 1.
- If a line says that a pin "is not always driven: enumerating it too,
  and starting again", the latch is on a bidirectional pin, and galre
  runs once more with that pin as an input too. Its `.oe` is the shortest
  product term that fits what was seen.
- "N clock edges went another way than in the sweeps" means that a
  register input reads a latch pin; the `.d` equations then name it.
- "pin N has an enable, and other logic reads it where the GAL lets go"
  is an open-drain style output that is also read as an input. galre
  runs once more with it enumerated.
- The latch's equation may have more product terms than the original.
  The extra ones (here `CLK & P4 & P22`) keep it from glitching when an
  input changes; they do not change what it does. CUPL's minimiser would
  remove them, so the `.pld` has a `MIN` statement for the latch pins;
  compile it with the command in its first comment.
- "exploring again by the registers and the levels of ... together":
  where a clock edge leads depends on a latch. galre explores once more
  with the latch levels as part of each state. This takes the firmware
  from the same commit, and more jobs.
- "N more walks, chosen to show product terms deciding a latch where no
  walk had": galre checked what its equations only guessed, and learned
  from the walks that came out otherwise.
- "not seen, for no walk tried gets there (N): !P15 by ... with P8
  high; ...": the named product term decides the latch with that pin at
  that level, by the equations, but the chip was never seen there. The
  term may lack a literal (`!P8` in the example). "... by itself"
  instead of a pin says that no walk showed the term deciding the latch
  on its own anywhere: it explains a step in which several latches
  moved at once, and the chip may do that step by other terms. If the
  chip's behaviour in such a case matters, look at it by hand.
- "P17 has a product term that is true only in passing: ...": the term
  reads an output together with inputs at levels the output does not
  have once it has followed them, so it is true only for that output's
  gate delay: a pulse, as in an edge detector. The equations reproduce
  it, and the source says so in a comment. Check a copy on the board;
  its delays decide whether the pulse is long enough. A real GAL16V8
  with `designs/edgelatch16v8` in it never took the edge; with the two
  delays of `designs/edge2latch16v8` it does. Settled pins do not show
  how late a copy is, so if other outputs read the same as the one in
  the term, galre writes them as a chain ("P16 is written as following
  P14, not the inputs"), for the longest pulse the original can have
  had. If the copy then misbehaves elsewhere, write that output with
  its inputs again.
- "pins ... taken to move after the other latches of a step": several
  latches change in one step, and with these following the others the
  equations fit the macrocells; they read the others' pins.

### Resolving a "not seen" term

A "not seen" term fits the captures but was never the lone reason the chip
did something, so it is a guess. Whether it matters comes down to one
question: does the chip ever reach the state the term decides? Three cases
came up on real chips, each with a way to settle it rather than guess.

1. **The state is reachable.** Build the clock path to it — the report's
   state table gives one (`path` is the clock vectors; `drives(path)` turns
   them into pin levels). Replay the path in the simulator on the recovered
   JED, read the pin the term decides, then replay the same path on the
   board (`BrutusRig.walk`) and compare. Agreement confirms the term; a
   difference is the chip correcting the guess. A GAL16V8 FSM's one unseen
   latch term was confirmed this way.

2. **The state is not reachable.** Then the term is a don't-care and
   cannot affect the chip. To be sure, walk the reachable graph in the
   simulator (`SimRig`, which uses the firmware for a latch design): a node
   is the registers together with the latch pins' levels, a step is a clock
   of one input vector. If the search finds the same count the run reported
   ("N states by registers and latch levels"), it has the whole reachable
   set, and a term whose state is not in it is a don't-care. Six hold terms
   of a GAL16V8 were shown so: the search reproduced galre's 19 states
   exactly, and none held the pin low in the states those terms needed.

3. **The term reads only register or latch bits, not input pins ("... by
   itself").** galre confirms a term by changing one input pin and watching
   the pin follow; it cannot toggle a register or latch bit that way, only
   by clocking, so such a term is reported "not seen" even where the chip
   plainly obeys it. Confirm it with a clocked transition: find two
   reachable states that differ in the register bits the term reads, clock
   from one to the other, and watch the pin move as the term says. Two
   latch terms `!P16 = !P12 & !P18` (and the same on P17) were confirmed so
   — clocking from a state with P18 high to one with P18 low, P12 already
   low, drove both pins low.

## 7. Check the result on a real chip

The check against the captures shows that the JED reproduces everything
galre saw. To check the chip itself, program a blank GAL with
`out/mychip.jed`, run galre on the copy with the same options, and
compare:

    galtools/galre.py board -p /dev/ttyACM0 -d GAL22V10 -o copy -t mychip --fix 6-9=0
    diff out/mychip.pld copy/mychip.pld

The two `.pld` files should be the same. A difference points at behaviour
the copy does not reproduce.

**A cross-check without a blank chip.** Reading the same chip a second
time with a different stimulus catches a wrong guess that the first run's
own captures never could. Run again with `--no-serial` (every pin of a
vector changes in one write, in no certain order) and a deeper
`--survey 128`, then compare the two results (from the `galtools`
directory, so `import verify` finds it):

    galtools/galre.py board ... -t mychip --no-serial --survey 128 -o check
    diff <(grep '^L' out/mychip.jed) <(grep '^L' check/mychip.jed)   # fuse maps
    python3 -c "import verify; print(verify.compare_jeds('out/mychip.jed', 'check/mychip.jed', sic=True))"

`compare_jeds(..., sic=True)` returns `({}, None, [0, 0])` when the two
agree under single-input-change stimulus. Identical fuse maps and a
`[0, 0]` here are a strong independent check; several GAL16V8 latch and FSM
chips passed it. The multi-pin writes and deeper survey are independent
stimulus, so this catches more than a second run with the same options.

**When the cross-check will not converge (exit 3) but the first run did.**
A chip can reverse cleanly under the default one-pin-per-write stimulus and
then fail under `--no-serial`, because a pin races only when several inputs
change into the clock edge at once: the `--no-serial` run saw a register
pin "hold state without a clock" and gave up, where the serial run read it
as a clean register every time. That exit 3 is a finding, not a failure —
it names the pin that races. Use a second *serial* run with a different
`--survey` as the comparable cross-check, and keep the `--no-serial`
report as the record of the race. A memory-timing GAL16V8 (a RAS strobe
generator) behaved exactly so on pin 14.

## 8. Redo the analysis without the board

    galtools/galre.py replay out/capture.jsonl -o out2

The device, held pins and title come from the recording. A recording
replays only with a galtools version that asks the board the same
questions; after an update that changes the captures, run on the board
again.

## 9. Practise without hardware

`sim` runs a simulated chip from a JED, then also compares the rebuilt
JED with the original under random stimulus:

    galtools/galre.py sim galtools/designs/fsm22v10.jed -o /tmp/fsm

A design with an asynchronous reset term or latches is simulated through
the firmware built for the host (needs a C compiler), one port write at a
time, with the chip simulated in C too; that takes seconds, also with
every pin enumerated. The test
designs in `designs/`, with the pins the tests hold:

| Design | What it shows | `--fix` |
|---|---|---|
| `cnt16v8` | 2-bit counter | |
| `fsm22v10` | 3-state machine, output enables | |
| `comb16v8` | combinational only | |
| `cnt20v8` | GAL20V8, registered mode: counter, pin 13 as the registers' enable | |
| `regs20v8` | GAL20V8 with six registers, one of which never changes, and an output that reads registers only: pin 13 switches six outputs on at once | `5-11=0,14-15=0,23=0` |
| `lowreg22v10` | a 22V10 that looks like a registered GAL20V8, but for a register that is low after power-up | `4-11=0,14-19=0,23=0` |
| `comb20v8` | GAL20V8, complex mode: an output that reads another output's pin | |
| `comb22v10` | GAL22V10 without registers that reads pin 1 and an I/O pin | `4-11=0,15-21=0` |
| `simple20v8` | GAL20V8, simple mode | |
| `ar22v10` | asynchronous reset term `P3 & !P4` | `6-11=0,13-20=0` |
| `arlow22v10` | active-low reset input and register outputs | `4=0,6-11=0,13-20=0` |
| `arw22v10` | reset term that reads a register | `4=0,6-11=0,13-20=0` |
| `aropen22v10` | reset term that reads an I/O pin, an open-drain copy of a register that a register input reads back | `5-11=0,13-15=0,17-18=0,20-21=0` |
| `latch16v8` | set/reset and transparent latch | `7-9=0,11-15=0,19=0` |
| `latch22v10` | three latches in a chain, an output of two of them | `7-11=0,13-19=0` |
| `dlat22v10` | two transparent latches with one enable | `5-11=0,13=0,17-23=0` |
| `srnor16v8` | cross-coupled NOR latch, a bit that sets once | `6-9=0,11-14=0,19=0` |
| `reglatch16v8` | a register and a latch | `5-9=0,11=0,12-16=0,19=0` |
| `reglatch22v10` | registers, and a latch that reads the clock pin | `7-11=0,13-19=0` |
| `latchd16v8` | a register input that reads a latch | `5-9=0,11=0,12-16=0,19=0` |
| `trilatch22v10` | a latch on a bidirectional pin, read by an output and a register | `7-11=0,13-20=0` |
| `oeread22v10` | an enable that reads another output's pin | `4-11=0,13-20=0` |
| `oesel20v8` | GAL20V8, complex mode: an output enabled while another output's select (four inputs) is off, as on a PAL20L8 | `1=0,8-11=0,13-17=0,21-23=0` |
| `quietlatch16v8` | a latch that only shows when one pin changes at a time | `2=0,6-9=0,11-16=0,19=0` |
| `racelatch16v8` | a latch held by another output's pin, with a race | `6-9=0,11-14=0,18-19=0` |
| `chain16v8` | three latches that set each other off in one step, an output with an enable | `8-9=0,11-14=0,19=0` |
| `clklatch22v10` | no registers: a latch that is open while pin 1 is high and looks like a register when clocked | `7-11=0,13-20=0` |
| `oelatch16v8` | registered GAL16V8 with a latch, pin 11 not held: a register with a constant input, an output that shows a register | `6-9=0,12=0,14=0` |
| `routelatch22v10` | a register that loads only with a latch set on the way to the state: explored by registers and latch level together | `5-11=0,13-20=0` |
| `latchfollow16v8` | two latches that set together, and a third that follows them through one term | `12-14=0,19=0` |
| `edgelatch16v8` | an edge detector made from an output's gate delay, an output with an enable | `7-9=0,11-14=0,19=0` |
| `edge2latch16v8` | the same with the delay of two outputs: a real GAL16V8 takes the edge with it, and never did with `edgelatch16v8` | `7-9=0,11-13=0,19=0` |
| `latchread20v8` | GAL20V8 with a latch, and an output that reads another output's pin and the latch | `5=0,8-11=0,13=0,16-17=0,19=0,21=0,23=0` |
| `osc16v8` | an output that feeds back inverted and oscillates, and one that follows it | `5-9=0,11-16=0,19=0` |
| `oscstate16v8` | an oscillating output and a latch in one chip: galre stops | `6-9=0,11-16=0,19=0` |
| `buried22v10` | a register that never reaches its pin: galre stops | `5-11=0,13-21=0` |

## 10. When galre stops

**Exit code 2, "no CUPL compiler" or "CUPL does not build a design".**
Nothing was run. galre found no compiler, or the one it found gave no JED
for one gate on this device (the report has what it printed; a missing
device library is the usual reason). Install it or name it with `--cupl`.
`--no-cupl` records without it: the equations are then written, but not
built and not checked, until the recording is replayed with a compiler.

**Exit code 2, jumper check.** Set the jumpers as printed under
"expected". The detection has been checked on one board only; the report
lists its readings for every pin. If you are sure the jumpers are right
and the detection is wrong, `--no-jumper-check` turns the check off, both
in galre and in the firmware.

**A traceback ending in `CaptureError: pld capture set ...: Invalid ...`.**
The firmware is older than galtools. Install the firmware from the same
commit (section 2).

**"pin N is held at V, but the GAL drives it".** Remove that pin from
`--fix`.

**"This firmware changes several pins in one write (it has no ser=)".**
The run goes on. With that firmware, the pins that change in one write
reach the chip in no certain order, and a chip may now and then take that
for a clock edge (see "the chip does not answer the same every time" in
section 6). Install the firmware from the same commit (section 2).

**"not a GAL20V8 with registers and nothing else, as seen with pin 13 held
low: ..." and "starting again with pin 13 walked like the other inputs".**
The run goes on. Clock edges changed what the chip drives, so galre took
it for a chip with registers and held the pin that enables them; the rest
of the line says what did not fit (latches as well as registers, or a pin
that the enable switches off and that is no register). It reads the chip
again as it reads one without registers. `--no-oe-first` skips the first
try.

**Registers that change without a clock: "the chip holds state without a
clock", then "not latches alone", for a chip that has registers.** On a
board, a chip can take it for a clock edge when many of its outputs are
switched on at once, each against the level the board holds its pin at. A
PALCE20V8 in a PLCC28 did, every time the pin that enables its eight
registered outputs fell while six or more of their pins were held low.
galre keeps the enable pin of a GAL16V8 and a GAL20V8 out of such walks
(above). Outputs that a product term enables are not covered: on a
GAL22V10, hold the input that enables them at the level that keeps them on
(`--fix 13=0`, say). The equations then lack that enable; add it by hand,
and check it with a walk of that pin alone. What may cure it at the source
is a capacitor of 100 nF from the PLD's ground rail to the board's ground,
across Q2: the chip's ground reaches the board's only through that FET,
while what its outputs charge is referred to the board's ground. That has
not been tried.

**"A power cycle of 20 ms does not reset this chip ...: power is now off
for N ms in every power cycle".** The chip keeps its charge while the
supply is off, and came up in another state than after a second without
power. galre goes on with longer power cycles, which makes a run with many
of them slower; hold more pins (section 4) if it takes too long. `--off N`
sets the time to start from.

**"two power cycles and the same clocks did not lead back to the state
the job started from ...; running the job again".** A wrong reading, or a
bad contact. The job is run again, twice at most. If that does not help,
galre stops with "could not get back to the path state": then the chip
may keep its charge through the power cycles, in a way that the check at
the start did not show. Give a longer `--off`, 200 for example.

**"The rebuilt JED could not be checked against the captures: ..."**, exit
code 1. The captures are complete and the equations are written, but the
JED was not simulated: for a design with latches or a reset term, or one
with registers whose pin 1 the walks drive, that takes the firmware built
for this computer, so a C compiler and `fw/` beside `galtools/`. Replay
the recording where both are (section 8).

**Exit code 3.** The message before "no equations written" says why:

| Message | Meaning |
|---|---|
| "pin N is a register and low after power-up. The registers of a GAL20V8 are high then ...: this chip is another device" | A GAL16V8 or GAL20V8 resets its registers at power-up, and they stand behind an inverting buffer, so every registered output is high then. A 22V10 has the same pins as a GAL20V8 and sets the polarity behind the register: run again with `-d GAL22V10`. galre stops as soon as it has seen the register change, before the sweeps. A chip that the power cycle does not reset looks the same; galre checks for that at the start, but sees it only where the state shows with every input low or high. If in doubt, try `--off 500`. |
| "pin N read differently when the same walk is repeated (...), but the same every time when one input changes at a time" | Where a step changes several inputs, they reach the chip in another order each time, and a latch takes that differently. Not a fault: galre goes on with the latch analyses, which change one input at a time. If no circuit of latches explains the chip, it reads every vector many times, in case an output oscillates at few inputs. |
| "the same walk read differently twice on ..." | A pin reads differently on the same inputs, also when one input changes at a time. galre goes on to see whether it is an output that oscillates ("trying an output that feeds back inverted"); this is the reason only if one of the next two follows. |
| "pin N reads unsteadily at ... input vectors, and settles at ... of them in another walk order" | Not an oscillator, which fails to settle at the same inputs every time: a bad contact in the socket or a floating pin. Reseat the chip. |
| "pin N settles at ..., but high in one walk order and low in another: the chip holds state as well as oscillating" | An oscillating output together with latches or registers, which galre does not model. |
| "... is 1 once and 0 once: not a circuit of latches on those pins" | Not latches alone. galre goes on to try registers and latches together; this is the reason only if that fails too. |
| "the registers do not follow the transitions the sweeps and the walks showed" | The registers go another way than learned, and no latch explains it: state that no pin shows, or readings that do not repeat. |
| "... led to state ..., but the same clocks from power-up lead to ..." | The same: a register that never reaches a pin, or readings that do not repeat (reseat the chip). In a design with latches galre first explores again by the registers and the latch levels together ("exploring again by the registers and the levels of ..."); this is the reason only if it shows again after that. |
| "... leads to a state the sweeps did not find (...): no sequence of clocked vectors leads there" | A state that is reached only with a latch at a level that it has after inputs changed without a clock. galre explores by registers and latch levels, but every state by clocked vectors. |
| "... is 1 once and 0 once: the pin oscillates there ..., or it is not a circuit of registers and latches on those pins" | The same point was seen with two outcomes. galre first tries again with every output pin as a signal of its own ("trying again with every output pin ..."); this is the reason only if that fails too. Then: an output that oscillates, or state that no pin shows. |
| "N steps are not explained by one circuit of latches (the first: pins ... change at ...)", "latch pins ... change together at ..., in no order that agrees with the other walks" or "checking the steps against the learned circuit keeps adding to it" | A step whose outcome depends on more than the levels galre sees, such as a race that the chip's delays decide. |
| "the model of registers and latches did not predict ..." | Latches in a clocked design that behave in a way galre's model does not cover. |
| "latch pin ... is not driven" | A latch in a clocked design with a tri-state output. |
| "walks that change one input at a time do not" | The chip reacts only to several inputs changing at once. |
| "latch pins ... change together ..., in no order that agrees with the other walks" | Latches that galre cannot separate. |
| "outputs ... are not always driven" | A latch design with tri-state outputs. |
| "the latch model did not predict ..." or "the latch model does not predict the walks" | Latches that behave in a way galre's model does not cover. |
| "... returns to the power-up state without a clock, but not for the inputs of one product term" | Something other than the GAL22V10's reset term clears the registers. |
| "walking the inputs in state ... changed it" or "reading the state ... changed it" | If "taking it for latches" follows, galre goes on. Otherwise: a registered design whose state changes without a clock in a way that is neither the reset term nor a latch pin. |

A reproducible exit 3 is not proof that the chip really does something
galre cannot model. A marginal contact reads the same every time, so two
identical runs can both be wrong: one PALCE16V8 stopped with exit 3 twice,
byte for byte, on a pin that looked like a race (and another pin stuck
low), and came up a plain combinational chip, cross-checked clean, after a
clean reseat. Reseat and run again before concluding the part is
unreversible. The same cause wears another disguise: if an output's cover
will not fit the device **and** some macrocell pins read "never driven"
**and** the state graph is path-dependent ("a state no pin shows"), suspect
a contact-starved *registered output* — drive-fight read a driven register
as an undriven input, hiding state bits and inflating a neighbour's cover.
A PALCE20V8 that way showed 5 of 8 registers and a 15-term output; a reseat
gave all 8 registers, 145 states and a clean fit. Reseat before reaching
for buried-state inference or a larger device.

**Exit code 1.** The equations or the JED disagree with some capture; the
report lists the first differences. A marginal contact or slow edges can
cause this. Reseat the chip and try a longer settle time after each write,
for example `--settle 5` (default 1 µs). If it persists, keep
`capture.jsonl`: replaying it shows the same differences without the chip.

**It takes too long.** Hold more pins (section 4).

## What galre cannot see

- States that cannot be reached from power-up. The rebuilt chip matches
  the original only on reachable states.
- Registers that never reach a pin (buried registers).
- A combinational use of pin 1 in a registered GAL22V10 without latches:
  pin 1 stays low except for clock edges. (With latches, galre walks pin 1
  too.) A latch that is open while the clock is high and holds while it
  is low looks like a register.
- A combinational output that depends only on registers looks like a
  register and is written as one. It behaves the same on the pins.
- For latches: inputs changing at the same moment, and the state at
  power-up. In a clocked design also: a state that is reached only with
  a latch at a level that no sequence of clocked vectors leaves it at.
- Timing below the settle. galre reads each pin after a settle (1 µs by
  default), so it records the level a pin comes to rest at, not when it
  gets there. A *clock-counted* delay is no problem: a counter that times
  out after N clocks — like the A4091's ROM-access timer, a GAL22V10 that
  counts its 25 MHz clock through ten states for a 400 ns ROM cycle — is an
  ordinary registered state machine, and galre recovers it in full, because
  the delay lives in states and clock edges it drives and reads. What it
  cannot see is timing *below the settle*: a strobe's width, the delay of
  one edge after another, a pulse shorter than the settle, and the
  propagation delay of a chain of combinational outputs. A GAL does make a
  delay that way too — each macrocell a signal passes through adds one
  propagation delay (a few ns, by the speed grade), which is how the edge
  detectors in section 6 catch an edge, and the only delay it makes without
  the clock. At rest a chained copy reads the same as its source, so galre
  collapses the chain to one equation unless the delay makes a pulse that
  latches something (then it is kept — see "true only in passing" and
  "written as a chain" in section 6). A feedback "hold" term likewise reads
  as a steady-state latch, not as any delay it is built on. Measure
  sub-settle timing on the live chip with a scope or logic analyser.

See the Limits section of [README.md](README.md) for the full list.
