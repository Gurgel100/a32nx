# powernet — a declarative power distribution network language

`powernet` lets you *describe* an aircraft electrical distribution network —
generators, buses, circuit breakers, contactors, transformers and consumers —
as data, instead of hand-writing the per-tick wiring sequence. The description
is compiled to the primitives of the existing [`Electricity`] graph engine, so
a `PowerNet` integrates into the current architecture as one more
`SimulationElement` and exports the same simulator variables the instruments
and other systems already read.

[`Electricity`]: ../electrical/mod.rs

## Why

The A320 and A380 electrical systems (~9.5k LOC) today hardwire the network
imperatively: every contactor is a `close_when(predicate)` call re-evaluated in
a hand-sequenced update method, relay timing exists in exactly one place on the
A320 AC side, circuit breakers are not modelled in the graph at all, and any
topology change means editing the wiring sequence itself. The intent and the
topology are impossible to tell apart from the code.

## The language

A network is a [`PowerNetSpec`] built once at initialisation:

```text
network A320_AC {
    bus AC_1        = AlternatingCurrent(1)
    bus AC_ESS      = AlternatingCurrentEssential

    generator ENG_GEN_1            // device bound at wire time
    transformer TR_1               // device bound at wire time

    contactor 14PU  between AC_2 -> TR_1
        relay  instant
        guard  bus(AC_2).powered() && not(input(TR_2_FAILED))

    contactor 3XC2  between AC_2 -> AC_ESS
        relay  delayed true(3s)    // pull-in after 3 s, instant drop
        guard  bus(AC_2).powered() && input(AC_ESS_FEED_ALTN)

    circuit breaker CB_FUEL_PUMP_1 between DC_1 -> FUEL_PUMP_1_BUS
        tripped when input(CB_FUEL_PUMP_1_TRIPPED)

    consumer FUEL_PUMP_1 on FUEL_PUMP_1_BUS demand 230 W
}
```

Rendered in Rust through the builder API (`PowerNetSpec::builder()`), the guard
language is an expression tree (`Expr`): `all([...])`, `any([...])`,
`.not()`, over the signals

| Signal | Meaning |
|---|---|
| `bus(name).powered()` / `source(name).powered()` | the node is energised (has a potential origin) |
| `contactor_closed(name)` / `breaker_closed(name)` | the switching device conducts |
| `input(name)` | an external boolean pushed in by the owner each tick (pushbutton positions, APU availability, speed conditions, CB trip signals, …) |

### Relay types

| Type | Behaviour | Models |
|---|---|---|
| `RelayLogic::Instant` | closed while the guard holds | normal contactors |
| `RelayLogic::DelayedTrue(d)` | closes after the guard has held for `d`; opens immediately | AC ESS feed transfer (3 s) |
| `RelayLogic::DelayedFalse(d)` | closes immediately; opens after the guard has been false for `d` | make-before-break guards |
| `RelayLogic::LatchedTrue { reset }` | closes on guard, stays closed until `reset` | latched isolation relays |

All relays support `starting_closed(true)`. The delay relays reuse the proven
`shared` logic gates.

## Per-tick semantics (deliberately identical to today's hand-written wiring)

1. The owner pushes external booleans in (`net.set_input(..)`), overrides CB
   state if applicable, then calls `net.wire(context, electricity, &binding)`,
   where `binding` associates declared device names with the physical device
   implementations (`EngineGenerator`, `TransformerRectifier`, …).
2. `supplied_by` is emitted for every bound generator and every node id is
   resolved.
3. Elements are then walked **in declaration order**. A contactor evaluates
   its guard against the *live, partially built* graph — exactly like the
   hand-written code does today, where a contactor sees the edges emitted
   earlier in the same tick — updates its relay state machine (using
   `UpdateContext::delta`), and its edges are emitted once both ends have a
   resolved state.
4. `transform_in` is emitted at the transformer's declared position. Wires
   flowing *into* a transformer must therefore be declared before the
   transformer entry; a debug assertion catches violations after the pass
   (the one real ordering hazard of the underlying engine).
5. Distribution (`receive_power`) and consumption (`consume_power`) run through
   the existing engine; declared consumers book their demand against the
   origins energising their bus.

## Integration

* `PowerNet` implements `SimulationElement`; it plugs into an aircraft's
  `update_before_power_distribution` like any other system.
* Simulator variables are unchanged: `ELEC_{BUS}_BUS_IS_POWERED`,
  `ELEC_..._BUS_POTENTIAL_NORMAL` (DC battery bus) and
  `ELEC_CONTACTOR_{tag}_IS_CLOSED` for every contactor. Circuit breakers are
  new and export `ELEC_BREAKER_{tag}_IS_TRIPPED`.
* Bus elements own a `Failure` slot (`FailureType::ElectricalBus`), preserving
  failure-system parity.
* Physical devices are never wrapped or reimplemented: they are *bound* to the
  declared generator/transformer names each tick
  (`PowerNetBinding::with_source("ENG_GEN_1", &gen)`), and their own ids are
  used, so `PotentialOrigin` accounting is untouched.

## Migration roadmap

1. This module: language, engine, tests, and an A320-style reference network.
2. Convert the A320 AC distribution (generators → bus ties → AC1/AC2 + TRs)
   while keeping the existing electrical test suite green.
3. Convert the A320 DC/battery/essential network; then the A380.
4. Remove the superseded hand-written wiring.
