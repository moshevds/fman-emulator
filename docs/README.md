# FMan Controller ISA & Architecture Documentation

This directory holds reference documentation for the LS1046A Frame Manager (FMan) controller
RISC architecture and assembly syntax, copied from the companion `qe-isa-research` project so
that `fman-emu` is usable without external documentation.

| Document | Contents |
| --- | --- |
| [fman-architecture-explainer.md](fman-architecture-explainer.md) | Standalone overview of the FMan controller RISC, registers, predicates, ALU/bitfield operations, memory model, DMA, control flow, and task control |
| [assembly-language.md](assembly-language.md) | Semantic and encoding-level assembly syntax, decorators (`{publish}`, `{discard}`, `{select=pN}`, `{next}`, transforms, ...), directives, and instruction forms accepted by `qe-asm` / `fman_emu.assemble` |
| [fman-task-lifecycle.md](fman-task-lifecycle.md) | FPM task slots (TNUMs), register lifetimes across scheduler boundaries, `park.cont`, `wait.cont`, `task.handoff`, `task.retrigger`, `task.boundary`, `task.redispatch`, and request lines/timers |
| [fman-task-and-unit-state.md](fman-task-and-unit-state.md) | Controller vs task vs fixed-unit vs predicate state domains and the `70`–`7F` fixed-unit interface |
| [fman-checksum-lifecycle.md](fman-checksum-lifecycle.md) | Separation between Rx BMI gross sum, hard Parser checksum validation, Controller `csum.*`/`crc16.*` accumulation, and Tx BMI checksum insertion |

> [!NOTE]
> These documents are reconstructed from NXP manuals and LS1046A hardware experiments, not
> NXP-authored ISA manuals. References inside them to `analysis/`, `hardware/captures/`, or
> other `docs/*.md` files point to the upstream research repository.
