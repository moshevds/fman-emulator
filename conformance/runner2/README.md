# Conformance op-stream library (format v2)

`runner.py` builds and decodes op streams (stream format version 2) and records probe check
results; `fman.py` provides the FMan/BMan bring-up sequences that the conformance probes use.
The conformance suite executes these streams against `fman_emu.probe_runner.EmuBoard`.

Real-hardware board transport (`--board`, UART/JTAG runner loading and lab-host traffic) is
maintained on a separate branch (`board-probe-runner`) and is out of scope of the standalone
emulator release.
