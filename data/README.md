# Test data

Files the Rust tests read, copied from the Kiln OS tree (bleeding-edge
751bc479) so this repository builds and tests by itself. In Kiln OS they
live elsewhere; the paths in the code point here.

| Here | In Kiln OS | Used by |
|---|---|---|
| `mcu-dicts/` | `klipper/mcu-dicts` | the data dictionaries of the Klipper firmware on the AD5X's boards (mainboard, eboard; IFS); `FLASHED` and `FLASHED_IFS` name the versions. kiln-host embeds the mainboard and eboard ones (pin names); kiln-proto and kiln-serial tests |
| `api-replay/` | `tools/edge-oracle/api/replay` | kiln-api-replay (feature `test-harness`): webhooks request scripts and klippy's recorded answers |
| `mesh/` | `tools/edge-oracle/mesh` | bed_mesh fade and screws_tilt_adjust cases, values printed by the pinned Python |
| `reactor-scenarios/` | `tools/edge-oracle/reactor-py/scenarios` | kiln-reactor's scenario tests (the traces klippy's reactor.py printed are in `rust/kiln-reactor/tests/data`) |
| `kiln-extras/common/extras/` | `klipper/common/extras` | two Kiln OS modules: `pcb_fan_watch.py`, for a kiln-host test that checks which modules have no status; `ad5x_plugins.py`, for the test that reads `PLUGIN_API_VERSION` as kiln-host reads it from klippy |
| `plugins/spoolman/` | `tools/edge-oracle/catalog/spoolman` | the kiln-spoolman plugin's klippy module, whose sha256 the native port checks |
| `plugins/nozzle-guard/` | `klipper/plugins/nozzle-guard` | the nozzle guard plugin's klippy module and plugin.json, whose sha256 and version the native port checks |
| `host/native-ports.json` | `tools/edge-oracle/host/native-ports.json` | the expected `kiln-host --native-ports` answer (the boot switch's check) |
| `host/h1-sections/`, `kiln-fs/p-sections/` | `tools/edge-oracle/host/h1-sections/`, `tools/edge-oracle/kiln/fs/p-sections/` | kiln-config's plugin section checks (config_sections_as_cpython) |
| `klipper-patches/` | `buildroot/patches/shared/klipper` | Kiln OS's optional Klipper patch for the 50 ms trsync timeout; a kiln-host test reads its new value as kiln-host reads it from klippy's mcu.py |

The Python files and the patch are Kiln OS's (GPLv3; the Python files' headers say so). The scripts that
make these files run Python klippy and need the Kiln OS tree.
