# Code Organization

The firmware in `AMS/` is split into layers. ST HAL, CMSIS and FreeRTOS code stays under `AMS/board/`.

| Layer | Holds | May include |
|---|---|---|
| `app/` | tasks, app state, CLI, diagnostics, CAN update | everything below |
| `logic/` | the decisions, no hardware access | `logic/`, `config/` |
| `drivers/` | chips and buses | `drivers/`, `board/`, `shared/`, `config/` |
| `board/` | pins, clocks, interrupts, CubeMX and vendor code | `shared/`, `config/` |
| `shared/` | files kept identical in DER26-AMS and DER26-ECU | `config/` |
| `config/` | pack size, build profile, task rates | nothing else |

`ci/scripts/check_layers.py` checks this table. Older includes that still break it are listed in `ci/scripts/layer_exceptions.txt`. That list only gets shorter.

## Where new code goes

- A limit, filter, model or fault rule goes in `logic/`, in the folder for its subject.
- Code that talks to a chip, pin or bus goes in `drivers/`.
- A task, a CLI command or anything that ties parts together goes in `app/`.
- A number that describes the pack or the build goes in `config/`.
- A change in `shared/` must be made in both repos.

See [`CODE_MAP.md`](CODE_MAP.md) for the files behind each job.
