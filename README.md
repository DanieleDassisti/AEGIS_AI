# AEGIS-AI: Autonomous Emergency & Guardian In-flight System

AEGIS-AI is a hybrid avionics safety project pairing a deterministic C11 flight envelope protection kernel with continuous pilot behavioral and biometric risk monitoring. The simulation loop supports JSBSim when installed and includes a 50 Hz 6-DOF Python aerodynamic fallback (`Simplified6DOFFDM`).

## Project Vision and Philosophy

AEGIS-AI is designed as an emergency backup layer rather than a replacement for the human pilot, following Human-Autonomy Teaming principles:

- **Continuous risk monitoring:** Fuses control activity, aircraft attitude, terrain closure, and crew heart-rate telemetry into a bounded Dynamic Risk Score (`[0.0, 1.0]`).
- **Deterministic safety logic:** All state transitions, challenge countdowns, fuel-cutoff lockouts, and PD/PID control laws run in compiled C11 (`-std=c11`, zero heap allocation).
- **Last-line autonomous recovery:** Flight-control override activates only when the crew is unresponsive (e.g., acute hypoxia) or executing destructive/erroneous actions (imminent CFIT dive or shutting down a healthy engine during an engine failure).

## Architecture

```mermaid
flowchart LR
    FDM["Flight Dynamics Model (JSBSim / 6-DOF Fallback)"] -->|"TelemetryInput (50 Hz)"| AI["Pilot Behavioral Monitor (ai_python)"]
    FDM -->|"Raw Telemetry"| KERNEL["C11 Safety Kernel (core_c/src/safety_fsm.c)"]
    AI -->|"Dynamic Risk Score & Diagnostics"| DECK["Crew Alert & Challenge"]
    DECK -->|"challenge_ack"| KERNEL
    KERNEL -->|"ControlOutput (PD/PID + Lockout)"| ACT["Control Surfaces & Fuel Cutoffs"]
    ACT -->|"Actuator Commands"| FDM
```

| Directory | Contents |
| :--- | :--- |
| `core_c/include`, `core_c/src` | C11 safety FSM, panic fuel-cutoff lockout, and PD/PID recovery controllers |
| `ai_python/` | Crew behavioral/biometric risk monitor and JSON telemetry recorder |
| `sim_bridge/` | `Simplified6DOFFDM` (50 Hz), `JSBSimFDM` adapter, `create_fdm()` factory, and `ctypes` bridge |
| `scenarios/` | Closed-loop fault scenarios (hypoxia, CFIT override, engine panic lockout) |
| `tests/` | C11 unit tests (`test_safety_fsm.c`) and `pytest` integration tests |
| `scripts/` | Pre-push security scanner (`security_audit.py`) |

## Escalation States and Alarm Codes

### FSM Escalation Levels (`SafetyState`)

| Value | State | Description |
| :---: | :--- | :--- |
| `0` | `STATE_NORMAL` | Nominal flight; pilot inputs pass through directly. |
| `1` | `STATE_ADVISORY` | Early anomaly (`inactivity >= 5s`, HR out of range, or `|roll| > 20 deg`). |
| `2` | `STATE_WARNING` | High-risk envelope excursion, sustained inactivity + biometric anomaly, or panic cutoff lockout. |
| `3` | `STATE_CHALLENGE_PILOT` | Challenge-response countdown (`8.0s` for hypoxia, `1.5s` for imminent CFIT); cancellable via `challenge_ack`. |
| `4` | `STATE_AUTONOMOUS_RECOVERY` | Latched override (`override_active = true`) running Wings-Level PD, Pitch PID, and altitude/terrain recovery. |

### Diagnostic Alarm Codes (`AlarmCode`)

| Code | Name | Meaning |
| :---: | :--- | :--- |
| `0` | `ALARM_NONE` | Nominal flight parameters. |
| `101` | `ALARM_PILOT_INACTIVITY` | Sustained zero stick activity (`|stick| < 0.01`). |
| `102` | `ALARM_BIOMETRIC_ANOMALY` | Heart rate above `135 bpm` or below `45 bpm`. |
| `201` | `ALARM_EXCESSIVE_ATTITUDE` | `|roll| > 25 deg` or pitch outside `[-15, +25] deg`. |
| `301` | `ALARM_CFIT_IMMINENT` | Terrain Time-To-Impact `< 12s` or critical low-altitude sink rate. |
| `401` | `ALARM_ENGINE_PANIC_LOCKOUT` | Fuel-cutoff command blocked on healthy engine during single-engine failure. |

## Fault-Injection Scenarios

1. **Cruise Hypoxia (`scenarios/scenario_hypoxia.py`)**
   - Starts at `32,000 ft`, `280 KIAS`.
   - Injects stick inactivity (`> 15s`), heart rate spiking `> 135 bpm` then dropping `< 45 bpm`, and an uncommanded roll upset `> 25 deg`.
   - Transitions through `STATE_CHALLENGE_PILOT` (`8.0s`) into `STATE_AUTONOMOUS_RECOVERY`, leveling wings and descending to `10,000 ft`.

2. **Imminent CFIT Override (`scenarios/scenario_cfit_override.py`)**
   - Starts at `3,500 ft AGL`, `180 KIAS`.
   - Sustains `stick_input_y = -0.95` driving pitch past `-22 deg` and descent rate below `-4,200 fpm`.
   - Triggers CFIT detection (`TTI < 12s`), shortens challenge to `1.5s`, and executes a `+12 deg` pull-up (with pitch-up limiting above `35 deg` bank) while maintaining `AGL > 0 ft`.

3. **Engine Failure and Panic Cutoff Lockout (`scenarios/scenario_engine_panic.py`)**
   - Starts at `8,000 ft`, `210 KIAS`.
   - Fails Engine 2 (`N1 -> 12%`), then injects `fuel_cutoff_cmd_1 = True` on healthy Engine 1 (`92%`) after `4s`.
   - Engages `ALARM_ENGINE_PANIC_LOCKOUT` (`safe_fuel_cutoff_1 = False`) and applies automatic rudder compensation (`0.0065 * (engine1_n1 - engine2_n1)`).

## Build and Verification

### 1. Compile the C11 Kernel

Using CMake:

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --config Release
ctest --test-dir build --output-on-failure
```

Or directly with `gcc`:

```bash
# Linux
mkdir -p build
gcc -std=c11 -O2 -Wall -Wextra -Werror -fPIC -shared -Icore_c/include core_c/src/safety_fsm.c -o build/libaegis_core.so -lm

# macOS
mkdir -p build
gcc -std=c11 -O2 -Wall -Wextra -Werror -fPIC -shared -Icore_c/include core_c/src/safety_fsm.c -o build/libaegis_core.dylib -lm

# Windows (MinGW)
mkdir -p build
gcc -std=c11 -O2 -Wall -Wextra -Werror -DAEGIS_CORE_BUILD_SHARED -Icore_c/include -shared core_c/src/safety_fsm.c -o build/aegis_core.dll -lm
```

Standalone C unit test executable:

```bash
gcc -std=c11 -O2 -Wall -Wextra -Werror -Icore_c/include tests/test_safety_fsm.c core_c/src/safety_fsm.c -o build/test_safety_fsm -lm
./build/test_safety_fsm
```

### 2. Python Environment and Tests

```bash
uv sync
uv run pytest
```

Run individual scenarios or all three together:

```bash
uv run python scenarios/scenario_hypoxia.py
uv run python scenarios/scenario_cfit_override.py
uv run python scenarios/scenario_engine_panic.py
uv run python scenarios/run_all.py
```

### 3. Pre-Push Security Check

```bash
python scripts/security_audit.py
```

## Disclaimer

AEGIS-AI is a research and simulation project for studying flight envelope protection and human-autonomy teaming. It is not certified avionics software (not DO-178C / ARP4754A qualified) and is intended strictly for simulation.
