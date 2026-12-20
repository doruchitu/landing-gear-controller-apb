# Aircraft Landing Gear Controller (Verilog / AMBA APB)

A modular RTL design and verification project implementing an aircraft **Landing Gear Controller** in Verilog HDL, featuring an **AMBA APB** register interface, a safety-interlocked Finite State Machine (FSM), and a configurable warning subsystem.

Simulated and verified using **ModelSim / QuestaSim**.

---

## Features

* **Safety-Interlocked FSM:** Controls landing gear extension, retraction, doors, hydraulic valves, and indicator lights based on pilot lever commands, wheel lock sensors, and flight conditions (`on_ground_i`, `flight_data_valid_i`).
* **AMBA APB Slave Interface:** Supports read/write access to control, status, and threshold registers (`CTL`, `STATUS`, `ALT_THR`, `SPD_THR`) with proper protocol handling (`psel_i`, `penable_i`, `pwrite_i`, `pready_o`, `pslverr_o`).
* **Configurable Warning Logic:** Triggers `gear_warning_o` when flight parameters (altitude/speed) violate programmed thresholds while the landing gear is not down-and-locked.
* **Fault Detection & Recovery:** Handles abnormal conditions (e.g., invalid flight data, movement timeouts, disabling mid-transition) by transitioning to `ST_ERROR`, asserting `fault_o`, and supporting safe recovery via the `CLEAR_FAULT` control bit.

---

## Repository Structure

| File | Description |
| :--- | :--- |
| `landing_gear_top.v` | Top-level wrapper interconnecting the APB slave, FSM, and warning system. |
| `landing_gear_params.vh` | Shared parameter definitions (states, addresses, thresholds, widths). |
| `apb_slave.v` | AMBA APB slave interface and register bank (`CTL`, `STATUS`, `ALT_THR`, `SPD_THR`). |
| `landing_gear_fsm.v` | Finite State Machine managing `ST_WITHDRAWN`, `ST_RETREATING`, `ST_EXPANDING`, `ST_EXTENDED`, and `ST_ERROR`. |
| `warning_system.v` | Altitude/speed threshold warning generator driving `gear_warning_o`. |
| `tb_landing_gear.v` | Testbench covering normal operation, APB transactions, mid-transition interrupts, and fault injection. |
| `docs/documentatie_proiect.pdf` | Full technical documentation *(in Romanian)*. |

---

## Verification & Simulation

The testbench (`tb_landing_gear.v`) verifies:
1. Reset behavior and initial safe states.
2. APB register read/write transactions (including invalid/unmapped addresses returning `16'h0000`).
3. Full extend and retract cycles under valid flight conditions.
4. Mid-transition lever reversal (`ST_RETREATING` → `ST_EXPANDING`).
5. Warning generation (`gear_warning_o`) under configurable altitude/speed thresholds.
6. Fault scenarios (invalid `flight_data_valid_i`, mid-transition `ENABLE = 0`, stuck wheel sensors) and `CLEAR_FAULT` recovery.

### Simulation Waveforms

**Normal Extend/Retract Cycle**
![FSM Extend Retract](docs/fsm_extend_retract.png)

**APB Register Write & Fault Recovery**
![APB and Fault](docs/apb_transaction.png)

### How to Run (ModelSim / QuestaSim)
1. Create a new project or open an existing one in ModelSim/QuestaSim.
2. Add all `.v` and `.vh` files from the repository.
3. Compile all files (`Compile -> Compile All`).
4. Start simulation on `work.tb_landing_gear`.
5. Run the simulation:
   ```tcl
   run -all

Documentation
Full technical documentation (architecture, block diagram, register map, FSM diagram, and annotated simulation analysis) is available here:

docs/documentatie_proiect.pdf (in Romanian)

Tools & Technologies
HDL: Verilog-2001

Bus Protocol: AMBA APB

Simulation: ModelSim / QuestaSim
