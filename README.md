# I2C_Verification

UVM 1.2 verification environment for an AXI4-Lite I2C Master controller (`i2c_master_axil.v`), built with Vivado Simulator (`xsim`) by integrating an AXI4 VIP and an I2C VIP.

## Overview

- **DUT:** `rtl/source/i2c_master_axil.v` (`i2c_master.v`, `axis_fifo.v`)
- **CPU-side VIP:** `uvm/AXI_VIP` (`axi_pkg::master_agent` acting as AXI4/AXI4-Lite Master)
- **Bus-side VIP:** `uvm/I2C_VIP` (`i2c_agent_pkg::i2c_slave_agent` acting as open-drain I2C Slave)
- **Simulator:** Xilinx Vivado (`xvlog`, `xelab`, `xsim` with UVM 1.2)

## Directory Structure

```text
I2C_Verification/
├── README.md
├── docs/
│   ├── diagrams/
│   │   ├── i2c_master_axil_block_diagram.png
│   │   └── uvm_axi_i2c_architecture.png
│   ├── references/                  # Original reference documents from I2C_VIP
│   └── testplan/
│       └── i2c_master_axil_testplan.csv
├── rtl/
│   └── source/                      # Verilog RTL (i2c_master_axil, i2c_master, axis_fifo, etc.)
├── tb/
│   ├── Makefile
│   ├── tb_top.sv
│   ├── i2c_master_axil_wrapper.sv   # Reset polarity, AXI4<->AXI4-Lite ID/RLAST, I2C tri-state
│   ├── smoke_test_pkg.sv
│   └── soc_i2c_pkg.sv               # Env, virtual sequencer, scoreboard, coverage, tests
└── uvm/
    ├── AXI_VIP/
    └── I2C_VIP/
```

## Architecture

### DUT (`i2c_master_axil`)

The DUT exposes four 32-bit AXI4-Lite registers backed by three 32-entry `axis_fifo` instances (`CMD_FIFO`, `WRITE_FIFO`, `READ_FIFO`) and the `i2c_master` engine:

- `0x00` `Status`: `busy`, `bus_cont`, `bus_act`, `miss_ack` (W1C), and FIFO empty/full/overflow flags
- `0x04` `Command`: 7-bit `cmd_address` and control bits (`start`, `read`, `write`, `write_multiple`, `stop`)
- `0x08` `Data`: 8-bit TX/RX data, `data_valid`, `data_last`
- `0x0C` `Prescale`: 16-bit SCL clock divider

![DUT Block Diagram](docs/diagrams/i2c_master_axil_block_diagram.png)

### UVM Testbench

- `i2c_master_axil_wrapper.sv` adapts the AXI4 VIP (`axi_if`) and open-drain I2C VIP (`i2c_intf`) to the DUT ports.
- `soc_i2c_env` instantiates `axi_pkg::master_agent` and `i2c_agent_pkg::i2c_slave_agent`, connected via `soc_virtual_sequencer`.
- `i2c_axi_scoreboard` checks AXI-to-I2C write bytes, I2C-to-AXI read bytes, and address-NACK abort behavior.
- `i2c_coverage` samples transaction direction, 7-bit address, STOP vs. Repeated START, and ACK/NACK.

![UVM Testbench Architecture](docs/diagrams/uvm_axi_i2c_architecture.png)

## Testplan & Regression Status

All 10 testcases in `docs/testplan/i2c_master_axil_testplan.csv` pass with 0 warnings and 0 errors in `xsim`:

| No. | Testcase | Priority | Description | Status |
| --- | --- | --- | --- | --- |
| 1 | `phase2_smoke_test` | HIGH | Reset deassertion and initial bus idle check | PASS |
| 2 | `i2c_reg_rw_test` | HIGH | Reset values, `Prescale` R/W, `Status` RO protection | PASS |
| 3 | `i2c_write_read_test` | HIGH | 2-byte Write (`0xA5`, `0x3C`) and 2-byte Read (`0x5A`, `0xC3`) | PASS |
| 4 | `i2c_single_write_test` | HIGH | 1-byte Write (`cmd_write`) with START and STOP | PASS |
| 5 | `i2c_single_read_test` | HIGH | 1-byte Read with Master NACK and STOP | PASS |
| 6 | `i2c_rstart_test` | HIGH | Write followed by Repeated START and Read | PASS |
| 7 | `i2c_nack_test` | HIGH | Slave NACK on address, `Status.miss_ack` and W1C clear | PASS |
| 8 | `i2c_fifo_stress_test` | HIGH | `WRITE_FIFO` and `CMD_FIFO` full/overflow and W1C clear | PASS |
| 9 | `i2c_prescale_test` | LOW | SCL period scaling with `Prescale=1` vs. `Prescale=25` | PASS |
| 10 | `i2c_addr_sweep_test` | LOW | 7-bit address sweep (`0x24`, `0x50`, `0x7E`) | PASS |

## How to Run

Requires Vivado (`xvlog`, `xelab`, `xsim`) in `PATH`.

```bash
cd tb

# Run default test (i2c_write_read_test)
make run

# Run a specific test
make run TEST=i2c_rstart_test

# Run full 10-test regression
make regress

# Clean generated simulation files
make clean
```
