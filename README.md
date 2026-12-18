# UVM verification of a 2×2 AXI4 crossbar

EE 8350 (Advanced Verification Methodologies for VLSI Systems), University of Minnesota, Fall 2026 — final project of Sharad Nag.

The design under test is `axi_crossbar` from Alex Forencich's open-source
[verilog-axi](https://github.com/alexforencich/verilog-axi) library (commit 516bd5d, MIT license), configured as
2 managers × 2 subordinates, 32-bit data, 4-bit manager IDs (5-bit subordinate IDs), and two 64 KB regions:

| Subordinate | Address range |
|---|---|
| 0 | `0x0000_0000` – `0x0000_FFFF` |
| 1 | `0x0002_0000` – `0x0002_FFFF` |
| — | every other address is unmapped and answered by the crossbar with DECERR |

The testbench is written in SystemVerilog/UVM 1.2 and runs on Synopsys VCS (tested with S-2021.09-SP2-7).

## Directory structure

```
axi_xbar_project/
├── README.md               this file
├── run.csh                 compile / run / regression / coverage script (see "How to run")
├── dut_files.f             RTL file list (original DUT)
├── dut_files_fixed.f       RTL file list (DUT with the two bug fixes)
├── tb_files.f              testbench file list, in compile order
├── rtl/                    the 8 DUT files from verilog-axi; code unchanged, explanatory comments added
├── rtl_fixed/              copy of rtl/ with the fixes for Findings 1 and 2 (search for "FIX")
├── tb/
│   ├── top.sv              top module: clock, reset, DUT, 4 interfaces, assertion binding, run_test()
│   ├── axi_tb_pkg.sv       package that includes every class in dependency order
│   ├── if/axi_if.sv        AXI interface (one per port) with an input-only clocking block
│   ├── seq/                transaction (axi_seq_item, constraints) and sequences
│   ├── agent/              agent, configuration, manager driver, subordinate responder, monitor
│   ├── env/                environment, scoreboard, functional coverage collector
│   ├── sva/                protocol assertions (bound into every interface / per subordinate port)
│   └── test/               base test and the tests listed below
├── findings/
│   ├── tb_decerr_deadlock.v   stand-alone plain-Verilog reproduction of Finding 1 (Icarus or VCS)
│   └── tb_reg_type_param.v    shows that the top-level M_*_REG_TYPE parameters are not passed down (Finding 3)
├── results/
│   ├── original/           regression results on the original RTL (summary, URG text reports)
│   ├── fixed/              regression results on the fixed RTL
│   └── first_run/          an earlier regression, incl. routing-test-only coverage
└── report/fig/             figures used in the report (testbench diagram, annotated waveforms)
```

## Testbench in one paragraph

One configurable agent class is used four times: two **manager** agents (sequencer, driver, monitor) and two
reactive **subordinate** agents (responder with a byte-addressed memory, monitor). Every monitor publishes one item
per finished burst. The **scoreboard** is a pass-through checker: for every transaction seen at a manager it
predicts the subordinate from the address, finds the copy seen at that subordinate (key = subordinate / direction /
`{manager, ID}`) and compares every field; unmapped addresses must return DECERR and reach no subordinate. A
**coverage collector** with five covergroups samples the manager-side transactions, and **SystemVerilog
assertions** (A1–A11) are bound into every port. The base test adds a watchdog, so a hang ends as `UVM_FATAL TIMEOUT`
instead of looking like a pass.

## Tests

| Test | Type | What it does |
|---|---|---|
| `axi_smoke_test` | directed/random | write + read-back on all 4 manager→subordinate paths |
| `axi_routing_test` | constrained random | both managers in parallel, 100 random transactions each |
| `axi_cov_test` | constrained random | coverage closure: length bias, W-before/after-AW, 10% SLVERR, READY delays; `+STALL` = READY only after VALID |
| `axi_boundary_test` | directed | first/last word of every region and unmapped range (F1.3); `+SWAP` exchanges the managers |
| `axi_decerr_test` | directed | DECERR write and read, then a normal write (hangs on the original RTL: Finding 1) |
| `axi_concurrency_test` | directed | nonblocking check: transfer times alone vs. in parallel on independent paths |
| `axi_unmapped_test` | constrained random | random traffic **with** unmapped addresses (fails on the original RTL, passes on the fixed RTL) |

## How to run

`UVM_HOME` must point to the UVM 1.2 source directory.

```csh
./run.csh compile                       # compile DUT + testbench into ./simv
./run.csh run axi_smoke_test 5985497    # one test, one seed (log: sim_<test>_<seed>.log)
./run.csh gui axi_smoke_test 5985497    # same, with DVE
./run.csh regress axi_routing_test 20   # 20 seeds, one PASS/FAIL line each
./run.csh cov                           # merge all runs since the last compile, print coverage + assertions

./run.csh all                           # full regression on the ORIGINAL RTL -> results/original
setenv FIXED 1 ; ./run.csh all_fixed    # regression on the FIXED RTL      -> results/fixed

setenv PLUSARGS "+SWAP +dump"           # extra plusargs for run / regress (+dump writes vcdplus.vpd)
```

Compiling again starts a new coverage database, so run `cov` before the next `compile`.

## Design errors found

1. **Decode-error lock-up (confirmed).** In `axi_crossbar_addr`, a request that fails address decode is not counted
   when it is admitted, but its completion is. The open-transaction counter goes 0 → 31 ≥ S_ACCEPT, and that manager
   port never accepts another request in that direction. Fixed in `rtl_fixed/` (FIX 1).
2. **DECERR write response before WLAST (confirmed).** The decode-error responder raises BVALID before the
   discarded write data has been received, which violates AXI A3.3.1. Caught by assertion A10. Fixed in
   `rtl_fixed/` (FIX 2).
3. **Register-slice parameters ignored (confirmed).** The top-level `M_*_REG_TYPE` parameters are not passed to
   `axi_crossbar_wr` / `axi_crossbar_rd`, which keep their own defaults, so a user setting is silently ignored
   (`findings/tb_reg_type_param.v`). No effect with the default values used in this project.

## Results (see results/)

| Regression | Runs | Transactions checked | Outcome |
|---|---|---|---|
| original RTL (`./run.csh all`) | 56 | 10,118 | 54 pass; `axi_decerr_test` and `axi_unmapped_test` fail as expected (Findings 1, 2) |
| fixed RTL (`./run.csh all_fixed`) | 34 | 6,089 | 34 pass, 0 assertion failures |

Functional coverage: 100% of the 80 bins of the five covergroups. DUT code coverage (original regression):
line 86.1%, condition 68.5%, toggle 85.9%, branch 81.3%. `results/first_run/` holds an earlier run, including the
routing-test-only coverage used as the "before closure" reference.

## Limitations / future work

* The manager driver issues one transaction at a time, so ID ordering, admission limits (S_THREADS, S_ACCEPT,
  M_ISSUE) and arbitration fairness are not yet verified; an outstanding-transaction driver is the next step.
* The environment is written for the 2 × 2 configuration (arrays of 2, the address map, the 5-bit ID); a
  parameterized version for other sizes is planned on a separate branch.

## Notes

The `rtl/` and `rtl_fixed/` directories contain code from verilog-axi (copyright Alex Forencich, MIT license, see
`rtl/LICENSE_verilog-axi.txt`), with comments added and, in `rtl_fixed/`, the two fixes. AI assistance (Claude,
Anthropic) was used in this project; its use is described in the AI disclosure section of the project report.
