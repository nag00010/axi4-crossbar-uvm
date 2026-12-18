#!/bin/csh -f
#
# run.csh - compile and run the AXI crossbar UVM testbench with VCS.
#
# Usage (from the axi_xbar_project folder):
#   ./run.csh compile                  compile the DUT + testbench into ./simv
#   ./run.csh run  <test> [seed]       run one test in batch mode
#   ./run.csh gui  <test> [seed]       run one test with the DVE waveform GUI
#   ./run.csh regress <test> <n> [base]  run n seeds: base, base+1, ... (default base 5985497)
#   ./run.csh all                      clean, compile and run the full regression, then cov
#   ./run.csh all_fixed                the regression on the FIXED RTL (needs: setenv FIXED 1)
#   ./run.csh cov                      merge the coverage of all runs since the last compile
#                                      (functional + code) into urgReport/ and print the summary
#   ./run.csh clean                    delete everything the tools generated
#
# Extra plusargs for run / gui / regress go in the PLUSARGS environment variable, e.g.
#   setenv PLUSARGS "+SWAP +dump" ; ./run.csh run axi_boundary_test 7 ; unsetenv PLUSARGS
# NOTE: compiling again starts a fresh coverage database, so compile once, run everything, then cov.
#
# Examples:
#   ./run.csh compile
#   ./run.csh run axi_smoke_test 5985497
#
# If no seed is given, VCS picks one automatically and prints it in the log,
# so a failing random run can always be repeated with the same seed.

# ---------------- settings ----------------
# Files are listed in two file lists so this script never has to change:
#   dut_files.f - the 8 RTL files of the crossbar
#   tb_files.f  - the testbench files, in compile order 
set DUT_LIST = dut_files.f
# setenv FIXED 1  ->  compile the FIXED copy of the RTL (rtl_fixed/: Findings 1 and 2 corrected)
if ($?FIXED) then
    set DUT_LIST = dut_files_fixed.f
endif
set TB_LIST  = tb_files.f

# Code coverage collected by VCS (line, condition, FSM, toggle, branch) and assertion coverage
# (how often each assertion was attempted / succeeded / failed).
# Functional coverage (covergroups) is always collected; it needs no option.
set COV = "line+cond+fsm+tgl+branch+assert"

if (! $?UVM_HOME) then
    echo "ERROR: UVM_HOME is not set (it should point to the uvm-1.2 folder)."
    exit 1
endif

set extra = ""
# (block form on purpose: in a one-line csh 'if', $PLUSARGS would be expanded - and fail -
#  even when the variable does not exist)
if ($?PLUSARGS) then
    set extra = "$PLUSARGS"
endif

set mode = "$1"
if ("$mode" == "") set mode = compile

switch ("$mode")

case compile:
    # -sverilog              : SystemVerilog (classes, interfaces, UVM)
    # -timescale=1ns/1ps     : for files without a `timescale (the RTL already uses 1ns/1ps)
    # +incdir / uvm.sv / dpi : compile the UVM library together with the testbench
    # +incdir+tb             : where `include finds the testbench class files
    # -f <list>              : read file names from a file list
    # -debug_access+all      : allow waveforms and DVE debugging
    # -cm                    : enable code coverage
    # -l compile.log         : keep a copy of all compiler messages
    vcs -full64 -sverilog -timescale=1ns/1ps \
        +incdir+$UVM_HOME/src $UVM_HOME/src/uvm.sv $UVM_HOME/src/dpi/uvm_dpi.cc -CFLAGS -DVCS \
        +incdir+tb -f $DUT_LIST -f $TB_LIST \
        -debug_access+all -cm $COV \
        -l compile.log
    breaksw

case run:
case gui:
    if (! -x simv) then
        echo "ERROR: ./simv not found - run './run.csh compile' first."
        exit 1
    endif
    set test = "$2"
    if ("$test" == "") then
        echo "ERROR: give a test name, e.g. ./run.csh run axi_smoke_test"
        exit 1
    endif
    set seed = "$3"
    if ("$seed" == "") then
        set seedopt = "+ntb_random_seed_automatic"
        set logname = "sim_${test}.log"
    else
        set seedopt = "+ntb_random_seed=$seed"
        set logname = "sim_${test}_${seed}.log"
    endif
    set guiopt = ""
    if ("$mode" == "gui") set guiopt = "-gui"
    # +UVM_TESTNAME   : which test class to build (UVM factory looks it up by name)
    # +UVM_NO_RELNOTES: hide the long UVM release-notes banner
    # -cm_name        : keep each test's coverage separately, so runs can be merged later
    ./simv +UVM_TESTNAME=$test $seedopt +UVM_NO_RELNOTES $extra \
        -cm $COV -cm_name ${test}_${seed} $guiopt \
        -l $logname
    breaksw

case regress:
    # Run one test with n consecutive seeds, quietly; print one result line per seed.
    if (! -x simv) then
        echo "ERROR: ./simv not found - run './run.csh compile' first."
        exit 1
    endif
    set test = "$2"
    set n    = "$3"
    set base = "$4"
    if ("$test" == "" || "$n" == "") then
        echo "ERROR: usage ./run.csh regress <test> <n> [base_seed]"
        exit 1
    endif
    if ("$base" == "") set base = 5985497
    @ i = 0
    while ($i < $n)
        @ seed = $base + $i
        set logname = "sim_${test}_${seed}.log"
        ./simv +UVM_TESTNAME=$test +ntb_random_seed=$seed +UVM_NO_RELNOTES $extra \
            -cm $COV -cm_name ${test}_${seed} -l $logname >& /dev/null
        set res = `grep -h -o "TEST PASSED\|TEST FAILED: [0-9]* error(s)\|UVM_FATAL.*TIMEOUT" $logname | head -1`
        set nchk = `grep -A8 "checked transactions" $logname | awk '/manager/ {s += $(NF-1) + $NF} END {print s+0}'`
        echo "$test  seed $seed  : $res  ($nchk transactions checked)"
        @ i++
    end
    breaksw

case all:
    # The complete regression on the original RTL (about 55 simulations).
    ./run.csh clean
    ./run.csh compile > /dev/null
    ./run.csh regress axi_smoke_test    1
    ./run.csh regress axi_routing_test 20
    ./run.csh regress axi_cov_test     20
    setenv PLUSARGS +STALL
    ./run.csh regress axi_cov_test     10 2000
    unsetenv PLUSARGS
    ./run.csh regress axi_boundary_test 1
    setenv PLUSARGS +SWAP
    ./run.csh regress axi_boundary_test 1 1000
    unsetenv PLUSARGS
    ./run.csh regress axi_decerr_test   1
    ./run.csh regress axi_concurrency_test 1
    ./run.csh regress axi_unmapped_test 1      # expected to FAIL on the original RTL (Findings 1, 2)
    ./run.csh cov results/original
    breaksw

case all_fixed:
    # Regression on the FIXED RTL: the same tests, plus random traffic WITH unmapped addresses.
    # (run with:  setenv FIXED 1 ; ./run.csh all_fixed)
    if (! $?FIXED) then
        echo "ERROR: setenv FIXED 1 first"
        exit 1
    endif
    ./run.csh clean
    ./run.csh compile > /dev/null
    ./run.csh regress axi_smoke_test        1
    ./run.csh regress axi_routing_test     10
    ./run.csh regress axi_cov_test         10
    ./run.csh regress axi_boundary_test     1
    ./run.csh regress axi_decerr_test       1
    ./run.csh regress axi_unmapped_test    10
    ./run.csh regress axi_concurrency_test  1
    ./run.csh cov results/fixed
    breaksw

case cov:
    # Merge every test run since the last compile (each run has its own -cm_name) and report.
    urg -dir simv.vdb -format both -report urgReport > urg.log
    echo "==== code + functional coverage summary (urgReport/dashboard.txt) ===="
    sed -n '/Total Coverage Summary/,/^$/p' urgReport/dashboard.txt
    echo "==== functional coverage per covergroup (urgReport/groups.txt) ===="
    grep -E "^ *[0-9.]+ +.*cg_" urgReport/groups.txt | head -20
    echo "==== assertions (urgReport/asserts.txt) ===="
    sed -n '1,60p' urgReport/asserts.txt
    echo "Full reports: urgReport/groups.txt + grp*.txt (bins), asserts.txt, dashboard.html (browser)"
    # optional 2nd argument: also copy the text reports into that folder (e.g. results/original)
    if ("$2" != "") then
        mkdir -p $2
        cp urgReport/dashboard.txt urgReport/groups.txt urgReport/grpinfo.txt urgReport/asserts.txt urgReport/hierarchy.txt $2/
        echo "text reports copied to $2/"
    endif
    breaksw

case clean:
    rm -rf csrc simv simv.daidir simv.vdb ucli.key vc_hdrs.h DVEfiles inter.vpd \
           compile.log sim_*.log urgReport urg.log *.vpd
    breaksw

default:
    echo "Unknown mode '$mode'. Use: compile | run <test> [seed] | gui <test> [seed] | regress <test> <n> [base] | all | all_fixed | cov | clean"
    exit 1
endsw
