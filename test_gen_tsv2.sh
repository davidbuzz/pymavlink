#!/bin/bash

# TS_v2 mavgen plugin test script
#
# Stages:
#   1. Install TypeScript globally (provides the tsc command).
#   2. Generate C headers and compile C reference binaries.
#   3. Enter generator/TS_v2/ and run 'make' which:
#        a. Generates mavlink-generated-parser.ts via mavgen_TS_v2.py
#        b. Compiles it to mavlink-generated-parser.js via tsc
#        c. Generates conformance.test.mjs from the C reference binaries
#        d. Runs: node --test conformance.test.mjs

set -e

RED='\033[1;31m'
GRN='\033[0;32m'
NC='\033[0m'

# Resolve the directory containing this script so it can be invoked from anywhere.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TS_V2_DIR="$SCRIPT_DIR/generator/TS_v2"

test -z "$MDEF" && MDEF="../message_definitions"

# ---------------------------------------------------------------------------
# 1. Install TypeScript
# ---------------------------------------------------------------------------
printf "${RED}Installing TypeScript (npm install -g typescript)...${NC}\n\n"
npm install -g typescript

# ---------------------------------------------------------------------------
# 2. Generate C headers and compile reference binaries
# ---------------------------------------------------------------------------
printf "${RED}Generating C bindings for conformance tests...${NC}\n\n"
cd "$SCRIPT_DIR"
./tools/mavgen.py --lang C $MDEF/v1.0/ardupilotmega.xml -o generator/C/include_v1.0 --wire-protocol=1.0 > /dev/null
./tools/mavgen.py --lang C $MDEF/v1.0/ardupilotmega.xml -o generator/C/include_v2.0 --wire-protocol=2.0 > /dev/null

printf "${RED}Compiling C reference binaries...${NC}\n\n"
pushd generator/C/test/posix > /dev/null
make clean testmav1.0_ardupilotmega testmav2.0_ardupilotmega testmav1.0_common testmav2.0_common > /dev/null
popd > /dev/null

# ---------------------------------------------------------------------------
# 3. Run make in TS_v2/
# ---------------------------------------------------------------------------
printf "${RED}Running make in generator/TS_v2/ ...${NC}\n\n"
cd "$TS_V2_DIR"
make clean
make

printf "${GRN}test_gen_tsv2.sh: all done.${NC}\n"
