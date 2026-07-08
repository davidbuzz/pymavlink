TSC      ?= tsc
XML_DIR  = ../../../message_definitions/v1.0
XML      = $(XML_DIR)/ardupilotmega.xml
PARSER   = mavlink-generated-parser.ts
COMPILED = mavlink-generated-parser.js
TYPES    = mavlink-generated-parser-types.json
TESTS    = conformance.test.mjs
C_POSIX  = ../C/test/posix
BINARIES = $(C_POSIX)/testmav1.0_ardupilotmega $(C_POSIX)/testmav1.0_common $(C_POSIX)/testmav2.0_ardupilotmega $(C_POSIX)/testmav2.0_common

.PHONY: all parser compile tests run clean binaries

all: compile tests run

# -- Generated TypeScript source --------------------------------------------

parser: $(PARSER)

$(PARSER): ../mavgen_TS_v2.py
	@test -f $(XML) || (echo "ERROR: $(XML) not found. Run: git submodule update --init" && exit 1)
	mavgen.py --lang=TS_v2 --wire-protocol=2.0 --no-validate \
	  --output=$(PARSER) $(XML)

# -- Compiled JS (needed for Node.js conformance tests) --------------------

compile: $(COMPILED)

$(COMPILED): $(PARSER)
    # if 'tsc' is not found, install it with 'npm install -g typescript' and find it in your node_modules/typescript/bin/tsc or `which tsc`
	$(TSC) --target ES2020 --module ES2020 --moduleResolution bundler \
	    --lib ES2020,DOM --noEmit false --outDir . --ignoreConfig $(PARSER)

# -- C reference binaries --------------------------------------------------

binaries:
	$(MAKE) -C $(C_POSIX) -f Makefile build TESTPROTOCOL=ardupilotmega
	$(MAKE) -C $(C_POSIX) -f Makefile build TESTPROTOCOL=common

# -- Conformance tests -----------------------------------------------------

tests: $(TESTS)

$(TESTS): $(COMPILED) $(TYPES) make_tests.py
	@for b in $(BINARIES); do \
	  test -x $$b || { echo "ERROR: $$b not found. Run: make binaries"; exit 1; }; \
	done
	python3 make_tests.py > $(TESTS)

run: $(TESTS)
	node --test $(TESTS)

# -- Housekeeping ----------------------------------------------------------

clean:
	rm -f $(PARSER) $(COMPILED) $(TYPES) $(TESTS)
