TSC      ?= tsc
MAVGEN   ?= python3 -m pymavlink.tools.mavgen
XML_DIR  = ../../../message_definitions/v1.0
XML      = $(XML_DIR)/ardupilotmega.xml

PARSER   = mavlink-generated-parser.ts
COMPILED = mavlink-generated-parser.js
TYPES    = mavlink-generated-parser-types.json
CONFIG   = mavlink-generated-parser-config.json
TESTS    = conformance.test.mjs

C_POSIX      = ../C/test/posix
C_INCLUDE_V2 = ../C/include_v2.0
C_INCLUDE_V1 = ../C/include_v1.0
BINARIES = $(C_POSIX)/testmav1.0_ardupilotmega $(C_POSIX)/testmav1.0_common \
           $(C_POSIX)/testmav2.0_ardupilotmega $(C_POSIX)/testmav2.0_common

.PHONY: all parser compile tests run clean binaries c-headers

all: compile binaries tests run

parser: $(PARSER)

$(PARSER): ../mavgen_TS_v2.py
	@test -f $(XML) || (echo "ERROR: $(XML) not found. Run: git submodule update --init" && exit 1)
	$(MAVGEN) --lang=TS_v2 --wire-protocol=2.0 --no-validate \
	  --field-naming=both \
	  --output=$(PARSER) $(XML)

compile: $(COMPILED)

$(COMPILED): $(PARSER)
	$(TSC) --target ES2020 --module ES2020 --moduleResolution bundler \
	    --lib ES2020,DOM --noEmit false --outDir . --ignoreConfig $(PARSER)

tests: $(TESTS)

$(TESTS): $(COMPILED) $(TYPES) $(CONFIG) make_tests.py $(BINARIES)
	TYPES_JSON=$(TYPES) CONFIG_JSON=$(CONFIG) COMPILED_JS=$(COMPILED) \
	  python3 make_tests.py > $(TESTS)

run: $(TESTS)
	node --test $(TESTS)

# -- C dialect headers (needed before C reference binaries can be compiled) --

c-headers: $(C_INCLUDE_V2)/ardupilotmega/version.h $(C_INCLUDE_V1)/ardupilotmega/version.h

$(C_INCLUDE_V2)/ardupilotmega/version.h: $(XML)
	@test -f $(XML) || (echo "ERROR: $(XML) not found. Run: git submodule update --init" && exit 1)
	$(MAVGEN) --lang=C --wire-protocol=2.0 --no-validate --output=$(C_INCLUDE_V2) $(XML)

$(C_INCLUDE_V1)/ardupilotmega/version.h: $(XML)
	@test -f $(XML) || (echo "ERROR: $(XML) not found. Run: git submodule update --init" && exit 1)
	$(MAVGEN) --lang=C --wire-protocol=1.0 --no-validate --output=$(C_INCLUDE_V1) $(XML)

# -- C reference binaries --------------------------------------------------

binaries: c-headers
	$(MAKE) -C $(C_POSIX) -f Makefile testmav2.0_ardupilotmega testmav1.0_ardupilotmega
	$(MAKE) -C $(C_POSIX) -f Makefile testmav2.0_common testmav1.0_common

# -- Housekeeping ----------------------------------------------------------

clean:
	rm -f $(PARSER) $(COMPILED) $(TYPES) $(CONFIG) $(TESTS)
	find $(C_INCLUDE_V2) -mindepth 1 -maxdepth 1 -type d -exec rm -rf {} +
	find $(C_INCLUDE_V1) -mindepth 1 -maxdepth 1 -type d -exec rm -rf {} +
	$(MAKE) -C $(C_POSIX) clean
