TSC      ?= tsc
MAVGEN   ?= python3 -m pymavlink.tools.mavgen
XML_DIR  = ../../../message_definitions/v1.0
XML      = $(XML_DIR)/ardupilotmega.xml

# snake_case variant (default, backwards-compatible)
PARSER_SNAKE   = mavlink-generated-parser.snake_case.ts
COMPILED_SNAKE = mavlink-generated-parser.snake_case.js
TYPES_SNAKE    = mavlink-generated-parser.snake_case-types.json
CONFIG_SNAKE   = mavlink-generated-parser.snake_case-config.json
TESTS_SNAKE    = conformance.snake_case.test.mjs

# camelCase variant
PARSER_CAMEL   = mavlink-generated-parser.camelCase.ts
COMPILED_CAMEL = mavlink-generated-parser.camelCase.js
TYPES_CAMEL    = mavlink-generated-parser.camelCase-types.json
CONFIG_CAMEL   = mavlink-generated-parser.camelCase-config.json
TESTS_CAMEL    = conformance.camelCase.test.mjs

# Convenience aliases for the default (snake_case) variant — keeps old
# targets working if anything references the unprefixed names.
PARSER   = $(PARSER_SNAKE)
COMPILED = $(COMPILED_SNAKE)
TYPES    = $(TYPES_SNAKE)
TESTS    = $(TESTS_SNAKE)

C_POSIX  = ../C/test/posix
BINARIES = $(C_POSIX)/testmav1.0_ardupilotmega $(C_POSIX)/testmav1.0_common $(C_POSIX)/testmav2.0_ardupilotmega $(C_POSIX)/testmav2.0_common

.PHONY: all parser compile tests run clean binaries \
        parser-snake compile-snake tests-snake run-snake \
        parser-camel compile-camel tests-camel run-camel

all: compile-snake compile-camel tests-snake tests-camel run-snake run-camel

# -- snake_case variant -----------------------------------------------------

parser-snake: $(PARSER_SNAKE)
parser: parser-snake

$(PARSER_SNAKE): ../mavgen_TS_v2.py
	@test -f $(XML) || (echo "ERROR: $(XML) not found. Run: git submodule update --init" && exit 1)
	$(MAVGEN) --lang=TS_v2 --wire-protocol=2.0 --no-validate \
	  --field-naming=snake --discriminator=_msgName \
	  --output=$(PARSER_SNAKE) $(XML)

compile-snake: $(COMPILED_SNAKE)
compile: compile-snake

$(COMPILED_SNAKE): $(PARSER_SNAKE)
	$(TSC) --target ES2020 --module ES2020 --moduleResolution bundler \
	    --lib ES2020,DOM --noEmit false --outDir . --ignoreConfig $(PARSER_SNAKE)

tests-snake: $(TESTS_SNAKE)
tests: tests-snake

$(TESTS_SNAKE): $(COMPILED_SNAKE) $(TYPES_SNAKE) $(CONFIG_SNAKE) make_tests.py
	@for b in $(BINARIES); do \
	  test -x $$b || { echo "ERROR: $$b not found. Run: make binaries"; exit 1; }; \
	done
	TYPES_JSON=$(TYPES_SNAKE) CONFIG_JSON=$(CONFIG_SNAKE) COMPILED_JS=$(COMPILED_SNAKE) \
	  python3 make_tests.py > $(TESTS_SNAKE)

run-snake: $(TESTS_SNAKE)
run: run-snake
	node --test $(TESTS_SNAKE)

# -- camelCase variant ------------------------------------------------------

parser-camel: $(PARSER_CAMEL)

$(PARSER_CAMEL): ../mavgen_TS_v2.py
	@test -f $(XML) || (echo "ERROR: $(XML) not found. Run: git submodule update --init" && exit 1)
	$(MAVGEN) --lang=TS_v2 --wire-protocol=2.0 --no-validate \
	  --field-naming=camel --discriminator=_type \
	  --output=$(PARSER_CAMEL) $(XML)

compile-camel: $(COMPILED_CAMEL)

$(COMPILED_CAMEL): $(PARSER_CAMEL)
	$(TSC) --target ES2020 --module ES2020 --moduleResolution bundler \
	    --lib ES2020,DOM --noEmit false --outDir . --ignoreConfig $(PARSER_CAMEL)

tests-camel: $(TESTS_CAMEL)

$(TESTS_CAMEL): $(COMPILED_CAMEL) $(TYPES_CAMEL) $(CONFIG_CAMEL) make_tests.py
	@for b in $(BINARIES); do \
	  test -x $$b || { echo "ERROR: $$b not found. Run: make binaries"; exit 1; }; \
	done
	TYPES_JSON=$(TYPES_CAMEL) CONFIG_JSON=$(CONFIG_CAMEL) COMPILED_JS=$(COMPILED_CAMEL) \
	  python3 make_tests.py > $(TESTS_CAMEL)

run-camel: $(TESTS_CAMEL)
	node --test $(TESTS_CAMEL)

# -- C reference binaries --------------------------------------------------

binaries:
	$(MAKE) -C $(C_POSIX) -f Makefile build TESTPROTOCOL=ardupilotmega
	$(MAKE) -C $(C_POSIX) -f Makefile build TESTPROTOCOL=common

# -- Housekeeping ----------------------------------------------------------

clean:
	rm -f $(PARSER_SNAKE) $(COMPILED_SNAKE) $(TYPES_SNAKE) $(CONFIG_SNAKE) $(TESTS_SNAKE)
	rm -f $(PARSER_CAMEL) $(COMPILED_CAMEL) $(TYPES_CAMEL) $(CONFIG_CAMEL) $(TESTS_CAMEL)
