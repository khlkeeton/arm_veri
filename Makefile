# Makefile wrapper around the regression scripts.
#
#   make test    - run the full regression suite
#   make sw      - rebuild software test images
#   make clean   - remove build artifacts
#
# TEST_FILTER=<pattern> can be passed to run only matching tests.

.PHONY: all test sw clean

all: test

test:
	./scripts/run_tests.sh

sw:
	./scripts/build_sw.sh

clean:
	rm -rf build sw/build