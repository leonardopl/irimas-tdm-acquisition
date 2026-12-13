SHELL := /bin/bash
CXX ?= g++
PKG_CONFIG ?= pkg-config
FLAGS := -std=c++11 -pedantic -Wall -Wextra -Werror -Iinclude
HEADERS := acquisition_protocol frame_jxl frame_timing fsm_settle irimas_core_version \
           irimas_optics offaxis_optics reconstruction_options scan scientific_numerics
MANIFEST := $(addprefix include/,$(addsuffix .h,$(HEADERS)))

.PHONY: test check-cxx11
test: check-cxx11
	@set -eu; tmp=$$(mktemp -d); trap 'rm -rf "$$tmp"' EXIT; \
	$(CXX) $(FLAGS) tests/test_core.cpp src/scan.cpp -o "$$tmp/test_core"; \
	"$$tmp/test_core"

check-cxx11:
	@set -euo pipefail; \
	[[ "$(sort $(wildcard include/*.h))" == "$(sort $(MANIFEST))" ]] || \
	    { echo 'Unexpected core header manifest' >&2; exit 1; }; \
	for h in $(filter-out frame_jxl,$(HEADERS)); do \
	    printf '#include "%s.h"\n' "$$h" | $(CXX) $(FLAGS) -x c++ -fsyntax-only -; \
	done; \
	$(CXX) $(FLAGS) -fsyntax-only src/scan.cpp tests/test_core.cpp; \
	if $(PKG_CONFIG) --exists libjxl; then \
	    flags=$$($(PKG_CONFIG) --cflags libjxl); \
	    printf '#include "frame_jxl.h"\n' | $(CXX) $(FLAGS) $$flags -x c++ -fsyntax-only -; \
	elif [[ "$(CORE_JXL_REQUIRED)" == 1 ]]; then \
	    echo 'libjxl required for frame_jxl.h' >&2; exit 1; \
	else echo 'SKIP: frame_jxl.h only (libjxl unavailable)'; fi
