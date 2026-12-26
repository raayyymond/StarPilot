# Standalone build of the native tracker core (plain g++, no SCons, no openpilot):
#   make            -> build/libpodtrack.so and build/podtrack_bench
#   make test-api   -> same with the leaf test ABI (PODTRACK_TEST_API) compiled in (default for host builds)
#   make asan       -> build/asan/ with -fsanitize=address,undefined
# Numerics: no -ffast-math, floating-point contraction off (explicit std::fma is used where numpy's BLAS fuses).
CXX      ?= g++
BUILD    ?= build
OPT      ?= -O2
CXXFLAGS ?= -std=c++17 $(OPT) -ffp-contract=off -fno-fast-math -fPIC -fvisibility=hidden -Wall -Wextra -Wshadow
DEFS     ?= -DPODTRACK_TEST_API
SRCS     := $(wildcard src/*.cpp)
OBJS     := $(patsubst src/%.cpp,$(BUILD)/%.o,$(SRCS))
HDRS     := $(wildcard src/*.hpp) podtrack.h podtrack_comp.h podtrack_near.h podtrack_world.h src/world_config.def src/world_rules.def

all: $(BUILD)/libpodtrack.so $(BUILD)/podtrack_bench

$(BUILD)/%.o: src/%.cpp $(HDRS)
	@mkdir -p $(BUILD)
	$(CXX) $(CXXFLAGS) $(DEFS) -c $< -o $@

$(BUILD)/libpodtrack.so: $(OBJS)
	$(CXX) $(CXXFLAGS) -shared -o $@ $^

$(BUILD)/podtrack_bench: tools/bench.cpp $(OBJS) $(HDRS)
	$(CXX) $(CXXFLAGS) $(DEFS) -Isrc -o $@ tools/bench.cpp $(OBJS)

# cost of pw_frame / pw_publish on a made-up stream (not part of `all`)
bench-world: $(BUILD)/bench_world

$(BUILD)/bench_world: tools/bench_world.cpp $(OBJS) $(HDRS)
	$(CXX) $(CXXFLAGS) $(DEFS) -I. -Isrc -o $@ tools/bench_world.cpp $(OBJS)

asan:
	$(MAKE) BUILD=build/asan OPT="-O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined" all

prof:
	$(MAKE) BUILD=build/prof OPT="-O2 -pg" all

device-note:
	@echo "device (aarch64) builds go through SCons: see SConscript (arch comma_arm64)"

clean:
	rm -rf build

.PHONY: all bench-world asan prof clean device-note
