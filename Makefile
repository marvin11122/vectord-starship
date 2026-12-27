# vectord-starship Makefile
CXX ?= g++
NVCC ?= nvcc
NASM := nasm
CXXFLAGS = -O3 -march=native -std=c++20 -fPIC -fvisibility=hidden -Wl,-Bsymbolic -Wl,-z,now -Wl,-z,relro -Wall -Wextra -Iinclude
TEST_CXXFLAGS = -std=c++20 -O2 -ffp-contract=off -Wall -Wextra -Werror -Iinclude
ASMFLAGS = -f elf64
SRC_CPP = src/flight_dynamics.cpp src/neural_optimizer.cpp src/tower_catch.cpp src/main.cpp
SRC_ASM = src/vectord_starship_kernel.asm
OBJ = build/flight_dynamics.o build/neural_optimizer.o build/tower_catch.o build/main.o build/vectord_starship_kernel.o
TARGET = vectord-starship

all: $(TARGET)

build/%.o: src/%.cpp
	@mkdir -p build
	$(CXX) $(CXXFLAGS) -c $< -o $@

build/vectord_starship_kernel.o: src/vectord_starship_kernel.asm
	@mkdir -p build
	$(NASM) $(ASMFLAGS) $< -o $@

$(TARGET): $(OBJ)
	$(CXX) $(CXXFLAGS) $(OBJ) -o $@

build/test_supply: src/test_supply.cpp src/supply_chain_sched.cpp
	@mkdir -p build
	$(CXX) $(TEST_CXXFLAGS) src/test_supply.cpp -o $@

test-supply: build/test_supply
	./build/test_supply

build/test_kernel.o: src/vectord_starship_kernel.asm
	@mkdir -p build
	$(NASM) $(ASMFLAGS) $< -o $@

build/test_compat: src/test_compat.cpp src/flight_dynamics.cpp build/test_kernel.o
	$(CXX) $(TEST_CXXFLAGS) src/flight_dynamics.cpp src/test_compat.cpp build/test_kernel.o -o $@

test-compat: build/test_compat
	./build/test_compat

build/test_orbit_reference: src/test_orbit_reference.cpp src/flight_dynamics.cpp build/test_kernel.o
	$(CXX) $(TEST_CXXFLAGS) src/flight_dynamics.cpp src/test_orbit_reference.cpp build/test_kernel.o -o $@

test-orbit-reference: build/test_orbit_reference
	./build/test_orbit_reference

build/test_safe_kernel: src/test_safe_kernel.cpp src/flight_dynamics.cpp build/test_kernel.o
	$(CXX) $(TEST_CXXFLAGS) src/flight_dynamics.cpp src/test_safe_kernel.cpp build/test_kernel.o -o $@

test-safe-kernel: build/test_safe_kernel
	./build/test_safe_kernel

build/test_canary: src/test_canary.cpp src/flight_dynamics.cpp build/test_kernel.o
	$(CXX) $(TEST_CXXFLAGS) src/flight_dynamics.cpp src/test_canary.cpp build/test_kernel.o -o $@

test-canary: build/test_canary
	./build/test_canary

build/test_orbit_cases: src/test_orbit_cases.cpp src/flight_dynamics.cpp build/test_kernel.o
	$(CXX) $(TEST_CXXFLAGS) src/flight_dynamics.cpp src/test_orbit_cases.cpp build/test_kernel.o -o $@

test-orbit-cases: build/test_orbit_cases
	./build/test_orbit_cases

# CUDA is intentionally a separate target: generic GitHub-hosted runners do not
# provide a compatible NVIDIA GPU. Run this target on a CUDA sm_61-capable host.
build/test_debris: src/test_debris.cu src/debris_conjunction.cu
	@mkdir -p build
	$(NVCC) -std=c++14 -O2 -arch=sm_61 src/test_debris.cu src/debris_conjunction.cu -o $@

test-debris: build/test_debris
	./build/test_debris

# CPU/assembly suite; does not claim CUDA hardware validation.
test: test-supply test-compat test-orbit-reference test-safe-kernel test-canary test-orbit-cases

clean:
	rm -rf build $(TARGET)

.PHONY: all clean test test-supply test-compat test-orbit-reference test-safe-kernel test-canary test-orbit-cases test-debris
