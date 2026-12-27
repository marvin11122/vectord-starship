# vectord-starship Makefile
CXX ?= g++
NASM := nasm
CXXFLAGS = -O3 -march=native -std=c++20 -fPIC -fvisibility=hidden -Wl,-Bsymbolic -Wl,-z,now -Wl,-z,relro -Wall -Wextra -Iinclude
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
	$(CXX) $(CXXFLAGS) $(OBJ) -o $(TARGET)

clean:
	rm -rf build $(TARGET)

.PHONY: all clean