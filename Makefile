# vectord-starship Makefile
CXX ?= g++
CXXFLAGS = -O3 -march=native -std=c++20 -Wall -Wextra -Iinclude
SRC = src/flight_dynamics.cpp src/neural_optimizer.cpp src/tower_catch.cpp src/main.cpp
TARGET = vectord-starship

all: $(TARGET)

$(TARGET): $(SRC)
	$(CXX) $(CXXFLAGS) $(SRC) -o $(TARGET)

clean:
	rm -f $(TARGET)

.PHONY: all clean