CXX ?= g++
FLAGS = -std=c++17 -O2 -Wall -Wextra -Isrc
SDK = argos3_simulator
.PHONY: all smoke run test headless
all: build/libgroup2.so
build/libgroup2.so: src/experiment.cpp src/scene.hpp src/bridge.hpp
	@pkg-config --exists $(SDK) || { echo 'Missing ARGoS 3 SDK. Check pkg-config --modversion argos3_simulator'; exit 1; }
	mkdir -p build
	$(CXX) $(FLAGS) -fPIC -shared $< -o $@ $$(pkg-config --cflags --libs $(SDK)) -L$$(pkg-config --variable=libdir $(SDK))/argos3 -L$$(pkg-config --variable=prefix $(SDK))/lib/argos3 -largos3plugin_simulator_genericrobot -largos3core_simulator
build/drive_test: tests/drive_test.cpp src/scene.hpp src/bridge.hpp
	mkdir -p build
	$(CXX) $(FLAGS) $< -o $@
test: build/drive_test
	python3 tests/check_scenes.py
	./build/drive_test reference
	./build/drive_test rectangle
	./build/drive_test triangle
run: all
	argos3 -c experiments/reference.argos
headless: all
	argos3 -c experiments/reference_headless.argos
smoke: all
	GROUP2_STEPS=3 argos3 -c experiments/reference_headless.argos
	python3 -c "import csv; assert list(csv.DictReader(open('results/argos_reference_7_3.csv')))[-1]['step']=='3'"
