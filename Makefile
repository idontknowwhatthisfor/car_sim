# car_simulator: one translation unit (car_sim.cpp) plus headers.
#
#   make              car_sim: engine_simulator's engines and the drive window (needs SFML 3 and engine_simulator)
#   make meshes       builds the engine meshes car_sim loads, inside engine_simulator
#   make car_sim_map  headless build with the torque-map engine only: just a C++20 compiler
#   make test         runs every validation test with car_sim
#   make test-map     the same with car_sim_map
#
# ENGSIM is engine_simulator's folder (default: next to this one), TRACKS the circuit's (track.hpp, shared
# with motorcycle_sim; default: ../tracks), SFML where SFML 3 is installed.

CXX      ?= g++
CXXFLAGS ?= -std=c++20 -O2 -Wall -Wextra
ENGSIM   ?= ../engine_simulator
TRACKS   ?= ../tracks

ifeq ($(shell uname -s),Darwin)
SFML     ?= /opt/homebrew
GLLIBS    = -framework OpenGL
PADLIBS   = -framework GameController -lobjc
GLFLAGS   = -DGL_SILENCE_DEPRECATION
else
SFML     ?= /usr/local
GLLIBS    = -lGL
PADLIBS   =
GLFLAGS   =
endif

ENGSIM_ABS := $(abspath $(ENGSIM))
HEADERS     = $(wildcard src/*.hpp src/cars/*.hpp app/*.hpp)
ENGSIM_HDRS = $(wildcard $(ENGSIM)/src/*.hpp $(ENGSIM)/engines/*/*.hpp)
TRACK_HDRS  = $(wildcard $(TRACKS)/*.hpp)

FULL_FLAGS = -DCS_WITH_ENGSIM -DCS_WITH_SFML -DCS_ENGSIM_DIR=\"$(ENGSIM_ABS)\" -DGL_GLEXT_PROTOTYPES $(GLFLAGS) \
             -I$(ENGSIM) -I. -I$(TRACKS) -I$(SFML)/include
FULL_LIBS  = -L$(SFML)/lib -Wl,-rpath,$(SFML)/lib -lsfml-audio -lsfml-graphics -lsfml-window -lsfml-system $(GLLIBS) $(PADLIBS)

.DEFAULT_GOAL := car_sim

car_sim: car_sim.cpp $(HEADERS) $(ENGSIM_HDRS) $(TRACK_HDRS) $(ENGSIM)/engines/all.hpp
	$(CXX) $(CXXFLAGS) $(FULL_FLAGS) $< -o $@ $(FULL_LIBS)

car_sim_map: car_sim.cpp $(HEADERS)
	$(CXX) $(CXXFLAGS) -I. $< -o $@

# engine_simulator's generated engine list, and the LFA's mesh (with what it is built from: the first
# build downloads the inline-4 model's scene.bin from engine_simulator's release assets)
$(ENGSIM)/engines/all.hpp:
	$(MAKE) -C $(ENGSIM) engines/all.hpp

meshes:
	$(MAKE) -C $(ENGSIM) engines/all.hpp engines/lexus_lfa/lfa.mesh

test: car_sim
	./car_sim --test all

test-map: car_sim_map
	./car_sim_map --test all

drive: car_sim
	./car_sim --drive

clean:
	rm -f car_sim car_sim_map

.PHONY: meshes test test-map drive clean
