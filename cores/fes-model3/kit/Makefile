# SPDX-License-Identifier: GPL-3.0-or-later
ifeq ($(origin CXX),default)
CXX := aarch64-linux-g++
endif
LDFLAGS ?= -static

all: m3_kit_loader

m3_kit_loader: m3_kit_loader.cpp
	$(CXX) -O2 -std=c++17 $(LDFLAGS) -o $@ $<

clean:
	rm -f m3_kit_loader
