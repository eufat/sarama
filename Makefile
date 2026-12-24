# SPDX-License-Identifier: GPL-3.0-only
.PHONY: test control vision firmware cad sim
test:
	mkdir -p build
	$(CXX) -std=c++11 tests/link.cpp -o build/link
	build/link
	$(CXX) -std=c++11 -Itests/host tests/controller.cpp -o build/controller
	build/controller
	sed '/constexpr bool CALIBRATED =/ {n;s/false/true/;}' firmware/control/main.cpp > build/calibrated.cpp
	$(CXX) -std=c++11 -Itests/host -Ibuild -Ifirmware/control tests/tracking.cpp -o build/tracking
	build/tracking
control:
	pio run -d firmware -e control
vision:
	pio run -d firmware/vision -e vision
firmware: control vision
cad: $(addprefix print/,deck.stl coupon.stl carrier.stl carrier_mirror.stl thigh.stl shin.stl)
print/%.stl: cad/frame.scad
	mkdir -p print
	openscad -D 'part="$*"' -o $@ $<
sim:
	mkdir -p build
	$(CXX) -std=c++11 -shared -fPIC sim/gait.cpp -o build/gait.so
	python3 sim/dog.py
