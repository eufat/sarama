# SPDX-License-Identifier: GPL-3.0-only
# Run from the repository root. No target uploads firmware or orders hardware.
SHELL := /bin/bash
.SHELLFLAGS := -eu -o pipefail -c
PY := $(if $(wildcard .venv/bin/python),.venv/bin/python,python3)
export OPENBLAS_NUM_THREADS := 1
export OMP_NUM_THREADS := 1
export PYTHONDONTWRITEBYTECODE := 1
.NOTPARALLEL:
.PHONY: help setup prepare quick test cad fit drc boards cam sim motion replay viewer docs firmware verify rebuild browser train check archive
help:
	@echo 'setup | quick | test | cad | fit | drc | boards | cam | sim | motion | replay | viewer | docs | firmware | browser | verify | rebuild | train | check | archive'
setup:
	python3.12 -m venv .venv
	.venv/bin/python -m pip install -r requirements.lock
	.venv/bin/python -m pip check
prepare:
	mkdir -p build docs reports models print electronics/fab
quick:
	$(PY) tests/test_release.py
test: quick host
	$(PY) tests/geometry.py
	$(PY) tests/documents.py
	$(PY) sim/verify.py
.PHONY: host
host: prepare
	$(CXX) -std=c++11 -Itests/host tests/controller.cpp -o build/controller-test
	build/controller-test
cad: prepare
	$(PY) cad/build.py
	$(PY) cad/plates.py
fit: prepare
	$(PY) cad/fit.py > reports/fit.txt
	$(PY) cad/stepcheck.py > reports/step.txt
	$(PY) cad/clearance.py > reports/clearance.txt
	$(PY) cad/hardware.py > reports/hardware.txt
drc: prepare
	$(PY) tools/boards.py --check
boards: prepare
	$(PY) tools/boards.py
cam: prepare
	$(PY) tools/components.py > reports/components.txt
	$(PY) tools/cam.py > reports/artwork.txt
sim: prepare
	$(PY) sim/dog.py > reports/nominal.txt
	$(PY) sim/verify.py | tee reports/parity.txt
	$(PY) sim/litert.py | tee reports/litert.txt
	$(PY) sim/bench.py > reports/learner.txt
motion: prepare
	$(PY) sim/compare.py > reports/trials.txt
replay: prepare
	$(PY) cad/replay_check.py > reports/replay.txt
viewer: prepare
	$(PY) viewer/build.py
docs: prepare
	$(PY) tools/manual.py
	$(PY) tools/forms.py
	$(PY) tools/sheets.py
	$(PY) tools/preview.py
	$(PY) tests/documents.py
firmware:
	$(PY) -m platformio run -d firmware -j 2
browser:
	$(PY) tests/browser.py
verify: test drc cam fit sim motion replay firmware
rebuild: cad boards cam fit sim motion replay viewer docs test firmware
train: prepare
	$(PY) tools/train.py
check:
	sha256sum -c SHA256SUMS
archive: test
	$(PY) tools/archive.py
