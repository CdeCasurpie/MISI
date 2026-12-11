PYTHON ?= .venv/bin/python
BOOTSTRAP_PYTHON ?= python3
SCENARIO ?= *
WEB_PORT ?= 8000
VIDEO ?= site/media/edge-demo.mp4

.DEFAULT_GOAL := help
.PHONY: help setup test scenarios check viewer snapshot ab web web-build web-document web-video web-video-auto

help:
	@echo 'make setup      Create .venv and install dependencies'
	@echo 'make test       Run pytest (optional: TESTS="tests/test_core.py -k invariancia")'
	@echo 'make scenarios  Run YAML scenarios (optional: SCENARIO="z5_borde*")'
	@echo 'make check      Run pytest, then the full scenario battery'
	@echo 'make viewer     Launch the desktop viewer (requires a display)'
	@echo 'make snapshot   Render the ledge example to out/snap.png'
	@echo 'make ab         Compare the controller with the legacy baseline'
	@echo 'make web-build  Stage the site and live demo in out/web'
	@echo 'make web        Preview the site and demo at http://127.0.0.1:$(WEB_PORT)/'
	@echo 'make web-document  Recompile the report and regenerate its web cover'
	@echo 'make web-video  Play and record the mobile clip with F8 (display + FFmpeg)'
	@echo 'make web-video-auto  Record the scripted ledge scenario'

setup:
	$(BOOTSTRAP_PYTHON) -m venv .venv
	.venv/bin/python -m pip install -r requirements.txt

test:
	$(PYTHON) -m pytest $(TESTS)

scenarios:
	$(PYTHON) -m tools.run_scenarios '$(SCENARIO)'

check:
	$(PYTHON) -m pytest
	$(PYTHON) -m tools.run_scenarios

viewer:
	$(PYTHON) -m lab.viewer

snapshot:
	$(PYTHON) -m tools.render_snapshots scenarios/z5_borde.yaml --times 4 5.4 5.8

ab:
	$(PYTHON) -m tools.ab_compare

web-build:
	$(PYTHON) -m tools.build_web --demo

web: web-build
	$(BOOTSTRAP_PYTHON) -m http.server $(WEB_PORT) --bind 127.0.0.1 --directory out/web

web-document:
	typst compile documento/main.typ documento/memoria.pdf
	pdftoppm -f 1 -l 1 -singlefile -scale-to 900 -jpeg -jpegopt quality=86 documento/memoria.pdf documento/portada

web-video:
	$(PYTHON) -m tools.record_web_video --output "$(VIDEO)"

web-video-auto:
	sh tools/record_web_demo.sh "$(PYTHON)"
