# Native KiCad 11 (kicad11-cli + headless kipy) build & verification pipeline for CaDA Car
# Do NOT use system KiCad 10 (/usr/bin/kicad-cli) or removed pcbnew SWIG bindings.

KICAD11_CLI ?= /home/mfedchyk/.local/bin/kicad11-cli
KIPY_PYTHON ?= /home/mfedchyk/opt/kicad-11/venv/bin/python
EXPORT_VIEWS ?= ./export_views.py

OUT_DIR ?= ../docs/kicad11
KICAD10_DIST ?= dist-kicad10

PROJECTS := \
	stock-chassis \
	poc-bench \
	mb1-power-drives \
	mb2-esp32-sensors \
	fb1-sensors \
	fb2-camera

.PHONY: all libs generate verify stages verify-3d chassis-3d downgrade-kicad10 clean

all: libs generate verify stages

stages:
	$(KIPY_PYTHON) ./export_assembly_stages.py
	$(KIPY_PYTHON) ./export_route_a.py

chassis-3d:
	python3 ./render_chassis_stacks_3d.py

libs:
	$(KIPY_PYTHON) build_cadacar_libs.py

generate: libs
	$(KIPY_PYTHON) generate_cada_kicad11.py

verify:
	@set -e; \
	for p in $(PROJECTS); do \
		echo "=== [kicad-11] Verifying & exporting $$p ==="; \
		$(KIPY_PYTHON) $(EXPORT_VIEWS) "$$p" --out-dir "$(OUT_DIR)/$$p" --cli "$(KICAD11_CLI)" --skip-3d; \
	done

verify-3d:
	@set -e; \
	for p in $(PROJECTS); do \
		echo "=== [kicad-11] Verifying & exporting (with 3D) $$p ==="; \
		$(KIPY_PYTHON) $(EXPORT_VIEWS) "$$p" --out-dir "$(OUT_DIR)/$$p" --cli "$(KICAD11_CLI)"; \
	done

# Optional KiCad 10.0 compatible snapshot for readers running stable KiCad 10
downgrade-kicad10:
	@set -e; \
	rm -rf "$(KICAD10_DIST)"; \
	for p in $(PROJECTS); do \
		pro=$$(ls "$$p"/*.kicad_pro | head -n 1); \
		echo "=== [kicad-11] Downgrading $$pro -> $(KICAD10_DIST)/$$p ==="; \
		mkdir -p "$(KICAD10_DIST)/$$p"; \
		$(KICAD11_CLI) project downgrade --target 10.0 --force -o "$(KICAD10_DIST)/$$p" "$$pro"; \
	done

# Visual Git diff helper: make diff-sch OLD=old.kicad_sch NEW=new.kicad_sch OUT=diff-sch.svg
diff-sch:
	$(KICAD11_CLI) sch diff --format svg -o "$(OUT)" "$(OLD)" "$(NEW)"

diff-pcb:
	$(KICAD11_CLI) pcb diff --format svg -o "$(OUT)" "$(OLD)" "$(NEW)"

clean:
	rm -rf "$(KICAD10_DIST)" __pycache__
