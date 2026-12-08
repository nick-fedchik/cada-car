# Local OpenXC7 synthesis, place-and-route, DTBO, and simulation Makefile for PYNQ-Z1 (XC7Z020CLG400-1)
# Strictly host-only: builds all artifacts into $(BUILD_DIR) without touching any remote boards.

APIO_PKGS   ?= /home/mfedchyk/yocto/tools/openxc7-apio-data/packages
ifneq ("$(wildcard $(APIO_PKGS)/openxc7/bin/nextpnr-xilinx)","")
  OPENXC7_DIR   ?= $(APIO_PKGS)/openxc7
  OSSCAD_DIR    ?= $(APIO_PKGS)/oss-cad-suite
  YOSYS         ?= $(OSSCAD_DIR)/bin/yosys
  NEXTPNR_CMD   ?= $(OPENXC7_DIR)/bin/nextpnr-xilinx --seed 1 --chipdb $(OPENXC7_DIR)/chipdb/xc7z020clg400.bin --xdc $(XDC_FILE) --json $(JSON_NET) --fasm $@ --report $(PNR_REPORT) -q --freq 100
  FASM2FRAMES   ?= $(OPENXC7_DIR)/bin/fasm2frames
  XC7FRAMES2BIT ?= $(OPENXC7_DIR)/bin/xc7frames2bit
  PRJXRAY_DB    ?= $(OPENXC7_DIR)/share/nextpnr/external/prjxray-db/zynq7
else
  OPENXC7_DIR   ?= /home/mfedchyk/opt/openxc7
  YOSYS         ?= $(OPENXC7_DIR)/bin/yosys
  NEXTPNR_CMD   ?= $(OPENXC7_DIR)/bin/nextpnr-himbaechel --seed 1 --router router1 --device $(PART) --chipdb $(OPENXC7_DIR)/share/nextpnr/himbaechel/xilinx/chipdb-xc7z020.bin -o xdc=$(XDC_FILE) --json $(JSON_NET) -o fasm=$@ --report $(PNR_REPORT) --freq 100
  FASM2FRAMES   ?= $(OPENXC7_DIR)/venv/bin/fasm2frames
  XC7FRAMES2BIT ?= $(OPENXC7_DIR)/bin/xc7frames2bit
  PRJXRAY_DB    ?= $(OPENXC7_DIR)/share/nextpnr/prjxray-db/zynq7
endif
PART        ?= xc7z020clg400-1

IVERILOG    ?= iverilog
VVP         ?= vvp
DTC         ?= dtc
PYTHON3     ?= python3

BUILD_DIR   ?= ../../build/pynq_z1_openxc7

RTL_SRCS    := rtl/cada_hil_axi.v rtl/main.v
XDC_FILE    := rtl/pynq-z1-cada-hil.xdc
DTSO_FILE   := dts/pynq-z1-cada-hil.dtso
TB_FILE     := tb/cada_hil_axi_tb.v

JSON_RAW    := $(BUILD_DIR)/cada_hil.raw.json
JSON_NET    := $(BUILD_DIR)/cada_hil.json
FASM_OUT    := $(BUILD_DIR)/cada_hil.fasm
PNR_REPORT  := $(BUILD_DIR)/cada_hil.pnr.json
FRAMES_OUT  := $(BUILD_DIR)/cada_hil.frames
BIT_OUT     := $(BUILD_DIR)/pynq-z1-cada-hil.bit
BIN_OUT     := $(BUILD_DIR)/pynq-z1-cada-hil.bin
DTBO_OUT    := $(BUILD_DIR)/pynq-z1-cada-hil.dtbo
TB_VVP      := $(BUILD_DIR)/cada_hil_axi_tb.vvp

.PHONY: all sim dtbo bitstream clean

all: sim dtbo bitstream

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

sim: $(BUILD_DIR)
	$(IVERILOG) -g2012 -Wall -o $(TB_VVP) rtl/cada_hil_axi.v $(TB_FILE)
	$(VVP) $(TB_VVP)

dtbo: $(DTBO_OUT)

$(DTBO_OUT): $(DTSO_FILE) | $(BUILD_DIR)
	$(DTC) -@ -I dts -O dtb -o $@ $<

$(JSON_NET): $(RTL_SRCS) | $(BUILD_DIR)
	$(YOSYS) -q -DSYNTHESIZE -p "synth_xilinx -arch xc7 -top main ; write_json $(JSON_RAW)" $(RTL_SRCS)
	PYTHONDONTWRITEBYTECODE=1 $(PYTHON3) -c 'import json,sys; s=lambda o:{k:s(v) for k,v in o.items() if k!="src"} if isinstance(o,dict) else ([s(x) for x in o] if isinstance(o,list) else o); json.dump(s(json.load(open(sys.argv[1]))),open(sys.argv[2],"w"))' $(JSON_RAW) $@
	rm -f $(JSON_RAW)

$(FASM_OUT): $(JSON_NET) $(XDC_FILE)
	$(NEXTPNR_CMD)

$(FRAMES_OUT): $(FASM_OUT)
	$(FASM2FRAMES) --part $(PART) --db-root $(PRJXRAY_DB) $< > $@

$(BIT_OUT): $(FRAMES_OUT)
	$(XC7FRAMES2BIT) --part_file $(PRJXRAY_DB)/$(PART)/part.yaml --part_name $(PART) --frm_file $< --output_file $@

$(BIN_OUT): $(BIT_OUT) scripts/bit2zynqbin.py
	PYTHONDONTWRITEBYTECODE=1 $(PYTHON3) scripts/bit2zynqbin.py $< $@

bitstream: $(BIN_OUT)

clean:
	rm -rf $(BUILD_DIR)
