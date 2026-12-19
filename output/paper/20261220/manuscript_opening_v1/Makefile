.PHONY: all

CODEX_PYTHON := $(wildcard $(HOME)/.cache/codex-runtimes/codex-primary-runtime/dependencies/python/bin/python3)
PYTHON ?= $(if $(CODEX_PYTHON),$(CODEX_PYTHON),python3)

all:
	"$(PYTHON)" build_paper.py
