SHELL := /bin/bash
.DEFAULT_GOAL := run

TEST ?= tilemc_smoke_test
dump ?= 0
VCS_OPTS ?=
export TEST dump VCS_OPTS

.PHONY: compile run smoke clean

compile:
	./script/compile.sh

run: compile
	./script/run_test.sh

smoke: override TEST := tilemc_smoke_test
smoke: run

clean:
	find tc_dump -type f -delete 2>/dev/null || true
	find tc_dump -type d -empty -delete 2>/dev/null || true
