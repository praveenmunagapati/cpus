CC      := gcc
CFLAGS  := -std=c11 -O2 -Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror
BUILD   := build_make

CPUS    := 4040 8086 80386 x86_64

ifeq ($(OS),Windows_NT)
  EXE := .exe
  ifeq ($(shell echo %OS%),Windows_NT)
    IS_CMD := 1
  else
    IS_CMD := 0
  endif
else
  EXE    :=
  IS_CMD := 0
endif

ifeq ($(IS_CMD),1)
  MKDIR_BUILD = if not exist "$(BUILD)" mkdir "$(BUILD)"
  RUN_PATH    = $(subst /,\,$(1))
else
  MKDIR_BUILD = mkdir -p "$(BUILD)"
  RUN_PATH    = ./$(1)
endif

SIMS         := $(addsuffix $(EXE),$(addprefix $(BUILD)/,$(CPUS)))
TESTS        := $(addsuffix $(EXE),$(addprefix $(BUILD)/test_,$(CPUS)))
TEST_TARGETS := $(addprefix run-test-,$(CPUS))
SIM_TARGETS  := $(addprefix run-quiet-,$(CPUS))
FULL_TARGETS := $(addprefix run-full-,$(CPUS))

.PHONY: all test run clean $(TEST_TARGETS) $(SIM_TARGETS) $(FULL_TARGETS)

all: $(SIMS) $(TESTS)

$(BUILD):
	$(MKDIR_BUILD)

$(BUILD)/%$(EXE): %.c include/silicon.h | $(BUILD)
	$(CC) $(CFLAGS) $< -o $@

$(BUILD)/test_%$(EXE): tests/test_%.c %.c include/silicon.h | $(BUILD)
	$(CC) $(CFLAGS) $< -o $@

$(TEST_TARGETS): run-test-%: $(BUILD)/test_%$(EXE)
	$(call RUN_PATH,$<)

$(SIM_TARGETS): run-quiet-%: $(BUILD)/%$(EXE)
	$(call RUN_PATH,$<) --quiet

$(FULL_TARGETS): run-full-%: $(BUILD)/%$(EXE)
	$(call RUN_PATH,$<)

test: $(TEST_TARGETS) $(SIM_TARGETS)
	@echo ALL TESTS PASSED.

run: $(FULL_TARGETS)

clean:
ifeq ($(IS_CMD),1)
	@if exist "$(BUILD)" rmdir /s /q "$(BUILD)"
	@if exist "build" rmdir /s /q "build"
else
	rm -rf "$(BUILD)" build
endif
