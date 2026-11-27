################################################################################
# Host-Side C Unit Tests Makefile (MinGW / Linux / macOS GCC)
################################################################################

HOST_CC ?= gcc
TARGET  = build/firmware_tests

ifeq ($(OS),Windows_NT)
  EXE   = $(TARGET).exe
  MKDIR = cmd /c if not exist build mkdir build
  RMDIR = cmd /c if exist build rmdir /s /q build
  RUN   = build\firmware_tests.exe
else
  EXE   = $(TARGET)
  MKDIR = mkdir -p build
  RMDIR = rm -rf build
  RUN   = ./$(EXE)
endif

CFLAGS = -std=c99 -O2 -Wall -Wextra -Werror \
         -I../common/include \
         -I../master/App/include \
         -I../slave/App/include

SOURCES = \
  test_main.c \
  ../common/src/celluveyor_uart_protocol.c \
  ../common/src/celluveyor_can_protocol.c \
  ../master/App/src/hex_grid.c \
  ../master/App/src/master_controller.c \
  ../slave/App/src/omni_kinematics.c \
  ../slave/App/src/pid_controller.c \
  ../slave/App/src/slave_controller.c

.PHONY: all test clean

all: $(EXE)

$(EXE): $(SOURCES) test_framework.h Makefile
	$(MKDIR)
	$(HOST_CC) $(CFLAGS) $(SOURCES) -lm -o $(EXE)

test: $(EXE)
	$(RUN)

clean:
	$(RMDIR)
