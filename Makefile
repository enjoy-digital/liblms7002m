# SPDX-License-Identifier: BSD-2-Clause

CC       ?= gcc
AR       ?= ar
CFLAGS   ?= -O2 -g
BUILD    ?= build
WARNINGS  = -Wall -Wextra
CPPFLAGS += -Iinclude -Iupstream/include -Iupstream/lms7002m -Isrc
STD       = -std=gnu99 -fPIC

UPSTREAM = $(wildcard upstream/lms7002m/*.c)
OBJS     = $(UPSTREAM:%.c=$(BUILD)/%.o) $(BUILD)/src/lms7002m_radio.o

all: $(BUILD)/liblms7002m.a

$(BUILD)/liblms7002m.a: $(OBJS)
	rm -f $@
	$(AR) rcs $@ $^

# The embedded driver is not modified: without our warnings.
$(BUILD)/upstream/%.o: upstream/%.c
	@mkdir -p $(dir $@)
	$(CC) $(STD) $(CPPFLAGS) $(CFLAGS) -w -MMD -c $< -o $@

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(STD) $(CPPFLAGS) $(CFLAGS) $(WARNINGS) -Wno-unused-const-variable -MMD -c $< -o $@

$(BUILD)/test_radio: $(BUILD)/tests/test_radio.o $(BUILD)/tests/sim.o $(BUILD)/liblms7002m.a
	$(CC) $(CFLAGS) $^ -o $@

test: $(BUILD)/test_radio
	$(BUILD)/test_radio $(BUILD)/test_radio.ini

# With the address and undefined behavior sanitizers.
test-sanitize:
	$(MAKE) BUILD=$(BUILD)/sanitize CFLAGS="-O1 -g -fsanitize=address,undefined" test

clean:
	rm -rf $(BUILD)

.PHONY: all test test-sanitize clean

-include $(shell find $(BUILD) -name '*.d' 2>/dev/null)
