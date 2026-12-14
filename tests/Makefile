CC ?= cc
CFLAGS ?= -std=c11 -Wall -Wextra -Werror -pedantic

ROOT := ..
TEST_BIN := /tmp/control-robot-test-motor-io

.PHONY: test
test:
	$(CC) $(CFLAGS) -I$(ROOT)/Core/Inc -I. \
		test_motor_io.c fakes/motor_io_fake.c -o $(TEST_BIN)
	$(TEST_BIN)
	rm -f $(TEST_BIN)
