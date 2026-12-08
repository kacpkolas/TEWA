CC := gcc
CFLAGS := -Wall -Wextra -Ic/include
BUILD_DIR := build

.PHONY: all build test gui server clean

all: build

$(BUILD_DIR)/ts: c/tcp_server.c c/include/protocol.h
	@mkdir -p $(@D)
	$(CC) c/tcp_server.c -o $(BUILD_DIR)/ts -lpthread -lm $(CFLAGS)

$(BUILD_DIR)/tc: c/tcp_client.c c/include/protocol.h
	@mkdir -p $(@D)
	$(CC) c/tcp_client.c -o $(BUILD_DIR)/tc -lm $(CFLAGS)

build: $(BUILD_DIR)/ts $(BUILD_DIR)/tc

test:
	python3 -m unittest discover -s tests -v

gui:
	python3 -m tewa.gui

server: $(BUILD_DIR)/ts
	./$(BUILD_DIR)/ts

clean:
	rm -f $(BUILD_DIR)/ts $(BUILD_DIR)/tc
	find . -type d -name "__pycache__" -prune -exec rm -rf {} +
