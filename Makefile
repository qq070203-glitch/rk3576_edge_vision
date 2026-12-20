CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Werror -Iinclude -DHAVE_ALSA
LDFLAGS  ?= -pthread -lrt -lasound

BUILD_DIR := build
CORE_SRCS := src/config.cpp src/dmabuf_frame.cpp src/tracker.cpp src/npu_worker.cpp \
             src/roi_fsm.cpp src/async_recorder.cpp src/audio_capture.cpp src/ipc_client.cpp \
             src/pipeline.cpp
CORE_OBJS := $(patsubst src/%.cpp,$(BUILD_DIR)/%.o,$(CORE_SRCS))

.PHONY: all clean test

all: $(BUILD_DIR)/edge_vision $(BUILD_DIR)/test_edge_vision_core

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: src/%.cpp | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) -c $< -o $@

$(BUILD_DIR)/edge_vision: $(CORE_OBJS) $(BUILD_DIR)/main.o
	$(CXX) $(CXXFLAGS) $^ -o $@ $(LDFLAGS)

$(BUILD_DIR)/test_edge_vision_core: $(CORE_OBJS) $(BUILD_DIR)/test_core.o
	$(CXX) $(CXXFLAGS) $^ -o $@ $(LDFLAGS)

test: $(BUILD_DIR)/test_edge_vision_core
	./$(BUILD_DIR)/test_edge_vision_core

clean:
	rm -rf $(BUILD_DIR)
