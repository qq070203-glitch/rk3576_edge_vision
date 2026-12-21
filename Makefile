CXX      ?= g++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Werror -Iinclude -DHAVE_ALSA
LDFLAGS  ?= -pthread -lrt -lasound

BUILD_DIR := build
CORE_SRCS := src/config.cpp src/dmabuf_frame.cpp src/tracker.cpp src/npu_worker.cpp \
             src/roi_fsm.cpp src/async_recorder.cpp src/audio_capture.cpp src/ipc_client.cpp \
             src/pipeline.cpp
CORE_OBJS := $(patsubst src/%.cpp,$(BUILD_DIR)/%.o,$(CORE_SRCS))

.PHONY: all clean test test-asan test-tsan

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

test-asan: | $(BUILD_DIR)
	$(CXX) -std=c++17 -O1 -g -Wall -Wextra -Werror -fsanitize=address,undefined -fno-omit-frame-pointer \
		-Iinclude -DHAVE_ALSA $(CORE_SRCS) src/test_core.cpp \
		-o $(BUILD_DIR)/test_edge_vision_core_asan $(LDFLAGS)
	./$(BUILD_DIR)/test_edge_vision_core_asan

test-tsan: | $(BUILD_DIR)
	$(CXX) -std=c++17 -O1 -g -Wall -Wextra -Werror -fsanitize=thread -fno-omit-frame-pointer \
		-Iinclude -DHAVE_ALSA $(CORE_SRCS) src/test_core.cpp \
		-o $(BUILD_DIR)/test_edge_vision_core_tsan $(LDFLAGS)
	setarch $$(uname -m) -R ./$(BUILD_DIR)/test_edge_vision_core_tsan

clean:
	rm -rf $(BUILD_DIR)
