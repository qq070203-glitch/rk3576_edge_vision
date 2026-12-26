CMAKE      ?= cmake
BUILD_DIR  ?= build
ASAN_DIR   ?= build_asan
TSAN_DIR   ?= build_tsan
CMAKE_ARGS ?= -DENABLE_ALSA=ON
NPROC      := $(shell nproc)

.PHONY: all clean test test-release test-asan test-tsan

all:
	$(CMAKE) -S . -B $(BUILD_DIR) -DCMAKE_BUILD_TYPE=Release $(CMAKE_ARGS)
	$(CMAKE) --build $(BUILD_DIR) -j$(NPROC)

test:
	$(CMAKE) -S . -B $(BUILD_DIR) -DCMAKE_BUILD_TYPE=Debug $(CMAKE_ARGS)
	$(CMAKE) --build $(BUILD_DIR) -j$(NPROC)
	ctest --test-dir $(BUILD_DIR) --output-on-failure

test-release: all
	ctest --test-dir $(BUILD_DIR) --output-on-failure

test-asan:
	$(CMAKE) -S . -B $(ASAN_DIR) -DCMAKE_BUILD_TYPE=Debug $(CMAKE_ARGS) \
		-DCMAKE_CXX_FLAGS="-fsanitize=address,undefined -fno-omit-frame-pointer" \
		-DCMAKE_EXE_LINKER_FLAGS="-fsanitize=address,undefined"
	$(CMAKE) --build $(ASAN_DIR) -j$(NPROC)
	ASAN_OPTIONS=detect_leaks=1 ctest --test-dir $(ASAN_DIR) --output-on-failure

test-tsan:
	$(CMAKE) -S . -B $(TSAN_DIR) -DCMAKE_BUILD_TYPE=Debug $(CMAKE_ARGS) \
		-DCMAKE_CXX_FLAGS="-fsanitize=thread -fno-omit-frame-pointer -Wno-tsan" \
		-DCMAKE_EXE_LINKER_FLAGS="-fsanitize=thread"
	$(CMAKE) --build $(TSAN_DIR) -j$(NPROC)
	setarch $$(uname -m) -R ctest --test-dir $(TSAN_DIR) --output-on-failure

clean:
	rm -rf $(BUILD_DIR) $(ASAN_DIR) $(TSAN_DIR)
