CXX      := g++
CC       := gcc
NVCC     := nvcc
CXXFLAGS := -O2 -std=c++17 -Wall -Wextra -I. -I../../hw/matcher/hls -I../../hw/matcher/model
CFLAGS   := -O2 -std=c99 -Wall -Wextra -I../../hw/matcher/hls -I../../hw/matcher/model

BUILD_DIR   := ../../build
BIN         := $(BUILD_DIR)/test_cpp_driver
SMOKE_BIN   := $(BUILD_DIR)/kr260_hw_smoke
CPU_PLUGIN  := $(BUILD_DIR)/libvslam_cpu_pl.so
CUDA_PLUGIN := $(BUILD_DIR)/libvslam_cuda_pl.so

C_OBJS   := $(BUILD_DIR)/orb_match_ref.o $(BUILD_DIR)/orb_host.o
CPP_SRCS := fpga_vslam_driver.cpp test_cpp_driver.cpp

.PHONY: all gen-cfg check-cfg gen-luts check-luts check-polarity cpu-plugin cuda-plugin test smoke clean

all: $(BIN) $(SMOKE_BIN) $(CPU_PLUGIN)

gen-cfg:
	python3 gen_cfg_header.py

check-cfg:
	python3 gen_cfg_header.py --check

gen-luts:
	python3 gen_pl_luts.py

check-luts:
	python3 gen_pl_luts.py --check

check-polarity:
	python3 check_opencv_polarity.py

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/orb_match_ref.o: ../../hw/matcher/model/orb_match_ref.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/orb_host.o: ../../hw/matcher/model/orb_host.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(CPU_PLUGIN): gen-cfg gen-luts cpu_pl_plugin.cpp pl_plugin_abi.h vslam_cfg_gen.hpp vslam_pl_luts_gen.hpp | $(BUILD_DIR)
	$(CXX) -O3 -std=c++17 -Wall -Wextra -shared -fPIC cpu_pl_plugin.cpp -o $@

$(CUDA_PLUGIN): gen-cfg gen-luts cuda_pl_plugin.cu pl_plugin_abi.h vslam_cfg_gen.hpp vslam_pl_luts_gen.hpp | $(BUILD_DIR)
	$(NVCC) -O3 -std=c++17 -shared -Xcompiler -fPIC cuda_pl_plugin.cu -o $@

cpu-plugin: $(CPU_PLUGIN)

cuda-plugin: $(CUDA_PLUGIN)

$(BIN): gen-cfg $(CPP_SRCS) fpga_vslam_driver.hpp fpga_orbslam3_runtime.hpp pl_interface_contract.hpp pl_plugin_abi.h $(C_OBJS) | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) $(CPP_SRCS) $(C_OBJS) -lm -ldl -o $@

$(SMOKE_BIN): gen-cfg fpga_vslam_driver.cpp kr260_hw_smoke.cpp fpga_vslam_driver.hpp pl_interface_contract.hpp pl_plugin_abi.h $(BUILD_DIR)/orb_host.o | $(BUILD_DIR)
	$(CXX) $(CXXFLAGS) fpga_vslam_driver.cpp kr260_hw_smoke.cpp $(BUILD_DIR)/orb_host.o -lm -ldl -o $@

smoke: $(SMOKE_BIN)

test: $(BIN) $(CPU_PLUGIN) check-cfg check-luts
	./$(BIN)

clean:
	rm -f $(BIN) $(SMOKE_BIN) $(CPU_PLUGIN) $(CUDA_PLUGIN) $(C_OBJS)
