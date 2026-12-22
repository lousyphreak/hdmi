SRC = ../../src/hdmi_pkg.sv $(filter-out ../../src/hdmi_pkg.sv,$(wildcard ../../src/*.sv))

test: obj_dir/Vruntime_tb
	./$<

obj_dir/Vruntime_tb: runtime_tb.sv runtime_tb.cpp $(SRC)
	verilator --cc --exe --build -j 0 -O3 -CFLAGS -O2 -Wno-fatal -Wno-lint --top-module runtime_tb $(SRC) runtime_tb.sv runtime_tb.cpp

clean:
	rm -rf obj_dir

.PHONY: test clean
