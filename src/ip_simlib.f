// Xilinx Vivado 2024.2 pure-Verilog simulation library subset +
// post-synthesis functional netlists (funcsim) for the 3 AXI DataMover IPs.
// Zero VHDL, zero IEEE-1735 encryption; compiles in single-step VCS SV flow.

// Global Set/Reset module (must be listed as a top module alongside TB top)
simlib/glbl.v

// Minimal transitive closure of Xilinx unisims primitives (17 files)
simlib/unisims/CARRY8.v
simlib/unisims/DSP48E2.v
simlib/unisims/FDRE.v
simlib/unisims/FDSE.v
simlib/unisims/GND.v
simlib/unisims/LUT1.v
simlib/unisims/LUT2.v
simlib/unisims/LUT3.v
simlib/unisims/LUT4.v
simlib/unisims/LUT5.v
simlib/unisims/LUT6.v
simlib/unisims/RAM32M.v
simlib/unisims/RAM32M16.v
simlib/unisims/RAMB18E2.v
simlib/unisims/RAMB36E2.v
simlib/unisims/SRL16E.v
simlib/unisims/VCC.v

// Official Vivado funcsim pure-Verilog netlists for AXI DataMover IPs
ip/dma_reader_512.v
ip/dma_writer_512.v
ip/dma_kv_512.v
