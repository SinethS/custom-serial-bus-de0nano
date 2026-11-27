`timescale 1ns / 1ps

module bus_slave_mux #(
    parameter DATA_W = 1
)(
    input  wire s0_sel_i,
    input  wire s1_sel_i,
    input  wire s2_sel_i,

    input  wire [DATA_W-1:0] s0_rdata_i,
    input  wire              s0_rvalid_i,
    input  wire [DATA_W-1:0] s1_rdata_i,
    input  wire              s1_rvalid_i,
    input  wire [DATA_W-1:0] s2_rdata_i,
    input  wire              s2_rvalid_i,

    output wire [DATA_W-1:0] muxed_rdata_o,
    output wire              muxed_rvalid_o
);

    // Parallel One-Hot Tree (Directly infers clean LUT logic on Cyclone IV)
    assign muxed_rdata_o  = (s0_rdata_i & {DATA_W{s0_sel_i}}) |
                            (s1_rdata_i & {DATA_W{s1_sel_i}}) |
                            (s2_rdata_i & {DATA_W{s2_sel_i}});

    assign muxed_rvalid_o = (s0_rvalid_i & s0_sel_i) |
                            (s1_rvalid_i & s1_sel_i) |
                            (s2_rvalid_i & s2_sel_i);

endmodule