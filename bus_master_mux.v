`timescale 1ns / 1ps

module bus_master_mux (
    input  wire master_sel_i,      // 0 = Master 0, 1 = Master 1

    input  wire m0_sdata_i,
    input  wire m0_valid_i,
    input  wire m1_sdata_i,
    input  wire m1_valid_i,

    output reg  fwd_sdata_o,
    output reg  fwd_valid_o
);

    always @* begin
        case (master_sel_i)
            1'b0: begin
                fwd_sdata_o = m0_sdata_i;
                fwd_valid_o = m0_valid_i;
            end
            1'b1: begin
                fwd_sdata_o = m1_sdata_i;
                fwd_valid_o = m1_valid_i;
            end
            default: begin
                fwd_sdata_o = 1'b0;
                fwd_valid_o = 1'b0;
            end
        endcase
    end

endmodule