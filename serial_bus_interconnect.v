`timescale 1ns / 1ps

module serial_bus_interconnect #(
    parameter ADDR_W     = 15,
    parameter DATA_W     = 8,
    parameter RW         = 1,
    parameter NUM_SLAVES = 3
)(
    input  wire clk,
    input  wire rst_n,

    // ---- Master 0 Port ----
    input  wire m0_req_i,
    output wire m0_grant_o,
    input  wire m0_sdata_i,
    input  wire m0_valid_i,
    output wire m0_rdata_o,
    input  wire m0_ready_i,
    output wire m0_rvalid_o,

    // ---- Master 1 Port ----
    input  wire m1_req_i,
    output wire m1_grant_o,
    input  wire m1_sdata_i,
    input  wire m1_valid_i,
    output wire m1_rdata_o,
    input  wire m1_ready_i,
    output wire m1_rvalid_o,

    // ---- Slave Control & Shared Bus Lines ----
    output wire s0_sel_o,
    output wire s1_sel_o,
    output wire s2_sel_o,
    output wire ext_route_o,
    output wire addr_err_o,

    output wire bus_sdata_o,
    output wire bus_valid_o,
    output wire bus_mready_o,

    // ---- Slave Return Responses ----
    input  wire s0_rdata_i,
    input  wire s0_rvalid_i,
    input  wire s1_rdata_i,
    input  wire s1_rvalid_i,
    input  wire s2_rdata_i,
    input  wire s2_rvalid_i,

    // ---- Split / Resume Handshake ----
    input  wire split_req_i,
    input  wire resume_req_i
);

    // ------------------------------------------------------------------------
    // Transfer Frame Length Tracker
    // ------------------------------------------------------------------------
    localparam FRAME_W   = ADDR_W + RW + DATA_W;
    localparam CNT_W     = $clog2(FRAME_W);

    reg [CNT_W-1:0] frame_bit_cnt;
    reg             frame_busy;
    reg             frame_done_r;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            frame_bit_cnt <= {CNT_W{1'b0}};
            frame_busy    <= 1'b0;
            frame_done_r  <= 1'b0;
        end else begin
            frame_done_r <= 1'b0;

            if (bus_valid_o && !frame_busy) begin
                frame_busy    <= 1'b1;
                frame_bit_cnt <= {CNT_W{1'b0}};
            end else if (frame_busy) begin
                if (frame_bit_cnt < FRAME_W - 2) begin
                    frame_bit_cnt <= frame_bit_cnt + 1'b1;
                end else begin
                    frame_busy   <= 1'b0;
                    frame_done_r <= 1'b1; // Last bit of 24-bit frame cleared
                end
            end
        end
    end

    wire frame_done = frame_done_r;
    wire active_master_sel;
    wire split_parked_id;

    // ------------------------------------------------------------------------
    // 1. Arbiter Instantiation
    // ------------------------------------------------------------------------
    priority_arbiter u_arbiter (
        .clk          (clk),
        .rst_n        (rst_n),
        .m0_req_i     (m0_req_i),
        .m1_req_i     (m1_req_i),
        .split_i      (split_req_i),
        .resume_i     (resume_req_i),
        .frame_done_i (frame_done),
        .m0_grant_o   (m0_grant_o),
        .m1_grant_o   (m1_grant_o),
        .master_sel_o (active_master_sel),
        .parked_id_o  (split_parked_id)
    );

    // ------------------------------------------------------------------------
    // 2. Master Request Mux Instantiation
    // ------------------------------------------------------------------------
    wire muxed_sdata, muxed_valid;

    bus_master_mux u_master_mux (
        .master_sel_i (active_master_sel),
        .m0_sdata_i   (m0_sdata_i),
        .m0_valid_i   (m0_valid_i),
        .m1_sdata_i   (m1_sdata_i),
        .m1_valid_i   (m1_valid_i),
        .fwd_sdata_o  (muxed_sdata),
        .fwd_valid_o  (muxed_valid)
    );

    // ------------------------------------------------------------------------
    // 3. Unified Address Router Instantiation
    // ------------------------------------------------------------------------
    addr_redirect #(
        .NUM_SLAVES (NUM_SLAVES)
    ) u_addr_router (
        .clk            (clk),
        .rst_n          (rst_n),
        .serial_in      (muxed_sdata),
        .frame_valid_in (muxed_valid),
        .slave_sel1     (s0_sel_o),
        .slave_sel2     (s1_sel_o),
        .slave_sel3     (s2_sel_o),
        .ext_redirect   (ext_route_o),
        .addr_invalid   (addr_err_o),
        .addr_data_o    (bus_sdata_o),
        .frame_valid_o  (bus_valid_o)
    );

    assign bus_mready_o = active_master_sel ? m1_ready_i : m0_ready_i;

    // ------------------------------------------------------------------------
    // 4. Slave Response Mux Instantiation
    // ------------------------------------------------------------------------
    wire muxed_rdata, muxed_rvalid;

    bus_slave_mux #(
        .DATA_W (1)
    ) u_slave_mux (
        .s0_sel_i       (s0_sel_o),
        .s1_sel_i       (s1_sel_o),
        .s2_sel_i       (s2_sel_o),
        .s0_rdata_i     (s0_rdata_i),
        .s0_rvalid_i    (s0_rvalid_i),
        .s1_rdata_i     (s1_rdata_i),
        .s1_rvalid_i    (s1_rvalid_i),
        .s2_rdata_i     (s2_rdata_i),
        .s2_rvalid_i    (s2_rvalid_i),
        .muxed_rdata_o  (muxed_rdata),
        .muxed_rvalid_o (muxed_rvalid)
    );

    // ------------------------------------------------------------------------
    // 5. Response Return Gating to Masters
    // ------------------------------------------------------------------------
    assign m0_rdata_o = muxed_rdata;
    assign m1_rdata_o = muxed_rdata;

    assign m0_rvalid_o = (muxed_rvalid && m0_grant_o) || (resume_req_i && !split_parked_id);
    assign m1_rvalid_o = (muxed_rvalid && m1_grant_o) || (resume_req_i &&  split_parked_id);

endmodule