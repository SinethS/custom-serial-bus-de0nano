`timescale 1ns / 1ps

module priority_arbiter (
    input  wire clk,
    input  wire rst_n,          // Active-low

    input  wire m0_req_i,       // High-priority master
    input  wire m1_req_i,       // Low-priority master

    input  wire split_i,
    input  wire resume_i,
    input  wire frame_done_i,

    output reg  m0_grant_o,
    output reg  m1_grant_o,
    output reg  master_sel_o,   // Replaces ctr_sel
    output reg  parked_id_o
);

    localparam S_IDLE = 1'b0,
               S_BUSY = 1'b1;

    reg       state;
    reg [1:0] park_mask;
    reg       resume_pending;
    reg       current_owner;

    wire [1:0] req_raw      = {m1_req_i, m0_req_i};
    wire [1:0] req_eligible = req_raw & ~park_mask;
    wire       next_winner  = req_eligible[0] ? 1'b0 : 1'b1;
    wire       has_request  = |req_eligible;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            m0_grant_o     <= 1'b0;
            m1_grant_o     <= 1'b0;
            master_sel_o   <= 1'b0;
            current_owner  <= 1'b0;
            parked_id_o    <= 1'b0;
            park_mask      <= 2'b00;
            resume_pending <= 1'b0;
        end else begin
            if (resume_i) begin
                resume_pending <= 1'b1;
            end

            case (state)
                S_IDLE: begin
                    if (resume_i || resume_pending) begin
                        park_mask[parked_id_o] <= 1'b0;
                        resume_pending         <= 1'b0;
                    end

                    if (has_request) begin
                        m0_grant_o    <= (next_winner == 1'b0);
                        m1_grant_o    <= (next_winner == 1'b1);
                        master_sel_o  <= next_winner;
                        current_owner <= next_winner;
                        state         <= S_BUSY;
                    end else begin
                        m0_grant_o <= 1'b0;
                        m1_grant_o <= 1'b0;
                    end
                end

                S_BUSY: begin
                    if (split_i) begin
                        park_mask[current_owner] <= 1'b1;
                        parked_id_o              <= current_owner;
                        m0_grant_o               <= 1'b0;
                        m1_grant_o               <= 1'b0;
                        state                    <= S_IDLE;
                    end else if (frame_done_i) begin
                        if (resume_i || resume_pending) begin
                            park_mask[parked_id_o] <= 1'b0;
                            resume_pending         <= 1'b0;
                        end

                        if (has_request) begin
                            m0_grant_o    <= (next_winner == 1'b0);
                            m1_grant_o    <= (next_winner == 1'b1);
                            master_sel_o  <= next_winner;
                            current_owner <= next_winner;
                            state         <= S_BUSY;
                        end else begin
                            m0_grant_o <= 1'b0;
                            m1_grant_o <= 1'b0;
                            state      <= S_IDLE;
                        end
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule