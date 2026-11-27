`timescale 1ns / 1ps

// ============================================================================
// Module: split_slave
// Description:
//   Split-transaction capable 4K local memory slave. Writes complete immediately.
//   Reads assert split_o to park the master, wait WAIT_CYCLES, then assert
//   resume_o and serialize the read data once the master is ready (mready_i).
// ============================================================================
module split_slave #(
    parameter ADDR_WIDTH  = 12,
    parameter DATA_WIDTH  = 8,
    parameter RW_BIT      = 1,
    parameter WAIT_CYCLES = 10
)(
    input  wire clk,
    input  wire rst_n,          // Active-low reset

    input  wire sel_i,          // Chip select from address decoder
    input  wire rx_ser_i,       // Serial request frame {addr, we, wdata}
    input  wire rx_val_i,       // Frame start strobe
    input  wire mready_i,       // Granted master readiness

    output wire tx_ser_o,       // Serial read data output
    output wire tx_val_o,       // Active-high during response frame

    output reg  split_o,        // 1-cycle pulse: park current master
    output reg  resume_o        // 1-cycle pulse: unpark waiting master
);

    // 16-byte local memory
    reg [DATA_WIDTH-1:0] ram [0:15];

    // Frame capture signals from deserializer
    wire                  rx_we;
    wire [14:0]           rx_addr;
    wire [DATA_WIDTH-1:0] rx_wdata;
    wire                  rx_done;

    addr_data_deserializer #(
        .ADDR_W (15),
        .RW     (RW_BIT),
        .DATA_W (DATA_WIDTH)
    ) u_rx_deser (
        .clk         (clk),
        .rst         (rst_n),
        .cs_i        (sel_i),
        .addr_data_i (rx_ser_i),
        .valid_i     (rx_val_i),
        .we_o        (rx_we),
        .addr_o      (rx_addr),
        .wdata_o     (rx_wdata),
        .frame_done  (rx_done)
    );

    // FSM States
    localparam S_IDLE   = 2'd0,
               S_WAIT   = 2'd1,
               S_RESUME = 2'd2,
               S_HOLD   = 2'd3;

    reg [1:0] current_state;
    reg [$clog2(WAIT_CYCLES+1)-1:0] delay_cnt;
    reg [3:0] rd_addr;
    reg [DATA_WIDTH-1:0] tx_byte;
    reg       tx_start;
    integer   k;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            current_state <= S_IDLE;
            split_o       <= 1'b0;
            resume_o      <= 1'b0;
            delay_cnt     <= 0;
            rd_addr       <= 4'd0;
            tx_byte       <= {DATA_WIDTH{1'b0}};
            tx_start      <= 1'b0;
            for (k = 0; k < 16; k = k + 1) begin
                ram[k] <= {DATA_WIDTH{1'b0}};
            end
        end else begin
            // Pulses default low
            split_o  <= 1'b0;
            resume_o <= 1'b0;
            tx_start <= 1'b0;

            case (current_state)
                S_IDLE: begin
                    if (rx_done) begin
                        if (rx_we) begin
                            // Write executes immediately
                            ram[rx_addr[3:0]] <= rx_wdata;
                        end else begin
                            // Read: Issue split and enter wait delay
                            rd_addr       <= rx_addr[3:0];
                            split_o       <= 1'b1;
                            delay_cnt     <= 0;
                            current_state <= S_WAIT;
                        end
                    end
                end

                S_WAIT: begin
                    if (delay_cnt == (WAIT_CYCLES - 1)) begin
                        current_state <= S_RESUME;
                    end else begin
                        delay_cnt <= delay_cnt + 1'b1;
                    end
                end

                S_RESUME: begin
                    // Fire response once the parked master is ready
                    if (mready_i) begin
                        resume_o      <= 1'b1;
                        tx_byte       <= ram[rd_addr];
                        tx_start      <= 1'b1;
                        current_state <= S_HOLD;
                    end
                end

                S_HOLD: begin
                    // Wait for master to drop chip select before returning to idle
                    if (!sel_i) begin
                        current_state <= S_IDLE;
                    end
                end

                default: current_state <= S_IDLE;
            endcase
        end
    end

    // Response serializer
    Serializer u_tx_ser (
        .clk_in         (clk),
        .rst_n          (rst_n),
        .data_in        (tx_byte),
        .data_valid     (tx_start),
        .serial_out     (tx_ser_o),
        .data_valid_out (tx_val_o),
        .done           ()
    );

endmodule