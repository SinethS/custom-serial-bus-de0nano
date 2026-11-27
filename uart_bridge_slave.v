`timescale 1ns / 1ps

// ============================================================================
// Module: uart_bridge_slave
// Description:
//   Slave-side bridge. Routes address bit 14 accesses:
//   - If bit 14 == 0 (LOCAL): Serviced by an inlined 16-byte register file.
//   - If bit 14 == 1 (REMOTE): Packs into a 24-bit UART frame and ships across
//     the physical link to the other board's master bridge.
// ============================================================================
module uart_bridge_slave #(
    parameter CLK_FREQ_HZ = 50000000,    // 50 MHz for DE0-Nano
    parameter BAUD_RATE   = 2000000,     // 2 MBaud
    parameter RX_TIMEOUT  = 50000
)(
    input  wire clk,
    input  wire rst_n,          // Active-low reset

    // Upstream Bus Port (matches slave format)
    input  wire sel_i,
    input  wire rx_ser_i,
    input  wire rx_val_i,
    output wire tx_ser_o,
    output wire tx_val_o,

    // UART Physical Pins (to remote board)
    output wire uart_tx_o,
    input  wire uart_rx_i,

    // Status
    output reg  timeout_err_o
);

    // ------------------------------------------------------------------------
    // 1. Capture Incoming Bus Command Frame
    // ------------------------------------------------------------------------
    wire        rx_we;
    wire [14:0] rx_addr;
    wire [7:0]  rx_wdata;
    wire        rx_done;

    addr_data_deserializer #(
        .ADDR_W (15),
        .RW     (1),
        .DATA_W (8)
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

    wire is_remote = rx_addr[14];

    // ------------------------------------------------------------------------
    // 2. Inlined Local Storage (Eliminates bb_local_regfile.v)
    // ------------------------------------------------------------------------
    reg [7:0] regfile [0:15];
    reg [7:0] local_rdata;
    reg       local_rvalid;
    integer   m;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            local_rdata  <= 8'h00;
            local_rvalid <= 1'b0;
            for (m = 0; m < 16; m = m + 1) begin
                regfile[m] <= 8'h00;
            end
        end else begin
            local_rvalid <= 1'b0;
            if (rx_done && !is_remote) begin
                if (rx_we) begin
                    regfile[rx_addr[3:0]] <= rx_wdata;
                end else begin
                    local_rdata  <= regfile[rx_addr[3:0]];
                    local_rvalid <= 1'b1;
                end
            end
        end
    end

    // ------------------------------------------------------------------------
    // 3. Remote Path (UART TX 24-bit frame / RX 8-bit response)
    // ------------------------------------------------------------------------
    localparam S_IDLE = 2'd0,
               S_SEND = 2'd1,
               S_WAIT = 2'd2;

    reg [1:0]  rstate;
    reg        we_latched;
    reg [7:0]  remote_rdata;
    reg        remote_rvalid;
    reg [31:0] timeout_cnt;

    // Outgoing remote packet layout: {we, 1'b0, addr[13:8], addr[7:0], wdata}
    wire [23:0] tx_packet = {{rx_we, 1'b0, rx_addr[13:8]}, rx_addr[7:0], rx_wdata};

    reg         tx_send;
    reg  [23:0] tx_buffer;
    wire        tx_busy, tx_done;

    uart_frame_tx #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE),
        .WIDTH       (24)
    ) u_tx_remote (
        .clk    (clk),
        .rst    (rst_n),
        .data_i (tx_buffer),
        .send_i (tx_send),
        .tx_o   (uart_tx_o),
        .busy_o (tx_busy),
        .done_o (tx_done)
    );

    wire [7:0] rx_reply_data;
    wire       rx_reply_valid;

    uart_frame_rx #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE),
        .WIDTH       (8)
    ) u_rx_reply (
        .clk         (clk),
        .rst         (rst_n),
        .rx_i        (uart_rx_i),
        .data_o      (rx_reply_data),
        .valid_o     (rx_reply_valid),
        .frame_err_o ()
    );

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rstate        <= S_IDLE;
            tx_send       <= 1'b0;
            tx_buffer     <= 24'h0;
            we_latched    <= 1'b0;
            remote_rdata  <= 8'h00;
            remote_rvalid <= 1'b0;
            timeout_cnt   <= 32'd0;
            timeout_err_o <= 1'b0;
        end else begin
            tx_send       <= 1'b0;
            remote_rvalid <= 1'b0;

            case (rstate)
                S_IDLE: begin
                    if (rx_done && is_remote && !tx_busy) begin
                        tx_buffer  <= tx_packet;
                        we_latched <= rx_we;
                        tx_send    <= 1'b1;
                        rstate     <= S_SEND;
                    end
                end

                S_SEND: begin
                    if (tx_done) begin
                        if (we_latched) begin
                            rstate <= S_IDLE; // Write is fire-and-forget
                        end else begin
                            timeout_cnt <= 32'd0;
                            rstate      <= S_WAIT;
                        end
                    end
                end

                S_WAIT: begin
                    if (rx_reply_valid) begin
                        remote_rdata  <= rx_reply_data;
                        remote_rvalid <= 1'b1;
                        rstate        <= S_IDLE;
                    end else if (timeout_cnt >= RX_TIMEOUT) begin
                        timeout_err_o <= 1'b1;
                        rstate        <= S_IDLE;
                    end else begin
                        timeout_cnt <= timeout_cnt + 1'b1;
                    end
                end

                default: rstate <= S_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // 4. Return Multiplexing and Serialization
    // ------------------------------------------------------------------------
    wire       resp_trigger = local_rvalid | remote_rvalid;
    wire [7:0] resp_data    = remote_rvalid ? remote_rdata : local_rdata;

    Serializer u_tx_ser (
        .clk_in         (clk),
        .rst_n          (rst_n),
        .data_in        (resp_data),
        .data_valid     (resp_trigger),
        .serial_out     (tx_ser_o),
        .data_valid_out (tx_val_o),
        .done           ()
    );

endmodule