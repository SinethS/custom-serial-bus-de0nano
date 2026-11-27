`timescale 1ns / 1ps

// ============================================================================
// Module: uart_bridge_master
// Description:
//   Master-side bridge. Receives 24-bit remote command packets over UART,
//   acts as a master on the local bus to execute the transaction, and returns
//   read replies over UART TX.
// ============================================================================
module uart_bridge_master #(
    parameter CLK_FREQ_HZ    = 50000000,    // 50 MHz for DE0-Nano
    parameter BAUD_RATE      = 2000000,     // 2 MBaud
    parameter ADDR_WIDTH     = 15,
    parameter DATA_WIDTH     = 8,
    parameter RW_BIT         = 1,
    parameter ACTIVE_TIMEOUT = 64
)(
    input  wire clk,
    input  wire rst_n,          // Active-low reset

    // UART Physical Pins (from remote board)
    input  wire uart_rx_i,
    output wire uart_tx_o,

    // Bus Master Interface (connects to Bus Interconnect Slot M1)
    output wire bus_req_o,
    input  wire bus_gnt_i,
    output wire tx_ser_o,
    output wire tx_val_o,
    output wire master_ready_o,
    input  wire rx_ser_i,
    input  wire rx_val_i,

    // Status
    output reg  overflow_err_o,
    output wire frame_err_o
);

    assign master_ready_o = 1'b1;

    // ------------------------------------------------------------------------
    // 1. Receive 24-bit Request Frame over UART
    // ------------------------------------------------------------------------
    wire [23:0] rx_frame;
    wire        pkt_ready;

    uart_frame_rx #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE),
        .WIDTH       (24)
    ) u_req_rx (
        .clk         (clk),
        .rst         (rst_n),
        .rx_i        (uart_rx_i),
        .data_o      (rx_frame),
        .valid_o     (pkt_ready),
        .frame_err_o (frame_err_o)
    );

    // Extract fields
    wire        pkt_we    = rx_frame[23];
    wire [13:0] pkt_addr  = {rx_frame[21:16], rx_frame[15:8]};
    wire [7:0]  pkt_wdata = rx_frame[7:0];

    // ------------------------------------------------------------------------
    // 2. Single-Depth Hold Buffer
    // ------------------------------------------------------------------------
    wire m_ready;

    reg        hold_valid;
    reg        hold_we;
    reg [13:0] hold_addr;
    reg [7:0]  hold_wdata;

    wire pass_through  = pkt_ready && m_ready && !hold_valid;
    wire hold_consumed = hold_valid && m_ready;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hold_valid     <= 1'b0;
            hold_we        <= 1'b0;
            hold_addr      <= 14'h0;
            hold_wdata     <= 8'h00;
            overflow_err_o <= 1'b0;
        end else begin
            if (hold_consumed) begin
                hold_valid <= 1'b0;
            end

            if (pkt_ready && !pass_through) begin
                if (!hold_valid || hold_consumed) begin
                    hold_valid <= 1'b1;
                    hold_we    <= pkt_we;
                    hold_addr  <= pkt_addr;
                    hold_wdata <= pkt_wdata;
                end else begin
                    overflow_err_o <= 1'b1;
                end
            end
        end
    end

    wire        txn_valid = m_ready && (hold_valid || pkt_ready);
    wire        txn_we    = hold_valid ? hold_we    : pkt_we;
    wire [13:0] txn_addr  = hold_valid ? hold_addr  : pkt_addr;
    wire [7:0]  txn_wdata = hold_valid ? hold_wdata : pkt_wdata;

    // ------------------------------------------------------------------------
    // 3. Underlying Master Transaction Core
    // ------------------------------------------------------------------------
    wire [7:0]  m_rdata;
    wire        m_rdata_valid;
    wire        m_done;

    wire [ADDR_WIDTH+RW_BIT-1:0] par_addr;
    wire [DATA_WIDTH-1:0]        par_wdata;
    wire                         par_valid;

    wire [DATA_WIDTH-1:0] par_rdata;
    wire                  par_rvalid;

    bb_master_txn_core #(
        .ADDR_W         (ADDR_WIDTH),
        .DATA_W         (DATA_WIDTH),
        .RW             (RW_BIT),
        .ACTIVE_TIMEOUT (ACTIVE_TIMEOUT)
    ) u_txn_engine (
        .clk               (clk),
        .rst               (rst_n),
        .req_o             (bus_req_o),
        .grant_i           (bus_gnt_i),
        .addr_o            (par_addr),
        .wdata_o           (par_wdata),
        .valid_o           (par_valid),
        .rdata_i           (par_rdata),
        .rvalid_i          (par_rvalid),
        .txn_valid_i       (txn_valid),
        .txn_addr_i        ({1'b0, txn_addr}),
        .txn_we_i          (txn_we),
        .txn_wdata_i       (txn_wdata),
        .txn_ready_o       (m_ready),
        .txn_rdata_o       (m_rdata),
        .txn_rdata_valid_o (m_rdata_valid),
        .txn_done_o        (m_done)
    );

    // ------------------------------------------------------------------------
    // 4. Request Serializer & Response Deserializer
    // ------------------------------------------------------------------------
    reg par_valid_d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) par_valid_d <= 1'b0;
        else        par_valid_d <= par_valid;
    end
    wire ser_start = par_valid & ~par_valid_d;

    addr_serializer #(
        .ADDR_W (ADDR_WIDTH),
        .RW     (RW_BIT),
        .DATA_W (DATA_WIDTH)
    ) u_req_ser (
        .clk             (clk),
        .rst_n           (rst_n),
        .addr_i          (par_addr),
        .wdata_i         (par_wdata),
        .valid_i         (ser_start),
        .serial_out      (tx_ser_o),
        .frame_valid_out (tx_val_o)
    );

    wire rvalid_raw;
    reg  rvalid_raw_d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) rvalid_raw_d <= 1'b0;
        else        rvalid_raw_d <= rvalid_raw;
    end
    assign par_rvalid = rvalid_raw & ~rvalid_raw_d;

    deserializer u_resp_deser (
        .clk_in        (clk),
        .rst_n         (rst_n),
        .serial_in     (rx_ser_i),
        .data_valid_in (rx_val_i),
        .data_out      (par_rdata),
        .data_valid    (rvalid_raw)
    );

    // ------------------------------------------------------------------------
    // 5. Send Read Reply Byte over UART
    // ------------------------------------------------------------------------
    reg [7:0] reply_byte;
    reg       reply_send;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reply_byte <= 8'h00;
            reply_send <= 1'b0;
        end else begin
            reply_send <= 1'b0;
            if (m_rdata_valid) begin
                reply_byte <= m_rdata;
                reply_send <= 1'b1;
            end
        end
    end

    uart_frame_tx #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE),
        .WIDTH       (8)
    ) u_reply_tx (
        .clk    (clk),
        .rst    (rst_n),
        .data_i (reply_byte),
        .send_i (reply_send),
        .tx_o   (uart_tx_o),
        .busy_o (),
        .done_o ()
    );

endmodule