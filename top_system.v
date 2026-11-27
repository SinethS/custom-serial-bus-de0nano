`timescale 1ns / 1ps

// ============================================================================
// Module: top_system
// Description:
//   Top-level SoC integration for the serial bus system.
//   Connects:
//     - Master 0: Local programmable master (bus_master)
//     - Master 1: Remote UART proxy master (uart_bridge_master)
//     - Interconnect: Custom priority & routing matrix (serial_bus_interconnect)
//     - Slave 0: Basic 4K memory (basic_slave)
//     - Slave 1: Split-transaction capable 4K memory (split_slave)
//     - Slave 2: UART remote gateway + local 2K memory (uart_bridge_slave)
//     - Monitor: Bus activity display (led_display)
// ============================================================================
module top_system #(
    parameter ADDR_WIDTH     = 15,
    parameter DATA_WIDTH     = 8,
    parameter RW_WIDTH       = 1,
    parameter NUM_SLAVES     = 3,
    parameter CLK_FREQ_HZ    = 50000000,    // 50 MHz for DE0-Nano
    parameter BAUD_RATE      = 2000000,     // 2 MBaud

    // Master 0 execution configuration
    parameter M0_START_TXN   = 1,
    parameter M0_REQ_DELAY   = 1000,
    parameter M0_WRITE_DELAY = 26
)(
    input  wire       clk,             // 50 MHz clock (PIN_R8)
    input  wire       rst,             // Active-low pushbutton KEY0 (PIN_J15)
	 input wire key1,

    // Transaction Select Inputs (DIP Switches SW[3:0])
    input  wire [3:0] m0_pkt_sel_i,

    // Status Display Outputs (Green LEDs LED[3:0])
    output wire [3:0] led_o,

    // Inter-Board UART Physical Links
    output wire       mc_uart_tx_o,    // Master Bridge TX -> Remote Slave RX
    input  wire       mc_uart_rx_i,    // Master Bridge RX <- Remote Slave TX
    output wire       sc_uart_tx_o,    // Slave Bridge TX  -> Remote Master RX
    input  wire       sc_uart_rx_i     // Slave Bridge RX  <- Remote Master TX
);

    // Active-low reset direct mapping for DE0-Nano pushbutton
    wire rst_n = rst;

    // ------------------------------------------------------------------------
    // Master 0 (Local Node)
    // ------------------------------------------------------------------------
    wire m0_req, m0_gnt, m0_tx_data, m0_tx_valid, m0_mready, m0_rx_data, m0_rx_valid;

    bus_master #(
        .ADDR_WIDTH     (ADDR_WIDTH),
        .DATA_WIDTH     (DATA_WIDTH),
        .RW_WIDTH       (RW_WIDTH),
        .TABLE_ENTRIES  (8),
        .INIT_TXN_INDEX (M0_START_TXN),
        .HOLD_CYCLES    (M0_REQ_DELAY),
        .TX_HOLD_CYCLES (M0_WRITE_DELAY)
    ) u_master0 (
        .clk              (clk),
        .rst_n            (rst_n),
		  .btn_trigger_i    (key1),    
        .packet_sel_i     (m0_pkt_sel_i),
        .bus_req_o        (m0_req),
        .bus_gnt_i        (m0_gnt),
        .tx_serial_data_o (m0_tx_data),
        .tx_frame_strobe_o(m0_tx_valid),
        .master_ready_o   (m0_mready),
        .rx_serial_data_i (m0_rx_data),
        .rx_frame_valid_i (m0_rx_valid)
    );

    // ------------------------------------------------------------------------
    // Master 1 (Remote Proxy Node via UART)
    // ------------------------------------------------------------------------
    wire m1_req, m1_gnt, m1_tx_data, m1_tx_valid, m1_mready, m1_rx_data, m1_rx_valid;

    uart_bridge_master #(
        .CLK_FREQ_HZ    (CLK_FREQ_HZ),
        .BAUD_RATE      (BAUD_RATE),
        .ADDR_WIDTH     (ADDR_WIDTH),
        .DATA_WIDTH     (DATA_WIDTH),
        .RW_BIT         (RW_WIDTH),
        .ACTIVE_TIMEOUT (64)
    ) u_bridge_master (
        .clk            (clk),
        .rst_n          (1'b1),
        .uart_rx_i      (mc_uart_rx_i),
        .uart_tx_o      (mc_uart_tx_o),
        .bus_req_o      (m1_req),
        .bus_gnt_i      (m1_gnt),
        .tx_ser_o       (m1_tx_data),
        .tx_val_o       (m1_tx_valid),
        .master_ready_o (m1_mready),
        .rx_ser_i       (m1_rx_data),
        .rx_val_i       (m1_rx_valid),
        .overflow_err_o (),
        .frame_err_o    ()
    );

    // ------------------------------------------------------------------------
    // Shared Bus Interconnect (Arbiter + Router + Multiplexers)
    // ------------------------------------------------------------------------
    wire s0_sel, s1_sel, s2_sel, ext_route, addr_err;
    wire bus_sdata, bus_valid, bus_mready;
    wire s0_rdata, s0_rvalid;
    wire s1_rdata, s1_rvalid;
    wire s2_rdata, s2_rvalid;
    wire split_sig, resume_sig;

    serial_bus_interconnect #(
        .ADDR_W     (ADDR_WIDTH),
        .DATA_W     (DATA_WIDTH),
        .RW         (RW_WIDTH),
        .NUM_SLAVES (NUM_SLAVES)
    ) u_interconnect (
        .clk         (clk),
        .rst_n       (rst_n),

        // Master 0 Ports
        .m0_req_i    (m0_req),
        .m0_grant_o  (m0_gnt),
        .m0_sdata_i  (m0_tx_data),
        .m0_valid_i  (m0_tx_valid),
        .m0_rdata_o  (m0_rx_data),
        .m0_ready_i  (m0_mready),
        .m0_rvalid_o (m0_rx_valid),

        // Master 1 Ports
        .m1_req_i    (m1_req),
        .m1_grant_o  (m1_gnt),
        .m1_sdata_i  (m1_tx_data),
        .m1_valid_i  (m1_tx_valid),
        .m1_rdata_o  (m1_rx_data),
        .m1_ready_i  (m1_mready),
        .m1_rvalid_o (m1_rx_valid),

        // Slave Chip Selects & Status
        .s0_sel_o    (s0_sel),
        .s1_sel_o    (s1_sel),
        .s2_sel_o    (s2_sel),
        .ext_route_o (ext_route),
        .addr_err_o  (addr_err),

        // Broadcasted Request Bus
        .bus_sdata_o  (bus_sdata),
        .bus_valid_o  (bus_valid),
        .bus_mready_o (bus_mready),

        // Slave Return Paths
        .s0_rdata_i  (s0_rdata),
        .s0_rvalid_i (s0_rvalid),
        .s1_rdata_i  (s1_rdata),
        .s1_rvalid_i (s1_rvalid),
        .s2_rdata_i  (s2_rdata),
        .s2_rvalid_i (s2_rvalid),

        // Split Handshake
        .split_req_i  (split_sig),
        .resume_req_i (resume_sig)
    );

    // ------------------------------------------------------------------------
    // Slave 0: Basic 4K Memory
    // ------------------------------------------------------------------------
    basic_slave #(
        .ADDR_WIDTH (12),
        .DATA_WIDTH (DATA_WIDTH),
        .RW_BIT     (RW_WIDTH)
    ) u_slave0 (
        .clk      (clk),
        .rst_n    (rst_n),
        .sel_i    (s0_sel),
        .rx_ser_i (bus_sdata),
        .rx_val_i (bus_valid),
        .tx_ser_o (s0_rdata),
        .tx_val_o (s0_rvalid)
    );

    // ------------------------------------------------------------------------
    // Slave 1: Split-Capable 4K Memory
    // ------------------------------------------------------------------------
    split_slave #(
        .ADDR_WIDTH  (12),
        .DATA_WIDTH  (DATA_WIDTH),
        .RW_BIT      (RW_WIDTH),
        .WAIT_CYCLES (10)
    ) u_slave1 (
        .clk      (clk),
        .rst_n    (rst_n),
        .sel_i    (s1_sel),
        .rx_ser_i (bus_sdata),
        .rx_val_i (bus_valid),
        .mready_i (bus_mready),
        .tx_ser_o (s1_rdata),
        .tx_val_o (s1_rvalid),
        .split_o  (split_sig),
        .resume_o (resume_sig)
    );

    // ------------------------------------------------------------------------
    // Slave 2: Gateway Bridge + Inlined Local 2K Memory
    // ------------------------------------------------------------------------
    uart_bridge_slave #(
        .CLK_FREQ_HZ (CLK_FREQ_HZ),
        .BAUD_RATE   (BAUD_RATE),
        .RX_TIMEOUT  (50000)
    ) u_bridge_slave (
        .clk           (clk),
        .rst_n         (rst_n),
        .sel_i         (s2_sel),
        .rx_ser_i      (bus_sdata),
        .rx_val_i      (bus_valid),
        .tx_ser_o      (s2_rdata),
        .tx_val_o      (s2_rvalid),
        .uart_tx_o     (sc_uart_tx_o),
        .uart_rx_i     (sc_uart_rx_i),
        .timeout_err_o ()
    );

    // ------------------------------------------------------------------------
    // Bus Activity Display Sniffer (LEDs)
    // ------------------------------------------------------------------------
    led_display #(
        .ADDR_W (ADDR_WIDTH),
        .RW     (RW_WIDTH),
        .DATA_W (DATA_WIDTH)
    ) u_led_display (
        .clk           (clk),
        .rst           (rst_n),
        .addr_data_bus (bus_sdata),
        .valid_bus     (bus_valid),
        .rdata_bus_ser (m0_rx_data),
        .rvalid_bus    (m0_rx_valid | m1_rx_valid),
        .led_o         (led_o)
    );

endmodule