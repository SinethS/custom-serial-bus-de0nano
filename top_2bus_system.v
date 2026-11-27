`timescale 1ns / 1ps

// ============================================================================
// Module: top_2bus_system
// Description:
//   Single-FPGA dual-bus testing harness.
//   Instantiates two complete, independent top_system buses (Bus 0 and Bus 1).
//   - Bus 0 is driven by the physical DIP switches (SW[3:0]).
//   - Bus 1's Master 0 stays idle, listening for transactions from Bus 0.
//   - Physical LEDs are split:
//       * LED[3:0] = Bus 0 local activity
//       * LED[7:4] = Bus 1 remote received activity
//   - The 8 UART lines are brought out to physical headers JP1 and JP2 to allow
//     real hardware-in-the-loop jumper cable loopback testing.
// ============================================================================
module top_2bus_system #(
    parameter ADDR_WIDTH  = 15,
    parameter DATA_WIDTH  = 8,
    parameter RW_WIDTH    = 1,
    parameter NUM_SLAVES  = 3,
    parameter CLK_FREQ_HZ = 50000000,    // 50 MHz for DE0-Nano
    parameter BAUD_RATE   = 2000000      // 2 MBaud
)(
    input  wire       clk,               // PIN_R8 (50 MHz)
    input  wire       rst,               // PIN_J15 (KEY0 pushbutton)

    // DIP Switches drive Bus 0 (SW[3:0])
    input  wire [3:0] m0_pkt_sel_i,

    // All 8 LEDs:
    //   LED[3:0] = Bus 0 status (Local)
    //   LED[7:4] = Bus 1 status (Remote)
    output wire [7:0] led_o,

    // ---- Bus 0 UART Pins (Header JP1 / GPIO-0) ----
    output wire       bus0_mc_uart_tx_o,
    input  wire       bus0_mc_uart_rx_i,
    output wire       bus0_sc_uart_tx_o,
    input  wire       bus0_sc_uart_rx_i,

    // ---- Bus 1 UART Pins (Header JP2 / GPIO-1) ----
    output wire       bus1_mc_uart_tx_o,
    input  wire       bus1_mc_uart_rx_i,
    output wire       bus1_sc_uart_tx_o,
    input  wire       bus1_sc_uart_rx_i
);

    // ------------------------------------------------------------------------
    // Bus 0 Instance (Master controlled by DIP switches, status on LED[3:0])
    // ------------------------------------------------------------------------
    top_system #(
        .ADDR_WIDTH     (ADDR_WIDTH),
        .DATA_WIDTH     (DATA_WIDTH),
        .RW_WIDTH       (RW_WIDTH),
        .NUM_SLAVES     (NUM_SLAVES),
        .CLK_FREQ_HZ    (CLK_FREQ_HZ),
        .BAUD_RATE      (BAUD_RATE),
        .M0_START_TXN   (0),
        .M0_REQ_DELAY   (100),
        .M0_WRITE_DELAY (26)
    ) u_bus0 (
        .clk          (clk),
        .rst          (rst),
        .m0_pkt_sel_i (m0_pkt_sel_i),
        .led_o        (led_o[3:0]),      // Drives physical LED[3:0]

        // Physical UART signals on Header JP1
        .mc_uart_tx_o (bus0_mc_uart_tx_o),
        .mc_uart_rx_i (bus0_mc_uart_rx_i),
        .sc_uart_tx_o (bus0_sc_uart_tx_o),
        .sc_uart_rx_i (bus0_sc_uart_rx_i)
    );

    // ------------------------------------------------------------------------
    // Bus 1 Instance (Master 0 idle, receives from Bus 0, status on LED[7:4])
    // ------------------------------------------------------------------------
    top_system #(
        .ADDR_WIDTH     (ADDR_WIDTH),
        .DATA_WIDTH     (DATA_WIDTH),
        .RW_WIDTH       (RW_WIDTH),
        .NUM_SLAVES     (NUM_SLAVES),
        .CLK_FREQ_HZ    (CLK_FREQ_HZ),
        .BAUD_RATE      (BAUD_RATE),
        .M0_START_TXN   (0),
        .M0_REQ_DELAY   (100),
        .M0_WRITE_DELAY (26)
    ) u_bus1 (
        .clk          (clk),
        .rst          (rst),
        .m0_pkt_sel_i (4'b0000),         // Bus 1 Master 0 stays idle
        .led_o        (led_o[7:4]),      // Drives physical LED[7:4]

        // Physical UART signals on Header JP2
        .mc_uart_tx_o (bus1_mc_uart_tx_o),
        .mc_uart_rx_i (bus1_mc_uart_rx_i),
        .sc_uart_tx_o (bus1_sc_uart_tx_o),
        .sc_uart_rx_i (bus1_sc_uart_rx_i)
    );

endmodule