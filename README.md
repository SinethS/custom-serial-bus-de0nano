# Custom Serial System Bus Design & FPGA Implementation

An RTL implementation of a non-preemptive, split-capable serial system bus developed for the **EN4021 - Advanced Digital Systems** module at the **Department of Electronic and Telecommunication Engineering, University of Moratuwa**.

Targeted and validated on the **Terasic DE0-Nano FPGA board** (Intel/Altera Cyclone IV E `EP4CE22F17C6`) at 50 MHz.

---

## 🚀 Key Architectural Features

- **Bus Topology:** Bit-serial shared bus interconnect with 1-wire forward channel ({address, RW, wdata}) and 1-wire reverse channel (response data).
- **Mask-Based Priority Arbiter:**
  - Fixed-priority scheme (Master 0 > Master 1).
  - Decoupled `park_mask` register tracking split transactions without nested FSM state explosions.
  - Non-preemptive frame locking ensuring active 24-bit serial transfers are never interrupted mid-flight.
- **Unified Address Router:**
  - 4-bit early-tap sniffer for zero-latency decoding.
  - Direct Boolean bit-slice equations eliminating synthesis wildcard (`casez`) hazards.
  - 6-cycle shift register delay line aligning payload delivery with settled chip-select lines.
- **Split-Transaction Support:** Hardware latency handling via dedicated `split_o` / `resume_o` handshaking with master parking.
- **Inter-Board UART Bridge:** Symmetric 2 MBaud asynchronous link connecting two separate boards/buses via physical GPIO headers.

---

## 🗺️ System Memory Map (15-bit Addressing)

| Target Node | Memory Size | Address Range | Decoded Tap `[14:11]` | Description |
| :--- | :---: | :---: | :---: | :--- |
| **Slave 0** | 4 KB | `0x0000 - 0x0FFF` | `0000` / `0001` | Basic on-chip memory storage |
| **Slave 1** | 4 KB | `0x1000 - 0x1FFF` | `0010` / `0011` | Split-transaction capable memory |
| **Slave 2** | 2 KB | `0x2000 - 0x27FF` | `0100` | Gateway internal local storage |
| **External Bridge** | 16 KB | `0x4000 - 0x7FFF` | `1xxx` (Bit 14=1) | Dispatched off-board via UART link |

---

## 📦 Repository File Structure

```text
├── top_system.v                 # Top-level integration (Single-bus system)
├── top_2bus_system.v            # Single-board dual-bus testing harness
├── serial_bus_interconnect.v    # Central routing matrix
├── priority_arbiter.v           # Mask-based non-preemptive priority arbiter
├── addr_redirect.v              # Unified early-tap address decoder & delay line
├── bus_master_mux.v             # Forward request multiplexer
├── bus_slave_mux.v              # Parallel one-hot AND-OR return multiplexer
├── bus_master.v                 # Programmable Master 0 with transaction ROM
├── basic_slave.v                # 4 KB Slave 0 target
├── split_slave.v                # 4 KB Slave 1 split-transaction target
├── uart_bridge_master.v         # Remote proxy master (Slot M1)
├── uart_bridge_slave.v          # Gateway bridge slave + inlined 2K storage (Slot S2)
├── led_display.v                # Bus activity monitor (drives onboard LEDs)
├── addr_serializer.v            # 24-bit frame serializer
├── addr_data_deserializer.v     # 24-bit frame deserializer
├── Serializer.v                 # 8-bit byte serializer
├── deserializer.v               # 8-bit byte deserializer
├── uart_frame_tx.v              # 8-bit / 24-bit UART transmitter primitive
├── uart_frame_rx.v              # 8-bit / 24-bit UART receiver primitive
├── masterv2.v                   # Bridge transaction core
├── SerialBusC.qpf               # Quartus Prime project file
├── SerialBusC.qsf               # Universal pin constraints (DE0-Nano)
└── SerialBusC.out.sdc           # 50 MHz timing constraints
```
---

## 🎮 Hardware Controls & DE0-Nano Pinout

### Physical Controls:
- **`PIN_R8` (`clk`):** 50 MHz onboard oscillator.
- **`PIN_J15` (`rst`):** `KEY0` pushbutton (Active-low system reset).
- **`PIN_E1` (`key1`):** `KEY1` pushbutton (Single-shot execution trigger for Master 0).
- **`SW[3:0]` (`m0_pkt_sel_i`):** DIP switch packet selector.

### Pre-programmed Transaction Menu:
| DIP Switch `SW[3:0]` | Operation | Address | Data | Description |
| :---: | :---: | :---: | :---: | :--- |
| `0001` (1) | Write | `0x4001` | `0x03` | Remote write across UART bridge |
| `0010` (2) | Read  | `0x4001` | --- | Remote read across UART bridge |
| `0011` (3) | Write | `0x2005` | `0x02` | Local write to Slave 2 (2 KB) |
| `0100` (4) | Read  | `0x2005` | --- | Local read from Slave 2 (2 KB) |
| `0101` (5) | Write | `0x0001` | `0x04` | Local write to Slave 0 (4 KB) |
| `0110` (6) | Read  | `0x0001` | --- | Local read from Slave 0 (4 KB) |
| `0111` (7) | Write | `0x1008` | `0x04` | Local write to Slave 1 (Split 4 KB) |
| `1000` (8) | Read  | `0x1008` | --- | Split read from Slave 1 (Split 4 KB) |

### LED Display Mapping (`LED[3:0]`):
- **`LED3` (`PIN_A11`):** Transaction Type (`ON` = Write, `OFF` = Read)
- **`LED2` (`PIN_B13`):** Data Bit 2 (Value = 4)
- **`LED1` (`PIN_A13`):** Data Bit 1 (Value = 2)
- **`LED0` (`PIN_A15`):** Data Bit 0 (Value = 1)

---

## 🔌 Inter-Board / Dual-Bus Wiring

When running the single-board dual-bus loopback test (`top_2bus_system.v`), connect 4 female-to-female jumper wires between **Header JP1 (GPIO-0)** and **Header JP2 (GPIO-1)**:

| Jumper Wire | Header JP1 (Bus 0) | Header JP2 (Bus 1) | Description |
| :---: | :---: | :---: | :--- |
| **Wire 1** | Pin 6 (`PIN_A2`) | Pin 4 (`PIN_T15`) | Bus 0 Write Request $\rightarrow$ Bus 1 Master RX |
| **Wire 2** | Pin 8 (`PIN_A3`) | Pin 2 (`PIN_F13`) | Bus 1 Read Reply $\rightarrow$ Bus 0 Slave RX |
| **Wire 3** | Pin 2 (`PIN_D3`) | Pin 8 (`PIN_R13`) | Bus 0 Master Read $\rightarrow$ Bus 1 Slave RX |
| **Wire 4** | Pin 4 (`PIN_C3`) | Pin 6 (`PIN_T14`) | Bus 1 Write Request $\rightarrow$ Bus 0 Master RX |

---

## 🛠️ Build and Synthesis Instructions

1. Open **Intel Quartus Prime** (Lite Edition 18.1 or later).
2. Open the project file: **`File -> Open Project -> SerialBusC.qpf`**.
3. To build the standard system:
   - Ensure **`top_system`** is set as the Top-Level Entity.
   - Click **`Processing -> Start Compilation`** (or press `Ctrl + L`).
4. Program the FPGA:
   - Open **Programmer**, detect device (`EP4CE22F17`), load `output_files/SerialBusC.sof`, and click **Start**.

---

## 👥 Authors
Department of Electronic and Telecommunication Engineering  
University of Moratuwa, Sri Lanka
```


