# ldpc-polar-fpga-labview
Dual-mode LDPC and Polar channel coding system on Altera DE2-115 FPGA with Arduino and LabVIEW
# LDPC & Polar Channel Coding — FPGA + Arduino + LabVIEW

A complete end-to-end hardware implementation of dual-mode channel coding
using LDPC and Polar codes across two Altera DE2-115 FPGAs, two Arduino
Unos, and a LabVIEW PC.

## System Overview

TX FPGA → Arduino TX → LabVIEW (PC) → Arduino RX → RX FPGA

- **Encoder**: 8-bit message → (16,8) LDPC or N=8 Polar codeword
- **Channel**: BPSK modulation, AWGN noise at Eb/N0 = 10 dB
- **Decoder**: Min-Sum Belief Propagation (LDPC) or Successive
  Cancellation (Polar)
- **Output**: Decoded message displayed on FPGA LEDs

## Repository Structure

| Folder | Contents |
|--------|----------|
| `encoder/` | Verilog — TX FPGA (encoder + UART TX) |
| `decoder/` | Verilog — RX FPGA (decoder + UART RX + LLR receiver) |
| `arduino/arduino_transmit/` | Arduino sketch — TX bridge |
| `arduino/arduino_receive/` | Arduino sketch — RX bridge |
| `documentation/` | Full project documentation (PDF/DOCX) |

## Hardware Required

- 2× Altera DE2-115 FPGA (Cyclone IV)
- 2× Arduino Uno
- PC with LabVIEW + NI-VISA installed
- Quartus Prime Lite (free)

## Team

Developed by **Daniel Joshva J E, Karthika, Midun S Melathil, Barath Kumar**
Under the guidance of **Dr. G. Suchitra**
Research support: **Sreelekha** (Research Scholar)

## Documentation

Full documentation covering theory, code walkthrough, LabVIEW block
explanations, and step-by-step replication guide is in the `documentation/` folder.
