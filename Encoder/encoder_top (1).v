


// ============================================================
// FILE: encoder_system.v
// Simple UART approach — only 2 wires needed
//
// WIRING (only 2 wires):
//   FPGA GPIO Board Pin 1 (PIN_AB22) --> Arduino D0 (RX)
//   FPGA GPIO Board Pin 11 (GND)     --> Arduino GND
//
// Switch usage:
//   SW[7:0]  = 8-bit message
//   SW[9]    = mode (DOWN=LDPC, UP=Polar)
//   SW[16]   = start (flip UP then DOWN to send)
//   SW[17]   = reset (flip UP to reset)
// ============================================================


module ldpc_encoder_8bit (
    input  wire [7:0]  data_in,
    output wire [15:0] codeword
);
    wire m1,m2,m3,m4,m5,m6,m7,m8;
    wire p1,p2,p3,p4,p5,p6,p7,p8;
    assign {m1,m2,m3,m4,m5,m6,m7,m8} = data_in;
    assign p1=m1^m2^m4^m7; assign p2=m2^m3^m5^m8;
    assign p3=m1^m3^m6^m8; assign p4=m2^m4^m6^m7;
    assign p5=m1^m4^m5^m7; assign p6=m2^m3^m6^m8;
    assign p7=m1^m3^m5^m7; assign p8=m2^m4^m6^m8;
    assign codeword = {data_in,p1,p2,p3,p4,p5,p6,p7,p8};
endmodule


module polar_encoder_8bit (
    input  wire [7:0] data_in,
    output wire [7:0] codeword
);
    wire [7:0] s1,s2;
    assign s1[7]=data_in[7]^data_in[6]; assign s1[6]=data_in[6];
    assign s1[5]=data_in[5]^data_in[4]; assign s1[4]=data_in[4];
    assign s1[3]=data_in[3]^data_in[2]; assign s1[2]=data_in[2];
    assign s1[1]=data_in[1]^data_in[0]; assign s1[0]=data_in[0];
    assign s2[7]=s1[7]^s1[5]; assign s2[6]=s1[6]^s1[4];
    assign s2[5]=s1[5];        assign s2[4]=s1[4];
    assign s2[3]=s1[3]^s1[1]; assign s2[2]=s1[2]^s1[0];
    assign s2[1]=s1[1];        assign s2[0]=s1[0];
    assign codeword[7]=s2[7]^s2[3]; assign codeword[6]=s2[6]^s2[2];
    assign codeword[5]=s2[5]^s2[1]; assign codeword[4]=s2[4]^s2[0];
    assign codeword[3]=s2[3]; assign codeword[2]=s2[2];
    assign codeword[1]=s2[1]; assign codeword[0]=s2[0];
endmodule


module encoder_top (
    input  wire [7:0]  enc_msg,
    input  wire        enc_mode,
    output wire [15:0] tx_data
);
    wire [15:0] ldpc_out;
    wire [7:0]  polar_out;
    ldpc_encoder_8bit  l (.data_in(enc_msg),.codeword(ldpc_out));
    polar_encoder_8bit p (.data_in(enc_msg),.codeword(polar_out));
    assign tx_data=(enc_mode==0)?ldpc_out:{8'b0,polar_out};
endmodule


// ============================================================
// UART TX — 9600 baud 8N1
// Sends 3 bytes: [mode] [high_byte] [low_byte]
// ============================================================
module uart_tx(
    input  wire       clk,
    input  wire       rst,
    input  wire       send,
    input  wire [7:0] byte0,
    input  wire [7:0] byte1,
    input  wire [7:0] byte2,
    output reg        tx,
    output reg        busy
);
    localparam CLKS_PER_BIT = 5208; // 50MHz/9600

    reg [12:0] clk_cnt;
    reg [2:0]  bit_idx;
    reg [7:0]  shift;
    reg [1:0]  byte_num;
    reg [1:0]  state;

    localparam S_IDLE=0, S_START=1, S_DATA=2, S_STOP=3;

    always @(posedge clk or posedge rst) begin
        if(rst) begin
            tx<=1; busy<=0; clk_cnt<=0;
            bit_idx<=0; shift<=0; byte_num<=0; state<=S_IDLE;
        end else begin
            case(state)
                S_IDLE: begin
                    tx<=1; busy<=0;
                    if(send) begin
                        shift<=byte0; byte_num<=0;
                        busy<=1; clk_cnt<=0; state<=S_START;
                    end
                end
                S_START: begin
                    tx<=0;
                    if(clk_cnt<CLKS_PER_BIT-1) clk_cnt<=clk_cnt+1;
                    else begin clk_cnt<=0; bit_idx<=0; state<=S_DATA; end
                end
                S_DATA: begin
                    tx<=shift[bit_idx];
                    if(clk_cnt<CLKS_PER_BIT-1) clk_cnt<=clk_cnt+1;
                    else begin
                        clk_cnt<=0;
                        if(bit_idx<7) bit_idx<=bit_idx+1;
                        else begin bit_idx<=0; state<=S_STOP; end
                    end
                end
                S_STOP: begin
                    tx<=1;
                    if(clk_cnt<CLKS_PER_BIT-1) clk_cnt<=clk_cnt+1;
                    else begin
                        clk_cnt<=0;
                        if(byte_num==0) begin byte_num<=1; shift<=byte1; state<=S_START; end
                        else if(byte_num==1) begin byte_num<=2; shift<=byte2; state<=S_START; end
                        else begin busy<=0; state<=S_IDLE; end
                    end
                end
            endcase
        end
    end
endmodule


module top_with_gpio(
    input  wire        CLOCK_50,
    input  wire [17:0] SW,
    output wire [17:0] LEDR,
    output wire        UART_TX
);
    wire [15:0] tx_data;
    wire        busy;

    encoder_top enc(
        .enc_msg  (SW[7:0]),
        .enc_mode (SW[9]),
        .tx_data  (tx_data)
    );

    assign LEDR[15:0] = tx_data;
    assign LEDR[16]   = busy;
    assign LEDR[17]   = SW[16];

    reg [19:0] debounce_cnt;
    reg        sw16_stable;
    reg        sw16_prev;
    reg        send_pulse;

    // -----------------------------------------------
    // Single always block — debounce + edge detect
    // sw16_prev only driven here, no conflict
    // -----------------------------------------------
    always @(posedge CLOCK_50 or posedge SW[17]) begin
        if (SW[17]) begin
            debounce_cnt <= 0;
            sw16_stable  <= 0;
            sw16_prev    <= 0;
            send_pulse   <= 0;
        end else begin

            // Default — clear pulse every cycle
            send_pulse <= 0;

            // Debounce SW[16]
            if (SW[16] != sw16_stable) begin
                debounce_cnt <= debounce_cnt + 1;
                if (debounce_cnt >= 20'd500000) begin
                    sw16_stable  <= SW[16];
                    debounce_cnt <= 0;
                end
            end else begin
                debounce_cnt <= 0;
            end

            // Rising edge detect on debounced signal
            // Send exactly once per flip UP
            if (sw16_stable && !sw16_prev && !busy)
                send_pulse <= 1;

            // Update previous state
            sw16_prev <= sw16_stable;
        end
    end

    uart_tx utx(
        .clk   (CLOCK_50),
        .rst   (SW[17]),
        .send  (send_pulse),
        .byte0 ({7'b0, SW[9]}),
        .byte1 (tx_data[15:8]),
        .byte2 (tx_data[7:0]),
        .tx    (UART_TX),
        .busy  (busy)
    );

endmodule
