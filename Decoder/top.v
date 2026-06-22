// ============================================================================
// UART RX Module — 9600 baud, 50 MHz clock
// ============================================================================
module uart_rx (
    input  wire       clk,
    input  wire       rst,
    input  wire       rx,
    output reg  [7:0] data_out,
    output reg        data_valid
);
    localparam CLKS_PER_BIT = 5208; // 50MHz / 9600

    reg [12:0] clk_cnt;
    reg [3:0]  bit_idx;
    reg [7:0]  rx_shift;
    reg [1:0]  state;
    reg        rx_sync1, rx_sync2; // two-stage synchroniser

    localparam S_IDLE  = 2'd0,
               S_START = 2'd1,
               S_DATA  = 2'd2,
               S_STOP  = 2'd3;

    // Synchronise async RX input to clock domain
    always @(posedge clk or posedge rst) begin
        if (rst) begin rx_sync1 <= 1; rx_sync2 <= 1; end
        else     begin rx_sync1 <= rx; rx_sync2 <= rx_sync1; end
    end

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state <= S_IDLE; clk_cnt <= 0; bit_idx <= 0;
            rx_shift <= 0; data_out <= 0; data_valid <= 0;
        end else begin
            data_valid <= 0; // pulse for one cycle only

            case (state)
                S_IDLE: begin
                    if (!rx_sync2) begin          // start bit detected (line goes low)
                        clk_cnt <= 0;
                        state   <= S_START;
                    end
                end

                S_START: begin
                    // Wait to middle of start bit
                    if (clk_cnt < (CLKS_PER_BIT/2 - 1))
                        clk_cnt <= clk_cnt + 1;
                    else begin
                        clk_cnt <= 0;
                        bit_idx <= 0;
                        state   <= S_DATA;
                    end
                end

                S_DATA: begin
                    if (clk_cnt < CLKS_PER_BIT - 1)
                        clk_cnt <= clk_cnt + 1;
                    else begin
                        clk_cnt            <= 0;
                        rx_shift[bit_idx]  <= rx_sync2; // LSB first
                        if (bit_idx < 7) bit_idx <= bit_idx + 1;
                        else             state   <= S_STOP;
                    end
                end

                S_STOP: begin
                    if (clk_cnt < CLKS_PER_BIT - 1)
                        clk_cnt <= clk_cnt + 1;
                    else begin
                        data_out   <= rx_shift;
                        data_valid <= 1;            // one-cycle pulse
                        clk_cnt    <= 0;
                        state      <= S_IDLE;
                    end
                end
            endcase
        end
    end
endmodule


// ============================================================================
// LLR Receiver — collects mode byte + N LLR bytes, fires start pulse
// Protocol: [mode_byte] [LLR0] [LLR1] ... [LLR15]  (LDPC: 17 bytes total)
//           [mode_byte] [LLR0] [LLR1] ... [LLR7]   (Polar:  9 bytes total)
// LLR conversion: signed_llr = received_byte - 128
// ============================================================================
module llr_receiver (
    input  wire        clk,
    input  wire        rst,
    input  wire        uart_rx_pin,

    // LDPC LLRs (16 values)
    output reg signed [7:0] ldpc_llr [0:15],

    // Polar LLRs (8 values)
    output reg signed [7:0] polar_llr [0:7],

    // Mode and trigger
    output reg        mode_out,   // 0 = LDPC, 1 = Polar
    output reg        start_pulse // one-cycle start signal to decoder
);
    wire [7:0] rx_byte;
    wire       rx_valid;

    uart_rx urx (
        .clk       (clk),
        .rst       (rst),
        .rx        (uart_rx_pin),
        .data_out  (rx_byte),
		  
		  
		  
		  
        .data_valid(rx_valid)
    );

    reg [4:0] byte_cnt;   // counts bytes received after mode byte
    reg       got_mode;
    reg       mode_reg;

    integer i;
reg receiving;
reg start_delay;
always @(posedge clk or posedge rst) begin
    if (rst) begin
        got_mode    <= 0;
        byte_cnt    <= 0;
        start_pulse <= 0;
        mode_reg    <= 0;
        mode_out    <= 0;
    end else begin
        start_pulse <= 0;

        if (rx_valid) begin
            if (!got_mode) begin
                // First byte = mode
                mode_reg <= rx_byte[0];
                mode_out <= rx_byte[0];
                got_mode <= 1;
                byte_cnt <= 0;
            end else begin
                // Subsequent bytes = LLR values
                if (mode_reg == 0) begin
                    // LDPC: 16 bytes
                    ldpc_llr[byte_cnt] <= {~rx_byte[7], rx_byte[6:0]};
                  

// In always block:
start_pulse <= start_delay;  // delayed by one cycle
start_delay <= 0;            // default

if (byte_cnt == 15) begin
    ldpc_llr[15] <= {~rx_byte[7], rx_byte[6:0]};
    start_delay  <= 1;       // fires start_pulse NEXT cycle
    got_mode     <= 0;
    byte_cnt     <= 0;
end else begin
                        byte_cnt <= byte_cnt + 1;
                    end
                end else begin
                    // Polar: 8 bytes
                    polar_llr[byte_cnt] <= {~rx_byte[7], rx_byte[6:0]};
                    if (byte_cnt == 7) begin
                        start_pulse <= 1;
                        got_mode    <= 0;
                        byte_cnt    <= 0;
                    end else begin
                        byte_cnt <= byte_cnt + 1;
                    end
                end
            end
        end
    end
end
endmodule

// ============================================================================
// CNU Stage 5 — Min-Sum Check Node Unit (unchanged)
// ============================================================================
module CNU_Stage_5(
    input  wire clk,
    input  wire signed [15:0] Q1, Q2, Q3, Q4, Q5,
    output reg  signed [15:0] R1, R2, R3, R4, R5
);
    reg signed [15:0] abs_vals [0:4];
    reg signed [15:0] min1, min2;
    reg [2:0] min1_pos;
    reg sign_product;
    integer i;

    always @(posedge clk) begin
        abs_vals[0] = (Q1[7]) ? -Q1 : Q1;
        abs_vals[1] = (Q2[7]) ? -Q2 : Q2;
        abs_vals[2] = (Q3[7]) ? -Q3 : Q3;
        abs_vals[3] = (Q4[7]) ? -Q4 : Q4;
        abs_vals[4] = (Q5[7]) ? -Q5 : Q5;

        min1 = abs_vals[0]; min1_pos = 0;
        for (i = 1; i < 5; i = i + 1) begin
            if (abs_vals[i] < min1) begin
                min1 = abs_vals[i]; min1_pos = i[2:0];
            end
        end

        min2 = 8'h7F;
        for (i = 0; i < 5; i = i + 1)
            if (i != min1_pos && abs_vals[i] < min2) min2 = abs_vals[i];

        sign_product = Q1[7] ^ Q2[7] ^ Q3[7] ^ Q4[7] ^ Q5[7];

        if (sign_product ^ Q1[7]) R1 <= -(min1_pos == 0 ? min2 : min1);
        else                      R1 <=  (min1_pos == 0 ? min2 : min1);
        if (sign_product ^ Q2[7]) R2 <= -(min1_pos == 1 ? min2 : min1);
        else                      R2 <=  (min1_pos == 1 ? min2 : min1);
        if (sign_product ^ Q3[7]) R3 <= -(min1_pos == 2 ? min2 : min1);
        else                      R3 <=  (min1_pos == 2 ? min2 : min1);
        if (sign_product ^ Q4[7]) R4 <= -(min1_pos == 3 ? min2 : min1);
        else                      R4 <=  (min1_pos == 3 ? min2 : min1);
        if (sign_product ^ Q5[7]) R5 <= -(min1_pos == 4 ? min2 : min1);
        else                      R5 <=  (min1_pos == 4 ? min2 : min1);
    end
endmodule


// ============================================================================
// VNU Stage — Variable Node Unit (unchanged)
// ============================================================================
module VNU_Stage_8x16 (
    input  wire clk, rst,
    input  wire signed [15:0] R0,R1,R2,R3,R4,R5,R6,R7,R8,R9,
                             R10,R11,R12,R13,R14,R15,R16,R17,R18,R19,
                             R20,R21,R22,R23,R24,R25,R26,R27,R28,R29,
                             R30,R31,R32,R33,R34,R35,R36,R37,R38,R39,
    input  wire signed [7:0] L0,L1,L2,L3,L4,L5,L6,L7,
                             L8,L9,L10,L11,L12,L13,L14,L15,
    output reg  signed [15:0] P0,P1,P2,P3,P4,P5,P6,P7,
                             P8,P9,P10,P11,P12,P13,P14,P15,
    output wire signed [15:0] Q0,Q1,Q2,Q3,Q4,Q5,Q6,Q7,Q8,Q9,
                             Q10,Q11,Q12,Q13,Q14,Q15,Q16,Q17,Q18,Q19,
                             Q20,Q21,Q22,Q23,Q24,Q25,Q26,Q27,Q28,Q29,
                             Q30,Q31,Q32,Q33,Q34,Q35,Q36,Q37,Q38,Q39
);
    always @(*) begin
        P0=R0+R10+R20+R30+L0;   P1=R1+R5+R15+R25+R35+L1;
        P2=R6+R11+R26+R31+L2;   P3=R2+R16+R21+R36+L3;
        P4=R7+R22+R32+L4;       P5=R12+R17+R27+R37+L5;
        P6=R3+R18+R23+R33+L6;   P7=R8+R13+R28+R38+L7;
        P8=R4+L8;   P9=R9+L9;   P10=R14+L10; P11=R19+L11;
        P12=R24+L12; P13=R29+L13; P14=R34+L14; P15=R39+L15;
    end

    assign Q0=P0-R0;   assign Q10=P0-R10;  assign Q20=P0-R20;  assign Q30=P0-R30;
    assign Q1=P1-R1;   assign Q5=P1-R5;    assign Q15=P1-R15;  assign Q25=P1-R25;  assign Q35=P1-R35;
    assign Q6=P2-R6;   assign Q11=P2-R11;  assign Q26=P2-R26;  assign Q31=P2-R31;
    assign Q2=P3-R2;   assign Q16=P3-R16;  assign Q21=P3-R21;  assign Q36=P3-R36;
    assign Q7=P4-R7;   assign Q22=P4-R22;  assign Q32=P4-R32;
    assign Q12=P5-R12; assign Q17=P5-R17;  assign Q27=P5-R27;  assign Q37=P5-R37;
    assign Q3=P6-R3;   assign Q18=P6-R18;  assign Q23=P6-R23;  assign Q33=P6-R33;
    assign Q8=P7-R8;   assign Q13=P7-R13;  assign Q28=P7-R28;  assign Q38=P7-R38;
    assign Q4=P8-R4;   assign Q9=P9-R9;    assign Q14=P10-R14; assign Q19=P11-R19;
    assign Q24=P12-R24; assign Q29=P13-R29; assign Q34=P14-R34; assign Q39=P15-R39;
endmodule


// ============================================================================
// Polar Decoder — SC (unchanged logic, now uses input LLRs)
// ============================================================================
module polar_decoder_simple (
    input  wire clk, rst, start,
    input  wire signed [7:0] LLR_IN0, LLR_IN1, LLR_IN2, LLR_IN3,
                             LLR_IN4, LLR_IN5, LLR_IN6, LLR_IN7,
    output reg [7:0] decoded_msg,
    output reg polar_done
);
    reg [7:0] temp1, temp2, temp3;
    reg [2:0] state;
    reg [7:0] received_bits;
    localparam IDLE=0, HARD_DECISION=1, DECODE=2, DONE=3;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state<=IDLE; decoded_msg<=0; polar_done<=0; received_bits<=0;
        end else begin
            case (state)
                IDLE: if (start) begin state<=HARD_DECISION; polar_done<=0; end

                HARD_DECISION: begin
                    received_bits[7] <= LLR_IN0[7];
                    received_bits[6] <= LLR_IN1[7];
                    received_bits[5] <= LLR_IN2[7];
                    received_bits[4] <= LLR_IN3[7];
                    received_bits[3] <= LLR_IN4[7];
                    received_bits[2] <= LLR_IN5[7];
                    received_bits[1] <= LLR_IN6[7];
                    received_bits[0] <= LLR_IN7[7];
                    state <= DECODE;
                end

                DECODE: begin
                    temp1 = received_bits;
                    temp2[7]=temp1[7]^temp1[3]; temp2[6]=temp1[6]^temp1[2];
                    temp2[5]=temp1[5]^temp1[1]; temp2[4]=temp1[4]^temp1[0];
                    temp2[3]=temp1[3]; temp2[2]=temp1[2];
                    temp2[1]=temp1[1]; temp2[0]=temp1[0];
                    temp3[7]=temp2[7]^temp2[5]; temp3[6]=temp2[6]^temp2[4];
                    temp3[5]=temp2[5]; temp3[4]=temp2[4];
                    temp3[3]=temp2[3]^temp2[1]; temp3[2]=temp2[2]^temp2[0];
                    temp3[1]=temp2[1]; temp3[0]=temp2[0];
                    decoded_msg[7]=temp3[7]^temp3[6]; decoded_msg[6]=temp3[6];
                    decoded_msg[5]=temp3[5]^temp3[4]; decoded_msg[4]=temp3[4];
                    decoded_msg[3]=temp3[3]^temp3[2]; decoded_msg[2]=temp3[2];
                    decoded_msg[1]=temp3[1]^temp3[0]; decoded_msg[0]=temp3[0];
                    polar_done <= 1;
                    state <= DONE;
                end

                DONE: polar_done <= 1;
                default: state <= IDLE;
            endcase
        end
    end
endmodule


// ============================================================================
// TOP MODULE — now receives LLRs from UART instead of hardcoded values
//
// NEW PINS needed (add to Quartus pin assignments):
//   UART_RX  — connect to Arduino D11 (SoftwareSerial TX)
//   LEDR[7:0]  — shows decoded message bits
//   LEDR[15:8] — shows upper codeword bits (LDPC)
//   LEDR[16]   — valid_codeword flag
//   LEDR[17]   — done flag
// ============================================================================
module top(
    input  wire        clk,       // 50 MHz
    input  wire        rst,       // SW[17] — reset
    input  wire        uart_rx_pin, // NEW: from Arduino SoftwareSerial TX

    // Display outputs
    output wire [17:0] LEDR,
    output reg  [15:0] hard_bits
);
    // -----------------------------------------------------------------
    // LLR wires from receiver
    // -----------------------------------------------------------------
    wire signed [7:0] ldpc_llr  [0:15];
    wire signed [7:0] polar_llr [0:7];
    wire              mode_out;
    wire              start_pulse;
	 

    llr_receiver rx_ctrl (
        .clk         (clk),
        .rst         (rst),
        .uart_rx_pin (uart_rx_pin),
        .ldpc_llr    (ldpc_llr),
        .polar_llr   (polar_llr),
        .mode_out    (mode_out),
        .start_pulse (start_pulse)
    );

    // Flatten LLR arrays to individual wires for submodule ports
    wire signed [7:0] LLR0=ldpc_llr[0],   LLR1=ldpc_llr[1],
                      LLR2=ldpc_llr[2],   LLR3=ldpc_llr[3],
                      LLR4=ldpc_llr[4],   LLR5=ldpc_llr[5],
                      LLR6=ldpc_llr[6],   LLR7=ldpc_llr[7],
                      LLR8=ldpc_llr[8],   LLR9=ldpc_llr[9],
                      LLR10=ldpc_llr[10], LLR11=ldpc_llr[11],
                      LLR12=ldpc_llr[12], LLR13=ldpc_llr[13],
                      LLR14=ldpc_llr[14], LLR15=ldpc_llr[15];

    // -----------------------------------------------------------------
    // Tanner graph connections (same mapping as original)
    // -----------------------------------------------------------------
    wire signed [7:0] H0=LLR0,H1=LLR1,H2=LLR3,H3=LLR6,H4=LLR8;
    wire signed [7:0] H5=LLR1,H6=LLR2,H7=LLR4,H8=LLR7,H9=LLR9;
    wire signed [7:0] H10=LLR0,H11=LLR2,H12=LLR5,H13=LLR7,H14=LLR10;
    wire signed [7:0] H15=LLR1,H16=LLR3,H17=LLR5,H18=LLR6,H19=LLR11;
    wire signed [7:0] H20=LLR0,H21=LLR3,H22=LLR4,H23=LLR6,H24=LLR12;
    wire signed [7:0] H25=LLR1,H26=LLR2,H27=LLR5,H28=LLR7,H29=LLR13;
    wire signed [7:0] H30=LLR0,H31=LLR2,H32=LLR4,H33=LLR6,H34=LLR14;
    wire signed [7:0] H35=LLR1,H36=LLR3,H37=LLR5,H38=LLR7,H39=LLR15;

    // -----------------------------------------------------------------
    // CNU / VNU wires
    // -----------------------------------------------------------------
    wire signed [15:0] R0,R1,R2,R3,R4,R5,R6,R7,R8,R9,
                      R10,R11,R12,R13,R14,R15,R16,R17,R18,R19,
                      R20,R21,R22,R23,R24,R25,R26,R27,R28,R29,
                      R30,R31,R32,R33,R34,R35,R36,R37,R38,R39;

    wire signed [15:0] Q0,Q1,Q2,Q3,Q4,Q5,Q6,Q7,Q8,Q9,
                      Q10,Q11,Q12,Q13,Q14,Q15,Q16,Q17,Q18,Q19,
                      Q20,Q21,Q22,Q23,Q24,Q25,Q26,Q27,Q28,Q29,
                      Q30,Q31,Q32,Q33,Q34,Q35,Q36,Q37,Q38,Q39;

    wire signed [15:0] P0,P1,P2,P3,P4,P5,P6,P7,
                      P8,P9,P10,P11,P12,P13,P14,P15;

    // -----------------------------------------------------------------
    // Decoded bits and syndrome
    // -----------------------------------------------------------------
    wire [15:0] decoded_bits;
    // Change [7] to [15] everywhere
assign decoded_bits = {P0[15], P1[15], P2[15], P3[15],
                       P4[15], P5[15], P6[15], P7[15],
                       P8[15], P9[15], P10[15],P11[15],
                       P12[15],P13[15],P14[15],P15[15]};
    wire [7:0] syndrome;
    assign syndrome[0]=decoded_bits[0]^decoded_bits[1]^decoded_bits[3]^decoded_bits[6]^decoded_bits[8];
    assign syndrome[1]=decoded_bits[1]^decoded_bits[2]^decoded_bits[4]^decoded_bits[7]^decoded_bits[9];
    assign syndrome[2]=decoded_bits[0]^decoded_bits[2]^decoded_bits[5]^decoded_bits[7]^decoded_bits[10];
    assign syndrome[3]=decoded_bits[1]^decoded_bits[3]^decoded_bits[5]^decoded_bits[6]^decoded_bits[11];
    assign syndrome[4]=decoded_bits[0]^decoded_bits[3]^decoded_bits[4]^decoded_bits[6]^decoded_bits[12];
    assign syndrome[5]=decoded_bits[1]^decoded_bits[2]^decoded_bits[5]^decoded_bits[7]^decoded_bits[13];
    assign syndrome[6]=decoded_bits[0]^decoded_bits[2]^decoded_bits[4]^decoded_bits[6]^decoded_bits[14];
    assign syndrome[7]=decoded_bits[1]^decoded_bits[3]^decoded_bits[5]^decoded_bits[7]^decoded_bits[15];

    // -----------------------------------------------------------------
    // LDPC state machine
    // -----------------------------------------------------------------
    reg signed [15:0] CNU_in [0:39];
    reg [4:0] iter_count;
    reg [1:0] state;
    reg done, valid_codeword;
    localparam IDLE=0, CNU_STAGE=1, VNU_STAGE=2, DONE_ST=3;
    localparam MAX_ITER = 20;

    integer k;
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            state<=IDLE; iter_count<=0; hard_bits<=0;
            done<=0; valid_codeword<=0;
            for(k=0;k<40;k=k+1) CNU_in[k]<=0;
        end else begin
            if (mode_out == 0) begin
                // LDPC mode
                hard_bits <= decoded_bits;
                case (state)
                    IDLE: begin
                        if (start_pulse) begin
                            // Load initial CNU inputs from H-mapping
                            CNU_in[0]<=H0;  CNU_in[1]<=H1;  CNU_in[2]<=H2;  CNU_in[3]<=H3;  CNU_in[4]<=H4;
                            CNU_in[5]<=H5;  CNU_in[6]<=H6;  CNU_in[7]<=H7;  CNU_in[8]<=H8;  CNU_in[9]<=H9;
                            CNU_in[10]<=H10;CNU_in[11]<=H11;CNU_in[12]<=H12;CNU_in[13]<=H13;CNU_in[14]<=H14;
                            CNU_in[15]<=H15;CNU_in[16]<=H16;CNU_in[17]<=H17;CNU_in[18]<=H18;CNU_in[19]<=H19;
                            CNU_in[20]<=H20;CNU_in[21]<=H21;CNU_in[22]<=H22;CNU_in[23]<=H23;CNU_in[24]<=H24;
                            CNU_in[25]<=H25;CNU_in[26]<=H26;CNU_in[27]<=H27;CNU_in[28]<=H28;CNU_in[29]<=H29;
                            CNU_in[30]<=H30;CNU_in[31]<=H31;CNU_in[32]<=H32;CNU_in[33]<=H33;CNU_in[34]<=H34;
                            CNU_in[35]<=H35;CNU_in[36]<=H36;CNU_in[37]<=H37;CNU_in[38]<=H38;CNU_in[39]<=H39;
                            done<=0; valid_codeword<=0; iter_count<=0;
                            state<=CNU_STAGE;
                        end
                    end
                    CNU_STAGE: state <= VNU_STAGE;
                    VNU_STAGE: begin
                        iter_count <= iter_count + 1;
                        if (syndrome == 8'b0) begin
                            valid_codeword<=1; done<=1; state<=DONE_ST;
                        end else if (iter_count >= MAX_ITER-1) begin
                            valid_codeword<=0; done<=1; state<=DONE_ST;
                        end else begin
                            CNU_in[0]<=Q0;  CNU_in[1]<=Q1;  CNU_in[2]<=Q2;  CNU_in[3]<=Q3;  CNU_in[4]<=Q4;
                            CNU_in[5]<=Q5;  CNU_in[6]<=Q6;  CNU_in[7]<=Q7;  CNU_in[8]<=Q8;  CNU_in[9]<=Q9;
                            CNU_in[10]<=Q10;CNU_in[11]<=Q11;CNU_in[12]<=Q12;CNU_in[13]<=Q13;CNU_in[14]<=Q14;
                            CNU_in[15]<=Q15;CNU_in[16]<=Q16;CNU_in[17]<=Q17;CNU_in[18]<=Q18;CNU_in[19]<=Q19;
                            CNU_in[20]<=Q20;CNU_in[21]<=Q21;CNU_in[22]<=Q22;CNU_in[23]<=Q23;CNU_in[24]<=Q24;
                            CNU_in[25]<=Q25;CNU_in[26]<=Q26;CNU_in[27]<=Q27;CNU_in[28]<=Q28;CNU_in[29]<=Q29;
                            CNU_in[30]<=Q30;CNU_in[31]<=Q31;CNU_in[32]<=Q32;CNU_in[33]<=Q33;CNU_in[34]<=Q34;
                            CNU_in[35]<=Q35;CNU_in[36]<=Q36;CNU_in[37]<=Q37;CNU_in[38]<=Q38;CNU_in[39]<=Q39;
                            state<=CNU_STAGE;
                        end
                    end
                    DONE_ST: done<=1;
                endcase
            end else begin
                // Polar mode
                hard_bits <= {8'b0, polar_decoded};
            end
        end
    end

    // -----------------------------------------------------------------
    // CNU instances
    // -----------------------------------------------------------------
    CNU_Stage_5 cnu0(.clk(clk),.Q1(CNU_in[0]),.Q2(CNU_in[1]),.Q3(CNU_in[2]),.Q4(CNU_in[3]),.Q5(CNU_in[4]),.R1(R0),.R2(R1),.R3(R2),.R4(R3),.R5(R4));
    CNU_Stage_5 cnu1(.clk(clk),.Q1(CNU_in[5]),.Q2(CNU_in[6]),.Q3(CNU_in[7]),.Q4(CNU_in[8]),.Q5(CNU_in[9]),.R1(R5),.R2(R6),.R3(R7),.R4(R8),.R5(R9));
    CNU_Stage_5 cnu2(.clk(clk),.Q1(CNU_in[10]),.Q2(CNU_in[11]),.Q3(CNU_in[12]),.Q4(CNU_in[13]),.Q5(CNU_in[14]),.R1(R10),.R2(R11),.R3(R12),.R4(R13),.R5(R14));
    CNU_Stage_5 cnu3(.clk(clk),.Q1(CNU_in[15]),.Q2(CNU_in[16]),.Q3(CNU_in[17]),.Q4(CNU_in[18]),.Q5(CNU_in[19]),.R1(R15),.R2(R16),.R3(R17),.R4(R18),.R5(R19));
    CNU_Stage_5 cnu4(.clk(clk),.Q1(CNU_in[20]),.Q2(CNU_in[21]),.Q3(CNU_in[22]),.Q4(CNU_in[23]),.Q5(CNU_in[24]),.R1(R20),.R2(R21),.R3(R22),.R4(R23),.R5(R24));
    CNU_Stage_5 cnu5(.clk(clk),.Q1(CNU_in[25]),.Q2(CNU_in[26]),.Q3(CNU_in[27]),.Q4(CNU_in[28]),.Q5(CNU_in[29]),.R1(R25),.R2(R26),.R3(R27),.R4(R28),.R5(R29));
    CNU_Stage_5 cnu6(.clk(clk),.Q1(CNU_in[30]),.Q2(CNU_in[31]),.Q3(CNU_in[32]),.Q4(CNU_in[33]),.Q5(CNU_in[34]),.R1(R30),.R2(R31),.R3(R32),.R4(R33),.R5(R34));
    CNU_Stage_5 cnu7(.clk(clk),.Q1(CNU_in[35]),.Q2(CNU_in[36]),.Q3(CNU_in[37]),.Q4(CNU_in[38]),.Q5(CNU_in[39]),.R1(R35),.R2(R36),.R3(R37),.R4(R38),.R5(R39));

    // -----------------------------------------------------------------
    // VNU instance
    // -----------------------------------------------------------------
    VNU_Stage_8x16 vnu(
        .clk(clk),.rst(rst),
        .R0(R0),.R1(R1),.R2(R2),.R3(R3),.R4(R4),.R5(R5),.R6(R6),.R7(R7),.R8(R8),.R9(R9),
        .R10(R10),.R11(R11),.R12(R12),.R13(R13),.R14(R14),.R15(R15),.R16(R16),.R17(R17),.R18(R18),.R19(R19),
        .R20(R20),.R21(R21),.R22(R22),.R23(R23),.R24(R24),.R25(R25),.R26(R26),.R27(R27),.R28(R28),.R29(R29),
        .R30(R30),.R31(R31),.R32(R32),.R33(R33),.R34(R34),.R35(R35),.R36(R36),.R37(R37),.R38(R38),.R39(R39),
        .L0(LLR0),.L1(LLR1),.L2(LLR2),.L3(LLR3),.L4(LLR4),.L5(LLR5),.L6(LLR6),.L7(LLR7),
        .L8(LLR8),.L9(LLR9),.L10(LLR10),.L11(LLR11),.L12(LLR12),.L13(LLR13),.L14(LLR14),.L15(LLR15),
        .P0(P0),.P1(P1),.P2(P2),.P3(P3),.P4(P4),.P5(P5),.P6(P6),.P7(P7),
        .P8(P8),.P9(P9),.P10(P10),.P11(P11),.P12(P12),.P13(P13),.P14(P14),.P15(P15),
        .Q0(Q0),.Q1(Q1),.Q2(Q2),.Q3(Q3),.Q4(Q4),.Q5(Q5),.Q6(Q6),.Q7(Q7),.Q8(Q8),.Q9(Q9),
        .Q10(Q10),.Q11(Q11),.Q12(Q12),.Q13(Q13),.Q14(Q14),.Q15(Q15),.Q16(Q16),.Q17(Q17),.Q18(Q18),.Q19(Q19),
        .Q20(Q20),.Q21(Q21),.Q22(Q22),.Q23(Q23),.Q24(Q24),.Q25(Q25),.Q26(Q26),.Q27(Q27),.Q28(Q28),.Q29(Q29),
        .Q30(Q30),.Q31(Q31),.Q32(Q32),.Q33(Q33),.Q34(Q34),.Q35(Q35),.Q36(Q36),.Q37(Q37),.Q38(Q38),.Q39(Q39)
    );

    // -----------------------------------------------------------------
    // Polar decoder instance
    // -----------------------------------------------------------------
    wire [7:0] polar_decoded;
    wire polar_done_sig;

    polar_decoder_simple polar_dec(
        .clk(clk),.rst(rst),.start(start_pulse & mode_out),
        .LLR_IN0(polar_llr[0]),.LLR_IN1(polar_llr[1]),
        .LLR_IN2(polar_llr[2]),.LLR_IN3(polar_llr[3]),
        .LLR_IN4(polar_llr[4]),.LLR_IN5(polar_llr[5]),
        .LLR_IN6(polar_llr[6]),.LLR_IN7(polar_llr[7]),
        .decoded_msg(polar_decoded),.polar_done(polar_done_sig)
    );

    // -----------------------------------------------------------------
    // LED output — shows decoded result
    // LEDR[7:0]  = decoded message bits (first 8 = info bits for LDPC)
    // LEDR[15:8] = upper codeword bits
    // LEDR[16]   = valid_codeword (1 = LDPC converged)
    // LEDR[17]   = done
    // -----------------------------------------------------------------
    assign LEDR[15:0] = hard_bits;
    assign LEDR[16]   = valid_codeword;
    assign LEDR[17]   = done;

endmodule
