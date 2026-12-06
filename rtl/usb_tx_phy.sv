// ============================================================================
// usb_tx_phy.sv
// USB 2.0 Full-Speed transmitter, bit layer.
//
// Turns a stream of bytes into D+ / D- wire signals. This is usb_rx_phy in
// reverse: it adds SYNC, bit stuffing, NRZI encoding and EOP.
//
//   clk       48 MHz. One Full-Speed bit (12 Mbit/s) lasts 4 clock cycles.
//
// Byte handshake with the layer above:
//   1. The layer above puts the first byte (the PID) on tx_data and sets
//      tx_valid high. It keeps tx_valid high for the whole packet.
//   2. tx_ready pulses for 1 clock each time a byte has been taken from
//      tx_data. In the clock after that pulse, the layer above must either
//      put the next byte on tx_data, or set tx_valid low if that was the
//      last byte.
//   3. When the last byte has gone out, the transmitter sends EOP by itself.
//
// Outputs:
//   dp_out, dm_out   values to drive onto D+ and D-
//   tx_oe            1 = drive the pins, 0 = let go of the pins (receive)
//   tx_active        1 while a packet is being sent
//
// Line states for Full-Speed:
//   J   = D+ high, D- low   (idle)
//   K   = D+ low,  D- high
//   SE0 = both low          (used for EOP)
// ============================================================================

module usb_tx_phy (
    input  logic       clk,
    input  logic       rst,

    input  logic [7:0] tx_data,
    input  logic       tx_valid,
    output logic       tx_ready,

    output logic       dp_out,
    output logic       dm_out,
    output logic       tx_oe,
    output logic       tx_active
);

    // ------------------------------------------------------------------------
    // States
    // S_IDLE  not sending. Waiting for tx_valid.
    // S_DATA  sending SYNC and then the data bytes, one bit every 4 clocks.
    // S_EOP   sending the end of packet: SE0, SE0, J. Then let go of the pins.
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] {
        S_IDLE = 2'd0,
        S_DATA = 2'd1,
        S_EOP  = 2'd2
    } state_t;

    state_t     state;

    // ------------------------------------------------------------------------
    // Bit timing
    // phase counts 0, 1, 2, 3 and repeats. tick is 1 for one clock every
    // 4 clocks: that is when the next bit is put on the line. Unlike the
    // receiver, the transmitter makes its own timing, so no edge tracking
    // is needed here.
    // ------------------------------------------------------------------------
    logic [1:0] phase;
    logic       tick;
    assign tick = (phase == 2'd3);

    // ------------------------------------------------------------------------
    // Sending registers
    // ------------------------------------------------------------------------
    logic [7:0] shreg;      // byte being sent, bit 0 goes out first
    logic [2:0] bit_cnt;    // bits of the current byte already sent (0..7)
    logic [2:0] ones_cnt;   // 1s in a row, for bit stuffing
    logic       last_done;  // 1 = the last byte has gone out, EOP is next
    logic       level;      // current line level for NRZI: 1 = J, 0 = K
    logic       drive_se0;  // 1 = drive SE0 instead of J or K
    logic       eop_cnt;    // counts the two SE0 bit times of EOP

    always_ff @(posedge clk) begin
        if (rst) begin
            state     <= S_IDLE;
            phase     <= 2'd0;
            shreg     <= 8'd0;
            bit_cnt   <= 3'd0;
            ones_cnt  <= 3'd0;
            last_done <= 1'b0;
            level     <= 1'b1;
            drive_se0 <= 1'b0;
            eop_cnt   <= 1'b0;
            tx_oe     <= 1'b0;
            tx_ready  <= 1'b0;
        end
        else begin
            tx_ready <= 1'b0;           // pulse lasts one clock
            phase    <= phase + 2'd1;   // wraps 3 -> 0 by itself

            case (state)

                // ------------------------------------------------------------
                S_IDLE: begin
                    if (tx_valid) begin
                        // Start a packet. SYNC is sent like a normal byte:
                        // 8'h80 = 0000_0001, sent bit 0 first, so seven 0s
                        // then a 1. The byte on tx_data is taken after SYNC.
                        state     <= S_DATA;
                        shreg     <= 8'h80; //SYNC pattern
                        bit_cnt   <= 3'd0;
                        ones_cnt  <= 3'd0;
                        last_done <= 1'b0;
                        level     <= 1'b1;   // line starts at J (idle)
                        drive_se0 <= 1'b0;
                        phase     <= 2'd3;   // so the first bit starts next clock
                    end
                end

                // ------------------------------------------------------------
                S_DATA: begin
                    if (tick) begin
                        // Take control of the pins at the first bit of SYNC,
                        // not earlier (setting it again later changes nothing).
                        tx_oe <= 1'b1;

                        if (ones_cnt == 3'd6) begin
                            // Six 1s in a row were just sent: insert a 0.
                            // A 0 means "change the line". This bit is extra,
                            // so no data bit is used up.
                            level    <= ~level;
                            ones_cnt <= 3'd0;
                        end
                        else if (last_done) begin
                            // All bytes are out (and any final stuffed bit
                            // too): start EOP with the first SE0 bit.
                            state     <= S_EOP;
                            drive_se0 <= 1'b1;
                            eop_cnt   <= 1'b0;
                        end
                        else begin
                            // Send the next data bit with NRZI:
                            // 0 = change the line, 1 = keep it the same.
                            if (shreg[0] == 1'b0) begin
                                level    <= ~level;         // 0: change the line
                                ones_cnt <= 3'd0;           // run of 1s broken
                            end
                            else begin
                                ones_cnt <= ones_cnt + 3'd1; // 1: line stays, count it
                            end

                            if (bit_cnt == 3'd7) begin
                                // Last bit of this byte is going out now.
                                // Take the next byte, or note that we are done.
                                bit_cnt <= 3'd0;
                                if (tx_valid) begin //get next byte, packet not over
                                    shreg    <= tx_data;
                                    tx_ready <= 1'b1;
                                end
                                else begin
                                    last_done <= 1'b1; //packet over
                                end
                            end
                            else begin
                                shreg   <= {1'b0, shreg[7:1]};  // next bit to bit 0
                                bit_cnt <= bit_cnt + 3'd1;
                            end
                        end
                    end
                end

                // ------------------------------------------------------------
                S_EOP: begin
                    // EOP on the wire: SE0 for 2 bit times, then J for 1 bit
                    // time, then the pins are released.
                    if (tick) begin
                        if (drive_se0 && eop_cnt == 1'b0) begin
                            eop_cnt <= 1'b1;            // second SE0 bit
                        end
                        else if (drive_se0) begin
                            drive_se0 <= 1'b0;          // J bit
                            level     <= 1'b1;
                        end
                        else begin
                            tx_oe <= 1'b0;              // done: let go of pins
                            state <= S_IDLE;
                        end
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    // ------------------------------------------------------------------------
    // Pin values
    // J = D+ high, D- low. K = D+ low, D- high. SE0 = both low.
    // ------------------------------------------------------------------------
    assign dp_out    = drive_se0 ? 1'b0 :  level;
    assign dm_out    = drive_se0 ? 1'b0 : ~level;
    assign tx_active = (state != S_IDLE);

endmodule