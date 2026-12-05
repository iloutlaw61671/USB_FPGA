// ============================================================================
// usb_rx_phy.sv
// USB 2.0 Full-Speed receiver, bit layer.
//
// Turns the raw D+ / D- wire signals into a stream of bytes.
//
//   clk       48 MHz. One USB Full-Speed bit (12 Mbit/s) lasts 4 clock cycles.
//   dp_in     raw D+ from the pin, NOT synchronized yet
//   dm_in     raw D- from the pin, NOT synchronized yet
//
// Line states for Full-Speed (from the device's point of view):
//   J   = D+ high, D- low   (idle line)
//   K   = D+ low,  D- high
//   SE0 = both low          (end of packet, or bus reset if it lasts long)
//
// Outputs:
//   rx_data     the byte just received (first received bit = bit 0)
//   rx_valid    1-clock pulse: rx_data holds a new byte
//   rx_active   high from the end of SYNC until EOP
//   rx_error    1-clock pulse: bit-stuffing error or packet not byte-aligned
//   line_state  synchronized {D+, D-}: 2'b10 = J, 2'b01 = K, 2'b00 = SE0
// ============================================================================

module usb_rx_phy (
    input  logic       clk,
    input  logic       rst,

    input  logic       dp_in,
    input  logic       dm_in,

    output logic [7:0] rx_data,
    output logic       rx_valid,
    output logic       rx_active,
    output logic       rx_error,
    output logic [1:0] line_state
);

    // ------------------------------------------------------------------------
    // 1. Synchronizer
    // dp_in and dm_in change at any time, not in step with clk. Two flip-flops
    // in a row stop a half-changed (metastable) value reaching the logic.
    // ------------------------------------------------------------------------
    logic [1:0] dp_sync, dm_sync;

    always_ff @(posedge clk) begin
        if (rst) begin
            dp_sync <= 2'b11;   // reset to J (idle)
            dm_sync <= 2'b00;
        end else begin
            dp_sync <= {dp_sync[0], dp_in};
            dm_sync <= {dm_sync[0], dm_in};
        end
    end

    logic dp_s, dm_s;
    assign dp_s       = dp_sync[1];
    assign dm_s       = dm_sync[1];
    assign line_state = {dp_s, dm_s};

    // ------------------------------------------------------------------------
    // 2. Bit timing recovery
    // phase counts clock cycles since the last change on D+ (0, 1, 2, 3, 0 ...).
    // A change on D+ marks a bit boundary, so phase restarts there.
    // We read the bit when phase == 1, which is near the middle of the bit,
    // far from both edges.
    // Only D+ is used for edges: D+ and D- never switch at exactly the same
    // instant, and using one wire avoids false edges from that skew.
    // ------------------------------------------------------------------------
    logic       dp_prev;
    logic [1:0] phase;
    logic       sample;     // 1 for one clock in the middle of every bit

    always_ff @(posedge clk) begin
        if (rst) begin
            dp_prev <= 1'b1;
            phase   <= 2'd0;
        end else begin
            dp_prev <= dp_s;
            if (dp_s != dp_prev)
                phase <= 2'd0;          // edge seen: restart bit timing
            else
                phase <= phase + 2'd1;  // wraps 3 -> 0 by itself
        end
    end

    assign sample = (phase == 2'd1);

    // Values at the sample point
    logic level;   // 1 = J, 0 = K (from D+ alone)
    logic se0;     // both lines low
    assign level = dp_s;
    assign se0   = ~dp_s & ~dm_s;

    // ------------------------------------------------------------------------
    // 3. NRZI decoding
    // USB sends a 0 as "line changes" and a 1 as "line stays the same".
    // level_prev holds the level from the previous sample point.
    // ------------------------------------------------------------------------
    logic level_prev;
    logic bit_val;
    assign bit_val = (level == level_prev);   // same = 1, changed = 0

    always_ff @(posedge clk) begin
        if (rst)
            level_prev <= 1'b1;               // idle is J
        else if (sample)
            level_prev <= level;
    end

    // ------------------------------------------------------------------------
    // 4. Packet framing
    //
    // S_IDLE      wait for SYNC. SYNC on the wire is KJKJKJKK, which decodes
    //             to 0000_0001: seven 0s then a 1. We accept it after at
    //             least 3 zeros then a 1, because the first edges may arrive
    //             before the bit timing has locked.
    // S_DATA      receive bits: remove stuffed bits, build bytes, watch for EOP.
    // S_WAIT_EOP  packet broke in the middle: ignore the rest until its EOP,
    //             so leftover bits are not mistaken for a new SYNC.
    // S_WAIT_J    packet ended: wait until the line is back to J (idle).
    //
    // Bit stuffing: after six 1s in a row the sender inserts a 0. We count
    // 1s in ones_cnt. After six 1s, the next bit must be a 0 and is dropped.
    // A 1 there means seven 1s in a row: a bit-stuffing error.
    // The spec counts the last bit of SYNC (a 1) toward this, so ones_cnt
    // starts at 1 when SYNC ends.
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] {
        S_IDLE     = 2'd0,
        S_DATA     = 2'd1,
        S_WAIT_EOP = 2'd2,
        S_WAIT_J   = 2'd3
    } state_t;

    state_t     state;
    logic [2:0] zero_cnt;   // zeros seen while looking for SYNC (saturates at 7)
    logic [2:0] ones_cnt;   // consecutive 1s, for bit stuffing
    logic [2:0] bit_cnt;    // bits collected in the current byte (0..7)
    logic [7:0] shreg;      // byte being built, LSB arrives first

    always_ff @(posedge clk) begin
        if (rst) begin
            state     <= S_IDLE;
            zero_cnt  <= 3'd0;
            ones_cnt  <= 3'd0;
            bit_cnt   <= 3'd0;
            shreg     <= 8'd0;
            rx_data   <= 8'd0;
            rx_valid  <= 1'b0;
            rx_active <= 1'b0;
            rx_error  <= 1'b0;
        end else begin
            // pulses last one clock
            rx_valid <= 1'b0;
            rx_error <= 1'b0;

            case (state)

                // ------------------------------------------------------------
                S_IDLE: begin
                    if (sample) begin
                        if (se0) begin
                            zero_cnt <= 3'd0;
                        end else if (bit_val == 1'b0) begin
                            if (zero_cnt != 3'd7)
                                zero_cnt <= zero_cnt + 3'd1;
                        end else begin
                            // a 1 after enough 0s = end of SYNC
                            if (zero_cnt >= 3'd3) begin
                                state     <= S_DATA;
                                rx_active <= 1'b1;
                                ones_cnt  <= 3'd1;   // SYNC's last bit was a 1
                                bit_cnt   <= 3'd0;
                            end
                            zero_cnt <= 3'd0;
                        end
                    end
                end

                // ------------------------------------------------------------
                S_DATA: begin
                    if (sample) begin
                        if (se0) begin
                            // EOP. A good packet ends exactly on a byte boundary.
                            if (bit_cnt != 3'd0)
                                rx_error <= 1'b1;
                            rx_active <= 1'b0;
                            state     <= S_WAIT_J;
                        end else if (ones_cnt == 3'd6) begin
                            // this bit follows six 1s: it must be a stuffed 0
                            if (bit_val == 1'b0) begin
                                ones_cnt <= 3'd0;    // drop it, keep receiving
                            end else begin
                                rx_error  <= 1'b1;   // seven 1s: broken packet
                                rx_active <= 1'b0;
                                state     <= S_WAIT_EOP;
                            end
                        end else begin
                            // normal data bit
                            ones_cnt <= bit_val ? ones_cnt + 3'd1 : 3'd0;
                            // new bit enters at the top, older bits shift down
                            shreg    <= {bit_val, shreg[7:1]};  // uses previous shreg
                            bit_cnt  <= bit_cnt + 3'd1;
                            if (bit_cnt == 3'd7) begin
                                // 8th bit: same expression as shreg above, so
                                // rx_data gets the finished byte in this clock.
                                // (shreg itself only holds it after the edge.)
                                rx_data  <= {bit_val, shreg[7:1]};  // uses previous shreg
                                rx_valid <= 1'b1;
                            end
                        end
                    end
                end

                // ------------------------------------------------------------
                S_WAIT_EOP: begin
                    // broken packet: skip everything until its EOP arrives
                    if (sample && se0)
                        state <= S_WAIT_J;
                end

                // ------------------------------------------------------------
                S_WAIT_J: begin
                    // stay here until the line is J again (end of EOP)
                    if (sample && !se0 && level == 1'b1) begin
                        state    <= S_IDLE;
                        zero_cnt <= 3'd0;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule