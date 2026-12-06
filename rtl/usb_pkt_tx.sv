// ============================================================================
// usb_pkt_tx.sv
// USB packet sender: builds whole packets and feeds them to usb_tx_phy.
//
// A device only ever sends two kinds of packets:
//
//   Handshake  ACK / NAK / STALL           1 byte:  PID
//   Data       DATA0 / DATA1               PID | 0 to 64 data bytes | CRC16
//
// The layer above (the transaction engine) just says WHAT to send:
//   - send_hs   pulse, with hs_pid       -> sends that handshake
//   - send_data pulse, with data_pid and data_len -> sends a data packet
// This module builds the bytes (PID byte, data, CRC16) and hands them to
// usb_tx_phy one at a time. done pulses when the packet is fully on the wire.
//
// Where the data bytes come from:
//   This module puts the number of the data byte it needs on buf_idx
//   (0 = first data byte). The endpoint buffer answers with that byte on
//   buf_byte. A buffer that needs 1 clock to answer (block RAM) is fine:
//   a byte is only taken about 32 clocks after buf_idx changes.
// ============================================================================

module usb_pkt_tx
    import usb_pkg::*;
(
    input  logic        clk,
    input  logic        rst,

    // Commands from the transaction engine
    input  logic        send_hs,      // pulse: send a handshake
    input  logic [3:0]  hs_pid,       // PID_ACK, PID_NAK or PID_STALL
    input  logic        send_data,    // pulse: send a data packet
    input  logic [3:0]  data_pid,     // PID_DATA0 or PID_DATA1
    input  logic [6:0]  data_len,     // number of data bytes, 0 to 64

    // Endpoint buffer
    output logic [5:0]  buf_idx,      // which data byte is needed (0 = first)
    input  logic [7:0]  buf_byte,     // that byte, from the buffer

    // Status
    output logic        busy,         // 1 while a packet is being sent
    output logic        done,         // pulse: packet completely sent

    // To usb_tx_phy
    output logic [7:0]  tx_data,
    output logic        tx_valid,
    input  logic        tx_ready,
    input  logic        tx_active
);

    // ------------------------------------------------------------------------
    // States
    // S_IDLE      nothing to send. Wait for send_hs or send_data.
    // S_HS        handshake: waiting for usb_tx_phy to take the PID.
    // S_DATA      data packet: after each byte is taken, give the next one.
    // S_FINISH    all bytes given. Wait until usb_tx_phy has sent EOP.
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] {
        S_IDLE   = 2'd0,
        S_HS     = 2'd1,
        S_DATA   = 2'd2,
        S_FINISH = 2'd3
    } state_t;

    state_t state;

    // ------------------------------------------------------------------------
    // Inside a data packet: which part comes next after the current byte
    // NEXT_DATA     a data byte (or the CRC, if all data bytes are out)
    // NEXT_CRC_HI   the second CRC byte
    // NEXT_NOTHING  nothing: the packet is complete
    // ------------------------------------------------------------------------
    typedef enum logic [1:0] {
        NEXT_DATA    = 2'd0,
        NEXT_CRC_HI  = 2'd1,
        NEXT_NOTHING = 2'd2
    } next_t;

    next_t      next;
    logic [6:0] len;          // data_len, kept for the whole packet
    logic [6:0] sent;         // data bytes already given to usb_tx_phy
                              // can hold max 64 (7 bits, because 6 bits stop at 63)

    assign buf_idx = sent[5:0];   // the next data byte needed
                                  // last data index is 63 (0 to 63) so 6 bits needed

    // ------------------------------------------------------------------------
    // CRC16 of the data bytes
    // Cleared when a data packet starts, fed each data byte as it is given
    // to usb_tx_phy. crc_out is then the 2 bytes to send at the end.
    // ------------------------------------------------------------------------
    logic        crc_clear;
    logic        crc_feed;
    logic [15:0] crc_out;
    logic        crc_ok_unused;

    usb_crc16 u_crc16 (
        .clk     (clk),
        .rst     (rst),
        .clear   (crc_clear),
        .valid   (crc_feed),
        .data_in (tx_data),         // the byte just given to usb_tx_phy
        .crc_out (crc_out),
        .crc_ok  (crc_ok_unused)    // only used when receiving
    );

    // ------------------------------------------------------------------------
    // Main logic
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst) begin
            state     <= S_IDLE;
            next      <= NEXT_DATA;
            len       <= 7'd0;
            sent      <= 7'd0;
            tx_data   <= 8'd0;
            tx_valid  <= 1'b0;
            crc_clear <= 1'b0;
            crc_feed  <= 1'b0;
            done      <= 1'b0;
        end
        else begin
            // pulses last one clock
            crc_clear <= 1'b0;
            crc_feed  <= 1'b0;
            done      <= 1'b0;

            case (state)

                // ------------------------------------------------------------
                S_IDLE: begin
                    if (send_hs) begin
                        // Handshake: the whole packet is just the PID byte
                        tx_data  <= {~hs_pid, hs_pid};
                        tx_valid <= 1'b1;
                        state    <= S_HS;
                    end
                    else if (send_data) begin
                        // Data packet: start with the PID byte
                        tx_data   <= {~data_pid, data_pid};
                        tx_valid  <= 1'b1;
                        len       <= data_len;
                        sent      <= 7'd0;
                        next      <= NEXT_DATA;
                        crc_clear <= 1'b1;
                        state     <= S_DATA;
                    end
                end

                // ------------------------------------------------------------
                S_HS: begin
                    if (tx_ready) begin
                        // PID taken. Nothing follows it.
                        tx_valid <= 1'b0;
                        state    <= S_FINISH;
                    end
                end

                // ------------------------------------------------------------
                S_DATA: begin
                    if (tx_ready) begin
                        // usb_tx_phy took the current byte. Give the next one.
                        if (next == NEXT_DATA) begin
                            if (sent != len) begin
                                // next data byte, straight from the buffer
                                tx_data  <= buf_byte;
                                crc_feed <= 1'b1;        // add it to the CRC
                                sent     <= sent + 7'd1;
                            end
                            else begin
                                // all data bytes out: first CRC byte
                                tx_data <= crc_out[7:0];
                                next    <= NEXT_CRC_HI;
                            end
                        end
                        else if (next == NEXT_CRC_HI) begin
                            // second CRC byte
                            tx_data <= crc_out[15:8];
                            next    <= NEXT_NOTHING;
                        end
                        else begin
                            // second CRC byte was taken: packet complete
                            tx_valid <= 1'b0;
                            state    <= S_FINISH;
                        end
                    end
                end

                // ------------------------------------------------------------
                S_FINISH: begin
                    // usb_tx_phy is still sending the last byte and EOP.
                    // tx_active goes low when it has completely finished.
                    if (!tx_active) begin
                        done  <= 1'b1;
                        state <= S_IDLE;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    assign busy = (state != S_IDLE);

endmodule