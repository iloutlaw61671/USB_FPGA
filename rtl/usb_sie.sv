// ============================================================================
// usb_sie.sv
// USB transaction engine (SIE = Serial Interface Engine).
//
// This is the "brain" of the controller: the two flowcharts, as a state
// machine. It answers every transaction the PC starts, using only what is
// ready in the endpoint buffers right now. It never waits for software: if
// something is not ready, it answers NAK and the PC simply asks again later.
//
//   SETUP or OUT (PC sends data to the device)
//     data packet damaged              -> send nothing (PC retries)
//     SETUP                            -> store the 8 bytes, ACK (always)
//     endpoint stalled                 -> STALL
//     buffer not free                  -> NAK
//     DATA0/DATA1 not the one expected -> ACK, but throw the data away
//                                         (it is a repeat of a packet we have)
//     otherwise                        -> store the data, ACK
//
//   IN (PC asks the device for data)
//     endpoint stalled                 -> STALL
//     no data loaded by the driver     -> NAK
//     otherwise                        -> send the data, wait for the PC's ACK
//                                         ACK arrives: done. No ACK: keep the
//                                         data and send it again next time.
//
// Helpers (separate modules):
//   usb_ep_state   remembers each endpoint's flags, toggles and lengths
//   usb_bus_watch  bus reset, suspend, SOF frame number
// ============================================================================

module usb_sie
    import usb_pkg::*;
#(
    parameter int TIMEOUT_CLKS = 120       // how long to wait for the PC's next packet
)
(
    input  logic        clk,
    input  logic        rst,
    input  logic        bus_reset,         // from usb_bus_watch: start over

    // ---- From usb_rx_phy -------------------------------------------------
    input  logic [1:0]  line_state,        // 2'b10 = J (idle), 2'b00 = SE0
    input  logic        rx_active,         // a packet is being received

    // ---- From usb_pkt_rx: what the PC sent -------------------------------
    input  logic        tok_valid,
    input  logic [3:0]  tok_pid,
    input  logic [6:0]  tok_addr,
    input  logic [3:0]  tok_endp,
    input  logic        hs_valid,
    input  logic [3:0]  hs_pid,
    input  logic        data_byte_valid,
    input  logic [7:0]  data_byte,
    input  logic        data_end,
    input  logic        data_ok,
    input  logic [3:0]  data_pid,
    input  logic [6:0]  data_len,

    // ---- To usb_pkt_tx: what to send back --------------------------------
    output logic        send_hs,           // pulse: send a handshake
    output logic [3:0]  send_hs_pid,       // ACK, NAK or STALL
    output logic        send_data,         // pulse: send a data packet
    output logic [3:0]  send_data_pid,     // DATA0 or DATA1
    output logic [6:0]  send_data_len,
    input  logic        tx_done,           // pulse: packet fully sent

    // ---- Endpoint buffers ------------------------------------------------
    // OUT side: received bytes are written here
    // Where to write in the BRAM
    output logic        out_wr_en,         // 1 = write out_wr_byte now
    output logic [1:0]  out_wr_ep,         // into which endpoint's buffer
    output logic [5:0]  out_wr_idx,        // at which position (0 to 63)
    output logic [7:0]  out_wr_byte,
    // IN side: usb_pkt_tx reads bytes from this endpoint's buffer
    output logic [1:0]  in_rd_ep,

    // ---- Device address and endpoint status, written by the driver --------
    //      (usb_sie only reads these; it never changes them)
    //      Registers: held in flip-flops in the register block, wired here
    input  logic [6:0]  dev_addr,          // this device's address
    input  logic [3:0]  ep_in_en,          // bit n = endpoint n IN side in use
    input  logic [3:0]  ep_out_en,         // bit n = endpoint n OUT side in use
    input  logic [3:0]  ep_in_stall,       // bit n = endpoint n IN side stalled
    input  logic [3:0]  ep_out_stall,      // bit n = endpoint n OUT side stalled

    // ---- Endpoint state, from usb_ep_state -------------------------------
    // Status of buffer (if driver has read or filled it)
    input  logic [3:0]  in_ready,          // bit n: IN buffer n holds data to send
    input  logic [3:0]  out_ready,         // bit n: OUT buffer n may receive
    input  logic [3:0]  in_toggle,         // bit n: next IN data on n is DATA1
    input  logic [3:0]  out_toggle,        // bit n: next OUT data on n should be DATA1
    input  logic [6:0]  ep_in_len,         // bytes in the IN buffer of endpoint ep

    // ---- Updates to usb_ep_state (1-clock pulses, for endpoint ep) -------
    // Feedback to reset ready signals
    output logic [1:0]  ep,                // endpoint of the running transaction
    output logic        in_acked,          // the PC ACKed our data
    output logic        out_accepted,      // new OUT data was stored
    output logic        setup_seen,        // a SETUP was stored (EP0)

    // ---- Events (1-clock pulses, become interrupts for the driver) -------
    //      Inform the driver that something happened
    output logic        ev_setup,          // 8 setup bytes are in OUT buffer 0
    output logic [3:0]  ev_out_done,       // bit n: data received into OUT buffer n
    output logic [6:0]  ev_out_len,        //   with ev_out_done: how many bytes
    output logic [3:0]  ev_in_done         // bit n: IN buffer n sent and ACKed
);

    // ------------------------------------------------------------------------
    // States
    // S_IDLE        wait for a token addressed to this device
    // S_RX_DATA     after SETUP or OUT: receive the PC's data packet
    // S_TURNAROUND  wait for the line to settle before answering
    // S_SEND_HS     send ACK, NAK or STALL
    // S_SEND_DATA   send a data packet (answer to IN)
    // S_WAIT_ACK    after sending data: wait for the PC's ACK
    // ------------------------------------------------------------------------
    typedef enum logic [2:0] {
        S_IDLE       = 3'd0,
        S_RX_DATA    = 3'd1,
        S_TURNAROUND = 3'd2,
        S_SEND_HS    = 3'd3,
        S_SEND_DATA  = 3'd4,
        S_WAIT_ACK   = 3'd5
    } state_t;

    state_t state;

    // What kind of transaction is running
    typedef enum logic [1:0] {
        K_SETUP = 2'd0,
        K_OUT   = 2'd1,
        K_IN    = 2'd2
    } kind_t;

    kind_t kind;

    localparam logic [1:0] LINE_J = 2'b10;

    // ------------------------------------------------------------------------
    // Is a token for this device, and for an endpoint it has (0 to 3)?
    // The token's endpoint field is 4 bits (0 to 15). The top 2 bits must be
    // 0, otherwise endpoint 6 (0110) would be mistaken for endpoint 2 (10).
    // ------------------------------------------------------------------------
    logic       tok_for_me;
    logic [1:0] tok_ep;
    assign tok_ep     = tok_endp[1:0];
    assign tok_for_me = tok_valid && (tok_addr == dev_addr) && (tok_endp[3:2] == 2'b00);

    // ------------------------------------------------------------------------
    // A packet just ended (rx_active went low)
    // ------------------------------------------------------------------------
    logic rx_active_prev;
    logic rx_ended;
    always_ff @(posedge clk) begin
        if (rst) begin
            rx_active_prev <= 1'b0;
        end
        else begin
            rx_active_prev <= rx_active;
        end
    end
    assign rx_ended = rx_active_prev && !rx_active;

    // ------------------------------------------------------------------------
    // Writing received bytes into the OUT buffer
    // Bytes are written as they arrive. wr_allowed is decided when the token
    // arrives: always for SETUP; for OUT only if the buffer is free and the
    // endpoint is not stalled (so unread data is never overwritten).
    // ------------------------------------------------------------------------
    logic       wr_allowed;
    logic [6:0] wr_cnt;          // bytes written in this packet

    assign out_wr_en   = (state == S_RX_DATA) && wr_allowed && data_byte_valid &&
                         (wr_cnt < 7'd64);
    assign out_wr_ep   = ep;
    assign out_wr_idx  = wr_cnt[5:0];
    assign out_wr_byte = data_byte;

    assign in_rd_ep    = ep;

    // ------------------------------------------------------------------------
    // Working notes for one transaction
    // ------------------------------------------------------------------------
    logic [7:0] timer;           // clocks waited for the PC's next packet
    logic [3:0] settle_cnt;      // clocks to wait to send the answer (ACK, NAK, STALL or data)
    logic [1:0] end_grace;       // clocks to wait to know if it was the expected data
                                 //   after the token of SETUP or OUT, or the ACK
                                 //   after the data we sent in an IN
    logic       resp_is_data;    // 1 = answer with a data packet, 0 = with a handshake
    logic [3:0] resp_pid;        // which handshake: ACK, NAK or STALL

    // ------------------------------------------------------------------------
    // Main state machine
    // ------------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (rst || bus_reset) begin
            state         <= S_IDLE;
            kind          <= K_IN;
            ep            <= 2'd0;
            wr_allowed    <= 1'b0;
            wr_cnt        <= 7'd0;
            timer         <= 8'd0;
            settle_cnt    <= 4'd0;
            end_grace     <= 2'd0;
            resp_is_data  <= 1'b0;
            resp_pid      <= PID_NAK;
            send_hs       <= 1'b0;
            send_hs_pid   <= PID_NAK;
            send_data     <= 1'b0;
            send_data_pid <= PID_DATA0;
            send_data_len <= 7'd0;
            in_acked      <= 1'b0;
            out_accepted  <= 1'b0;
            setup_seen    <= 1'b0;
            ev_setup      <= 1'b0;
            ev_out_done   <= 4'd0;
            ev_out_len    <= 7'd0;
            ev_in_done    <= 4'd0;
        end
        else begin
            // pulses last one clock
            send_hs      <= 1'b0;
            send_data    <= 1'b0;
            in_acked     <= 1'b0;
            out_accepted <= 1'b0;
            setup_seen   <= 1'b0;
            ev_setup     <= 1'b0;
            ev_out_done  <= 4'd0;
            ev_in_done   <= 4'd0;

            // ----------------------------------------------------------------
            // A token for this device arrived.
            // Normally this happens in S_IDLE. It can also arrive while waiting
            // for a data packet (the data never came) or while waiting for an
            // ACK (the ACK was lost). Either way the old transaction is over,
            // and the new token is answered right away. IN data that was not
            // ACKed stays loaded, and is sent again with the same DATA0/DATA1.
            // ----------------------------------------------------------------
            if (tok_for_me &&
                (state == S_IDLE || state == S_RX_DATA || state == S_WAIT_ACK)) begin
                state <= S_IDLE;   // unless a branch below starts something
                ep    <= tok_ep;

                if (tok_pid == PID_SETUP) begin
                    // SETUP only on endpoint 0. Always accepted.
                    if (tok_ep == 2'd0) begin
                        kind       <= K_SETUP;
                        wr_allowed <= 1'b1;
                        wr_cnt     <= 7'd0;
                        timer      <= 8'd0;
                        end_grace  <= 2'd0;
                        state      <= S_RX_DATA;
                    end
                end
                else if (tok_pid == PID_OUT) begin
                    // OUT: receive the data packet first, decide after
                    if (ep_out_en[tok_ep]) begin
                        kind       <= K_OUT;
                        wr_allowed <= out_ready[tok_ep] && !ep_out_stall[tok_ep];
                        wr_cnt     <= 7'd0;
                        timer      <= 8'd0;
                        end_grace  <= 2'd0;
                        state      <= S_RX_DATA;
                    end
                end
                else if (tok_pid == PID_IN) begin
                    // IN: answer straight away (after the turnaround)
                    if (ep_in_en[tok_ep]) begin
                        kind       <= K_IN;
                        settle_cnt <= 4'd0;
                        state      <= S_TURNAROUND;
                        if (ep_in_stall[tok_ep]) begin
                            resp_is_data <= 1'b0;
                            resp_pid     <= PID_STALL;
                        end
                        else if (!in_ready[tok_ep]) begin
                            resp_is_data <= 1'b0;
                            resp_pid     <= PID_NAK;
                        end
                        else begin
                            resp_is_data <= 1'b1;
                        end
                    end
                end
            end
            else begin
                case (state)

                    // --------------------------------------------------------
                    // Wait for a token (handled above)
                    // --------------------------------------------------------
                    S_IDLE: begin
                        // nothing to do: tokens are handled above
                    end

                    // --------------------------------------------------------
                    // After SETUP or OUT: receive the data packet, then decide
                    // --------------------------------------------------------
                    S_RX_DATA: begin
                        if (out_wr_en) begin
                            wr_cnt <= wr_cnt + 7'd1;
                        end

                        if (data_end) begin
                            resp_is_data <= 1'b0;
                            settle_cnt   <= 4'd0;

                            if (kind == K_SETUP) begin
                                // A SETUP's data must be a good DATA0 of 8 bytes
                                if (data_ok && data_pid == PID_DATA0 && data_len == 7'd8) begin
                                    setup_seen <= 1'b1;
                                    ev_setup   <= 1'b1;
                                    resp_pid   <= PID_ACK;
                                    state      <= S_TURNAROUND;
                                end
                                else begin
                                    state <= S_IDLE;        // damaged: stay silent
                                end
                            end
                            else begin
                                // OUT
                                if (!data_ok) begin
                                    state <= S_IDLE;        // damaged: stay silent
                                end
                                else if (ep_out_stall[ep]) begin
                                    resp_pid <= PID_STALL;
                                    state    <= S_TURNAROUND;
                                end
                                else if (!out_ready[ep]) begin
                                    resp_pid <= PID_NAK;
                                    state    <= S_TURNAROUND;
                                end
                                else if ((data_pid == PID_DATA1) != out_toggle[ep]) begin
                                    // repeat of a packet we already have:
                                    // ACK it so the PC moves on, but keep nothing
                                    resp_pid <= PID_ACK;
                                    state    <= S_TURNAROUND;
                                end
                                else begin
                                    // new data: keep it
                                    out_accepted    <= 1'b1;
                                    ev_out_done[ep] <= 1'b1;
                                    ev_out_len      <= data_len;
                                    resp_pid        <= PID_ACK;
                                    state           <= S_TURNAROUND;
                                end
                            end
                        end
                        else if (rx_ended || end_grace != 2'd0) begin
                            // A packet ended, but it was not a data packet:
                            // give usb_pkt_rx 2 clocks to report, then give up.
                            end_grace <= end_grace + 2'd1;
                            if (end_grace == 2'd2) begin
                                state <= S_IDLE;
                            end
                        end
                        else if (!rx_active) begin
                            // No packet started yet: wait, but not forever
                            timer <= timer + 8'd1;
                            if (timer == TIMEOUT_CLKS[7:0]) begin
                                state <= S_IDLE;
                            end
                        end
                    end

                    // --------------------------------------------------------
                    // Turnaround: the PC's packet has just ended. Wait until
                    // the line is back to J and has stayed J for 2 bit times
                    // (8 clocks), then answer.
                    // --------------------------------------------------------
                    S_TURNAROUND: begin
                        if (line_state != LINE_J) begin
                            settle_cnt <= 4'd0;
                        end
                        else if (settle_cnt != 4'd8) begin
                            settle_cnt <= settle_cnt + 4'd1;
                        end
                        else begin
                            if (resp_is_data) begin
                                send_data     <= 1'b1;
                                send_data_pid <= in_toggle[ep] ? PID_DATA1 : PID_DATA0;
                                send_data_len <= ep_in_len;
                                state         <= S_SEND_DATA;
                            end
                            else begin
                                send_hs     <= 1'b1;
                                send_hs_pid <= resp_pid;
                                state       <= S_SEND_HS;
                            end
                        end
                    end

                    // --------------------------------------------------------
                    S_SEND_HS: begin
                        if (tx_done) begin
                            state <= S_IDLE;
                        end
                    end

                    // --------------------------------------------------------
                    S_SEND_DATA: begin
                        if (tx_done) begin
                            timer     <= 8'd0;
                            end_grace <= 2'd0;
                            state     <= S_WAIT_ACK;
                        end
                    end

                    // --------------------------------------------------------
                    // After sending data: did the PC ACK it?
                    // --------------------------------------------------------
                    S_WAIT_ACK: begin
                        if (hs_valid && hs_pid == PID_ACK) begin
                            // Delivered: usb_ep_state frees the buffer and
                            // flips the toggle
                            in_acked       <= 1'b1;
                            ev_in_done[ep] <= 1'b1;
                            state          <= S_IDLE;
                        end
                        else if (rx_ended || end_grace != 2'd0) begin
                            // Something arrived, but no ACK: keep the data
                            end_grace <= end_grace + 2'd1;
                            if (end_grace == 2'd2) begin
                                state <= S_IDLE;
                            end
                        end
                        else if (!rx_active) begin
                            // Nothing arrived yet: wait, but not forever.
                            // On timeout the data stays loaded and is sent again
                            // on the next IN, with the same DATA0/DATA1.
                            timer <= timer + 8'd1;
                            if (timer == TIMEOUT_CLKS[7:0]) begin
                                state <= S_IDLE;
                            end
                        end
                    end

                    default: state <= S_IDLE;
                endcase
            end
        end
    end

endmodule