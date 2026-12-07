// ============================================================================
// usb_ep_state.sv
// The memory of each endpoint, kept between transactions.
//
// For each of the 4 endpoints (0 to 3) this module remembers:
//
//   in_ready    the driver filled IN buffer n, and it is not delivered yet
//   in_len      how many bytes the driver put in IN buffer n
//   in_toggle   label of the next data packet sent on n (0 = DATA0, 1 = DATA1)
//   out_ready   OUT buffer n was read by the driver and can be filled
//   out_toggle  label expected on the next data packet received on n
//
// These are changed from two sides:
//
//   The driver (1-clock command pulses, through the register block)
//     in_filled[n]       "I filled IN buffer n"       -> in_ready[n] = 1
//     out_done[n]        "I took the data from OUT n" -> out_ready[n] = 1
//     in_toggle_clr[n]   "start IN n from DATA0"      -> in_toggle[n] = 0
//     out_toggle_clr[n]  "start OUT n from DATA0"     -> out_toggle[n] = 0
//                        Only used when the PC asks to reset the endpoint
//                        (SET_CONFIGURATION, or CLEAR_FEATURE on an endpoint)
//     in_flush[n]        "forget the data waiting in  -> in_ready[n] = 0
//                         IN buffer n"
//
//   Why in_flush is needed: if the PC's ACK for IN data is lost, the data
//   stays waiting, to be sent again on the next IN (the PC spots the repeat
//   by its DATA0/DATA1 label and throws it away). But if the endpoint is
//   reset first (both sides back to DATA0), the PC would take that old data
//   as new: a duplicate. So whenever the driver resets an IN endpoint's
//   toggle, it also flushes it.
//
//   usb_sie (1-clock pulses, for endpoint ep)
//     in_acked           the PC ACKed our data  -> in_ready = 0, flip in_toggle
//     out_accepted       new data was stored    -> out_ready = 0, flip out_toggle
//     setup_seen         a SETUP arrived (EP0)  -> EP0 restarts: both toggles
//                                                  = DATA1, both buffers idle
//
//   A bus reset clears everything.
//   If both sides change the same flag in the same clock, usb_sie wins.
// ============================================================================

module usb_ep_state (
    input  logic        clk,
    input  logic        rst,
    input  logic        bus_reset,

    // ---- Commands from the driver (1-clock pulses) -----------------------
    // In the reg block: made from the driver's writes over AXI
    input  logic [3:0]  in_filled,         // bit n: IN buffer n is filled, send it
    input  logic [6:0]  in_filled_len,     // with in_filled: how many bytes
    input  logic [3:0]  out_done,          // bit n: driver took the data from OUT
                                           //   buffer n, it may receive again
    input  logic [3:0]  in_toggle_clr,     // bit n: next IN data on n is DATA0
    input  logic [3:0]  out_toggle_clr,    // bit n: next OUT data on n is DATA0
    input  logic [3:0]  in_flush,          // bit n: forget the data waiting in
                                           //   IN buffer n (it will not be sent)

    // ---- Updates from usb_sie (1-clock pulses, for endpoint ep) ----------
    input  logic [1:0]  ep,                // endpoint of the running transaction
    input  logic        in_acked,
    input  logic        out_accepted,
    input  logic        setup_seen,

    // ---- State, read by usb_sie ------------------------------------------
    // Buffer state, remembered here so the PC can be answered at once.
    // The driver does not need these: it knows what it filled and emptied,
    // and the ev_in_done / ev_out_done events tell it when that changes.
    output logic [3:0]  in_ready,          // bit n: driver filled IN buffer n, not yet
                                           //   delivered (set by in_filled, cleared on ACK)
    output logic [3:0]  out_ready,         // bit n: OUT buffer n is empty, may receive
                                           //   (set by out_done, cleared when data arrives)
    output logic [3:0]  in_toggle,         // bit n: next IN data on n uses DATA1 (1) or DATA0 (0)
    output logic [3:0]  out_toggle,        // bit n: next OUT data on n should be DATA1 (1) or DATA0 (0)
    output logic [6:0]  ep_in_len          // in_len of endpoint ep
);

    logic [6:0] in_len [0:3];

    assign ep_in_len = in_len[ep];

    always_ff @(posedge clk) begin
        if (rst || bus_reset) begin
            in_ready   <= 4'd0;
            out_ready  <= 4'd0;
            in_toggle  <= 4'd0;
            out_toggle <= 4'd0;
            in_len[0]  <= 7'd0;
            in_len[1]  <= 7'd0;
            in_len[2]  <= 7'd0;
            in_len[3]  <= 7'd0;
        end
        else begin
            // ----------------------------------------------------------------
            // Driver commands first ...
            // ----------------------------------------------------------------
            for (int n = 0; n < 4; n++) begin
                if (in_filled[n]) begin
                    in_ready[n] <= 1'b1;
                    in_len[n]   <= in_filled_len;   // copied now: in_filled_len
                end                                 // is shared by all endpoints
                if (out_done[n]) begin
                    out_ready[n] <= 1'b1;
                end
                if (in_toggle_clr[n]) begin
                    in_toggle[n] <= 1'b0;
                end
                if (out_toggle_clr[n]) begin
                    out_toggle[n] <= 1'b0;
                end
                if (in_flush[n]) begin
                    in_ready[n] <= 1'b0;            // after in_filled, so a flush
                end                                 //  wins(both can't arrive at the same time)
                                                    //Each command has its own address
            end

            // ----------------------------------------------------------------
            // ... then usb_sie's updates, so they win in the same clock
            // ----------------------------------------------------------------
            if (in_acked) begin
                in_ready[ep]  <= 1'b0;              // delivered: buffer free
                in_toggle[ep] <= ~in_toggle[ep];
            end
            if (out_accepted) begin
                out_ready[ep]  <= 1'b0;             // buffer now holds data
                out_toggle[ep] <= ~out_toggle[ep];
            end
            if (setup_seen) begin
                in_toggle[0]  <= 1'b1;              // next stages use DATA1
                out_toggle[0] <= 1'b1;
                in_ready[0]   <= 1'b0;              // a new SETUP cancels any
                out_ready[0]  <= 1'b0;              //   old transfer on EP0
            end
        end
    end

endmodule