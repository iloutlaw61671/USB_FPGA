// ============================================================================
// usb_crc5.sv
// CRC5 for USB token packets (SETUP, IN, OUT, SOF).
//
// A token carries 11 bits after the PID: ADDR (7 bits) then ENDP (4 bits).
// The CRC5 is a 5-bit checksum of those 11 bits, sent right after them.
// The receiver computes the CRC5 of the 11 bits it got and compares it with
// the 5 CRC bits it got. Different = the token was corrupted on the wire.
//
// Bit order: everything here is in the order bits travel on the wire.
// data_in[0] is the first bit sent, crc_out[0] is the first CRC bit sent.
// That matches how usb_rx_phy builds bytes (first bit received = bit 0).
//
// The USB rules for CRC5 (USB 2.0 spec, section 8.3.5):
//   polynomial x^5 + x^2 + 1, register starts as all 1s,
//   result is inverted before sending.
// The polynomial is written 0x14 below because the register shifts toward
// bit 0 (first-sent bit first), which reverses the bit order of 0x05.
//
// Purely combinational: no clock. Result is ready in the same cycle.
// ============================================================================

module usb_crc5 (
    input  logic [10:0] data_in,   // {ENDP[3:0], ADDR[6:0]}, bit 0 sent first
    output logic [4:0]  crc_out    // CRC5 as sent, bit 0 sent first
);

    logic [4:0] crc;

    always_comb begin
        crc = 5'h1F;                            // start as all 1s
        for (int i = 0; i < 11; i++) begin
            if ((crc[0] ^ data_in[i]) == 1'b1) begin
                crc = (crc >> 1) ^ 5'h14;
            end
            else begin
                crc = crc >> 1;
            end
        end
        crc_out = ~crc;                         // invert before sending
    end

endmodule