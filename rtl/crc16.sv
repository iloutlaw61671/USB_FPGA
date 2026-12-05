// ============================================================================
// usb_crc16.sv
// CRC16 for USB data packets (DATA0, DATA1).
//
// The CRC16 is a 16-bit checksum of the data bytes, sent right after them
// (low byte first). It is fed one byte at a time, as bytes arrive or leave.
//
// Use when SENDING:
//   1. Pulse clear at the start of the packet.
//   2. Pulse valid with each data byte (not the PID).
//   3. After the last data byte, send crc_out[7:0], then crc_out[15:8].
//
// Use when RECEIVING:
//   1. Pulse clear at the start of the packet.
//   2. Pulse valid with every byte after the PID, INCLUDING the two CRC bytes
//      at the end.
//   3. Then crc_ok = 1 means the packet arrived without errors.
//      This works because running the CRC over the data plus its own correct
//      CRC always leaves the same fixed value in the register (16'hB001 in
//      this bit order). Any corruption leaves something else.
//
// The USB rules for CRC16 (USB 2.0 spec, section 8.3.5):
//   polynomial x^16 + x^15 + x^2 + 1, register starts as all 1s,
//   result is inverted before sending.
// The polynomial is written 0xA001 below because the register shifts toward
// bit 0 (first-sent bit first), which reverses the bit order of 0x8005.
// ============================================================================

module usb_crc16 (
    input  logic        clk,
    input  logic        rst,

    input  logic        clear,     // start a new packet
    input  logic        valid,     // data_in holds a byte to add
    input  logic [7:0]  data_in,

    output logic [15:0] crc_out,   // CRC to send: [7:0] first, then [15:8]
    output logic        crc_ok     // receive check: 1 = packet is good
);

    logic [15:0] crc;        // the running CRC register
    logic [15:0] crc_next;   // crc after adding data_in

    // Add one byte, bit 0 first (the order bits travel on the wire)
    always_comb begin
        crc_next = crc;
        for (int i = 0; i < 8; i++) begin
            if ((crc_next[0] ^ data_in[i]) == 1'b1) begin
                crc_next = (crc_next >> 1) ^ 16'hA001;
            end
            else begin
                crc_next = crc_next >> 1;
            end
        end
    end

    always_ff @(posedge clk) begin
        if (rst || clear) begin
            crc <= 16'hFFFF;                    // start as all 1s
        end
        else if (valid) begin
            crc <= crc_next;
        end
    end

    assign crc_out = ~crc;                      // invert before sending
    assign crc_ok  = (crc == 16'hB001);         // fixed leftover of a good packet

endmodule