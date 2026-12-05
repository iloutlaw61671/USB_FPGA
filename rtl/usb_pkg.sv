// ============================================================================
// usb_pkg.sv
// Shared USB constants, so every module uses the same names and values.
//
// PID = Packet ID, the first byte of every packet. Only the low 4 bits carry
// the type. The high 4 bits are the same 4 bits inverted, as an error check.
// Example: SETUP has PID 4'hD = 1101, so the full byte is 0010_1101 = 8'h2D.
// ============================================================================

package usb_pkg;

    // Tokens: sent by the host to start a transaction
    localparam logic [3:0] PID_OUT   = 4'h1;
    localparam logic [3:0] PID_IN    = 4'h9;
    localparam logic [3:0] PID_SOF   = 4'h5;   // start of frame, every 1 ms
    localparam logic [3:0] PID_SETUP = 4'hD;

    // Data packets
    localparam logic [3:0] PID_DATA0 = 4'h3;
    localparam logic [3:0] PID_DATA1 = 4'hB;

    // Handshakes
    localparam logic [3:0] PID_ACK   = 4'h2;
    localparam logic [3:0] PID_NAK   = 4'hA;
    localparam logic [3:0] PID_STALL = 4'hE;

endpackage