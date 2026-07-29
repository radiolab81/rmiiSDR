// =============================================================================
// port_router.v
//
// Einfacher Demultiplexer: leitet den UDP-Nutzlast-Byte-Strom anhand des
// UDP-Zielports auf zwei getrennte Kanaele:
//   - SAMPLE_PORT (Standard 1234): HF-Sample-Strom
//   - CMD_PORT    (Standard 5000): ASCII-Kommandos ("rate ..", "width ..")
//
// udp_dst_port_o bleibt waehrend eines gesamten Datagramms stabil (wird von
// ipv4_udp_rx.v nur einmal am Header-Ende gesetzt), daher genuegt ein rein
// kombinatorischer Vergleich pro Byte.
// =============================================================================

module port_router #(
    parameter [15:0] SAMPLE_PORT = 16'd1234,
    parameter [15:0] CMD_PORT    = 16'd5000
) (
    input  wire        clk,
    input  wire        rst_n,

    input  wire [7:0]  udp_byte_i,
    input  wire        udp_byte_vld_i,
    input  wire        udp_sof_i,
    input  wire        udp_eof_i,
    input  wire [15:0] udp_dst_port_i,

    // Sample-Kanal (Port 1234)
    output reg  [7:0]  sample_ch_byte_o,
    output reg         sample_ch_vld_o,
    output reg         sample_ch_sof_o,
    output reg         sample_ch_eof_o,

    // Kommando-Kanal (Port 5000)
    output reg  [7:0]  cmd_ch_byte_o,
    output reg         cmd_ch_vld_o,
    output reg         cmd_ch_sof_o,
    output reg         cmd_ch_eof_o
);

    wire is_sample_port = (udp_dst_port_i == SAMPLE_PORT);
    wire is_cmd_port    = (udp_dst_port_i == CMD_PORT);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            sample_ch_byte_o <= 8'd0;
            sample_ch_vld_o  <= 1'b0;
            sample_ch_sof_o  <= 1'b0;
            sample_ch_eof_o  <= 1'b0;
            cmd_ch_byte_o    <= 8'd0;
            cmd_ch_vld_o     <= 1'b0;
            cmd_ch_sof_o     <= 1'b0;
            cmd_ch_eof_o     <= 1'b0;
        end else begin
            sample_ch_vld_o <= udp_byte_vld_i && is_sample_port;
            sample_ch_sof_o <= udp_sof_i      && is_sample_port;
            sample_ch_eof_o <= udp_eof_i      && is_sample_port;
            sample_ch_byte_o <= udp_byte_i;

            cmd_ch_vld_o <= udp_byte_vld_i && is_cmd_port;
            cmd_ch_sof_o <= udp_sof_i      && is_cmd_port;
            cmd_ch_eof_o <= udp_eof_i      && is_cmd_port;
            cmd_ch_byte_o <= udp_byte_i;
        end
    end

endmodule
