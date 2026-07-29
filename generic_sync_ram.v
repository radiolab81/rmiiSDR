// =============================================================================
// generic_sync_ram.v
//
// Referenz-/Default-Implementierung des einfachen synchronen RAM-Interfaces,
// das ext_ram_fifo.v erwartet (Adresse/Daten/we/re, 1 Takt Read-Latenz,
// ein Zugriff pro Takt). Als einfaches "reg mem[]"-Array beschrieben, wird
// das von jeder gaengigen FPGA-Synthese als On-Chip-BRAM inferiert.
//
// WICHTIG: Das ist bewusst nur eine Default-/Testimplementierung, damit die
// gesamte Kette (sample_assembler -> ext_ram_fifo -> universal_dac) sofort
// synthetisier- und simulierbar ist. Fuer die eigentlich gewuenschten
// 10-20 ms Pufferzeiten bei hohen Samplenraten reicht On-Chip-BRAM auf den
// meisten kleinen/mittleren FPGAs nicht aus (siehe urspruengliche
// Anforderung) - dafuer muss dieses Modul durch einen Adapter/Controller
// fuer echtes externes RAM (SRAM/SDRAM/PSRAM) ersetzt werden, der exakt
// dasselbe Interface nach aussen bereitstellt. Da rmii_udp_top.v nur gegen
// dieses Interface verdrahtet, ist der Austausch ein reiner Modul-Swap ohne
// Aenderungen an ext_ram_fifo.v, universal_dac.v oder dem Rest des Top-Moduls.
// =============================================================================

module generic_sync_ram #(
    parameter DATA_WIDTH = 16,
    parameter ADDR_WIDTH = 12
) (
    input  wire                    clk,

    input  wire [ADDR_WIDTH-1:0]   addr_i,
    input  wire [DATA_WIDTH-1:0]   wdata_i,
    input  wire                    we_i,
    input  wire                    re_i,
    output reg  [DATA_WIDTH-1:0]   rdata_o
);

    localparam DEPTH = (1 << ADDR_WIDTH);

    reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];

    always @(posedge clk) begin
        if (we_i) begin
            mem[addr_i] <= wdata_i;
        end
        if (re_i) begin
            rdata_o <= mem[addr_i];
        end
    end

endmodule
