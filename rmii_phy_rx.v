// =============================================================================
// rmii_phy_rx.v
//
// RMII physisches Empfangsmodul (Layer: PHY-nah).
//
// Wandelt den RMII-Empfangspfad (REF_CLK 50 MHz, CRS_DV, RXD[1:0]) in einen
// Byte-Strom um. Es findet HIER noch KEINE Ethernet-Rahmenerkennung statt
// (kein Preamble-/SFD-Scan) - das ist bewusst in eth_frame_rx.v ausgelagert,
// um die Module klein und einzeln testbar zu halten.
//
// RMII liefert pro REF_CLK-Takt 2 Bit (ein "Dibit"). Ein Oktett wird aus vier
// aufeinanderfolgenden Dibits zusammengesetzt, wobei das zuerst empfangene
// Dibit die niederwertigsten Bits des Oktetts bildet (Ethernet ueBERTraegt
// LSB-first). Der Trick mit dem Schieberegister {rxd, shift_reg[7:2]}
// realisiert genau diese Reihenfolge ohne Sonderfall fuer das erste Byte.
//
// Takt-Domäne: komplett synchron zu ref_clk. Der Uebergang in die
// System-Taktdomaene erfolgt separat ueber cdc_fifo_async.v.
//
// Reset: asynchron, aktiv-low (Standard fuer FPGA-IO-Zellen).
// =============================================================================

module rmii_phy_rx (
    input  wire       ref_clk,       // RMII REF_CLK, 50 MHz (Sender & Empfaenger-Takt)
    input  wire        rst_n,        // asynchroner Reset, aktiv-low, synchron zu ref_clk entprellt vom Top-Modul erwartet
    input  wire        crs_dv,       // RMII Carrier-Sense/Data-Valid (kombiniertes Signal)
    input  wire  [1:0] rxd,          // RMII Empfangsdaten, 2 Bit pro Takt

    output reg   [7:0] rx_byte,      // deserialisiertes Oktett, gueltig wenn rx_byte_vld = 1
    output reg          rx_byte_vld, // 1 Takt Puls je fertigem Oktett
    output reg          rx_active,   // 1 waehrend eine Traegeraktivitaet (CRS_DV) erkannt ist
    output reg          rx_frame_end // 1 Takt Puls, wenn CRS_DV nach einer aktiven Phase wieder auf 0 geht
);

    // Zaehler fuer die Position innerhalb des Oktetts (0..3). Bewusst 2 Bit
    // breit, damit der Ueberlauf 3 -> 0 automatisch und ohne Vergleichslogik
    // erfolgt.
    reg [1:0] dibit_cnt;
    // Die untersten 2 Bit von shift_reg werden nie direkt gelesen (das
    // fertige Byte wird stattdessen als {rxd, shift_reg[7:2]} gebildet,
    // siehe unten) - das ist beabsichtigt, Verilator meldet dies zurecht.
    /* verilator lint_off UNUSEDSIGNAL */
    reg [7:0] shift_reg;
    /* verilator lint_on UNUSEDSIGNAL */

    always @(posedge ref_clk or negedge rst_n) begin
        if (!rst_n) begin
            dibit_cnt    <= 2'd0;
            shift_reg    <= 8'h00;
            rx_byte      <= 8'h00;
            rx_byte_vld  <= 1'b0;
            rx_active    <= 1'b0;
            rx_frame_end <= 1'b0;
        end else begin
            // Standardwerte: beides sind reine 1-Takt-Pulse
            rx_byte_vld  <= 1'b0;
            rx_frame_end <= 1'b0;

            if (crs_dv) begin
                rx_active <= 1'b1;
                shift_reg <= {rxd, shift_reg[7:2]};

                if (dibit_cnt == 2'd3) begin
                    // Viertes und letztes Dibit dieses Oktetts ist da
                    rx_byte     <= {rxd, shift_reg[7:2]};
                    rx_byte_vld <= 1'b1;
                end

                dibit_cnt <= dibit_cnt + 2'd1; // 0,1,2,3,0,1,... (2-Bit-Wraparound)
            end else begin
                // Traeger weg: Ende des Rahmens erkennen und Ausrichtung
                // fuer den naechsten Rahmen zuruecksetzen.
                if (rx_active) begin
                    rx_frame_end <= 1'b1;
                end
                rx_active <= 1'b0;
                dibit_cnt <= 2'd0;
            end
        end
    end

endmodule
