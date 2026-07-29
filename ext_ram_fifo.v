// =============================================================================
// ext_ram_fifo.v
//
// Generalisierter Elastic-Buffer-FIFO, der als Speicher ein EXTERNES,
// synchrones RAM mit einfachem SRAM-artigem Interface benutzt (1 Takt
// Read-Latenz, ein Port, ein Zugriff pro Takt). Damit lassen sich auch
// mehrere 10-20 ms HF-Sample-Puffer realisieren, fuer die On-Chip-BRAM auf
// den meisten kleinen/mittleren FPGAs (Cyclone II/IV/10 etc.) zu knapp waere.
//
// Gedacht als Zwischenstation zwischen sample_assembler.v (Schreibseite,
// Standard Valid/Ready-Stream) und einem Verbraucher wie universal_dac.v
// (Leseseite, ebenfalls Valid/Ready).
//
// -----------------------------------------------------------------------
// Annahmen zum externen RAM (ram_*_o / ram_*_i):
//   - Ein Adressraum, ein Zugriff pro Taktzyklus (kein Burst-Protokoll).
//   - Schreiben: ram_we_o=1, ram_addr_o + ram_wdata_o gueltig im selben Takt,
//     vom RAM uebernommen mit der naechsten steigenden Flanke.
//   - Lesen: ram_re_o=1, ram_addr_o gueltig im selben Takt; ram_rdata_i ist
//     GENAU EINEN Takt spaeter gueltig (registrierter Lesepfad, wie z.B.
//     ein extern angeschlossenes ZBT-/Sync-SRAM oder ein einfacher Wrapper
//     um einen SDRAM-Controller mit Zeilenpuffer/Cache).
//   - Es kann pro Takt entweder gelesen ODER geschrieben werden (typisch
//     fuer einfache Single-Port-Speicher). Dieses Modul arbitriert das
//     selbst; Lesen hat Prioritaet, da die Leseseite (DAC) zeitkritisch
//     kontinuierlich bedient werden muss, waehrend die Schreibseite durch
//     den kleinen internen FIFO von sample_assembler.v ohnehin schon ein
//     paar Takte Puffer hat.
//
//   WICHTIG: Falls das tatsaechliche externe RAM (z.B. echtes SDRAM mit
//   Refresh/Burst) dieses einfache Interface nicht direkt bietet, muss ein
//   kleiner Adapter/Controller dazwischen, der genau dieses Protokoll nach
//   aussen bereitstellt (Adresse/Daten/we/re, 1 Takt Latenz, 1 Zugriff pro
//   Takt). Das ist bewusst so gehalten, damit dieses Modul unabhaengig von
//   der konkreten RAM-Technologie (SRAM, SDRAM, PSRAM, ...) bleibt.
// -----------------------------------------------------------------------
// =============================================================================

module ext_ram_fifo #(
    parameter DATA_WIDTH      = 16,   // Breite eines Elements (hier: ein Sample)
    parameter RAM_ADDR_WIDTH  = 17,   // RAM-Tiefe = 2**RAM_ADDR_WIDTH Elemente
                                       // Beispiel: 17 -> 131072 Samples.
                                       // Bei 16 Bit/Sample und 5 MSa/s Zielrate
                                       // ergibt das ca. 26 ms Puffer.
    parameter ALMOST_FULL_MARGIN  = 256,
    parameter ALMOST_EMPTY_MARGIN = 256
) (
    input  wire                     clk,
    input  wire                     rst_n,

    // ---------------- Schreibseite (von sample_assembler.v) ----------------
    input  wire [DATA_WIDTH-1:0]    wr_data_i,
    input  wire                     wr_valid_i,
    output wire                     wr_ready_o,

    // ---------------- Leseseite (zu universal_dac.v o.ae.) ------------------
    output wire [DATA_WIDTH-1:0]    rd_data_o,
    output wire                     rd_valid_o,
    input  wire                     rd_ready_i,

    // ---------------- Externes RAM (einfaches Sync-SRAM-Interface) ---------
    output wire [RAM_ADDR_WIDTH-1:0] ram_addr_o,
    output wire [DATA_WIDTH-1:0]     ram_wdata_o,
    output wire                      ram_we_o,
    output wire                      ram_re_o,
    input  wire [DATA_WIDTH-1:0]     ram_rdata_i,   // 1 Takt nach ram_re_o gueltig

    // ---------------- Status / Diagnose -------------------------------------
    output wire [RAM_ADDR_WIDTH:0]  fill_count_o,   // aktuell im Puffer (inkl. Skid)
    output wire                     almost_full_o,
    output wire                     almost_empty_o,
    output reg  [31:0]              overflow_count_o,   // Schreibversuch bei vollem Puffer
    output reg  [31:0]              underflow_count_o   // Lesewunsch bei leerem Puffer
);

    localparam DEPTH = (1 << RAM_ADDR_WIDTH);

    // -------------------------------------------------------------------
    // Zaehler-basierte FIFO-Buchhaltung (ein Taktdomaene, daher einfache
    // monoton wachsende Zaehler statt Gray-Code noetig):
    //   wr_count     : Anzahl bisher ins RAM geschriebener Elemente
    //   fetch_count  : Anzahl bisher aus dem RAM ausgelesener (angeforderter)
    //                  Elemente (Praefetch in den 2-tiefen Skid-Puffer)
    //   retire_count : Anzahl tatsaechlich an die Leseseite ausgelieferter
    //                  Elemente (aus dem Skid-Puffer entnommen)
    // Alle drei sind (RAM_ADDR_WIDTH+1)-Bit breit und laufen frei ueber;
    // Differenzen ergeben durch Zweierkomplement-Arithmetik trotzdem die
    // richtigen (nichtnegativen) Fuellstaende.
    // -------------------------------------------------------------------
    reg [RAM_ADDR_WIDTH:0] wr_count, fetch_count, retire_count;

    wire [RAM_ADDR_WIDTH:0] items_in_ram   = wr_count    - fetch_count; // noch nicht geholt
    wire [RAM_ADDR_WIDTH:0] fill_used      = wr_count    - retire_count; // gesamt im Puffer

    wire full  = (fill_used == DEPTH[RAM_ADDR_WIDTH:0]);
    assign fill_count_o   = fill_used;
    assign almost_full_o  = (fill_used  >= (DEPTH[RAM_ADDR_WIDTH:0] - ALMOST_FULL_MARGIN[RAM_ADDR_WIDTH:0]));
    assign almost_empty_o = (fill_used  <= ALMOST_EMPTY_MARGIN[RAM_ADDR_WIDTH:0]);

    // -------------------------------------------------------------------
    // 2-tiefer Skid-/Praefetch-Puffer auf der Leseseite: gleicht die
    // 1-Takt-Latenz des externen RAMs aus und liefert ein Standard-FWFT
    // Valid/Ready-Interface (Daten stehen an, sobald rd_valid_o=1, ohne
    // dass die Leseseite selbst auf die RAM-Latenz warten muss).
    // -------------------------------------------------------------------
    reg [DATA_WIDTH-1:0] skid_data0, skid_data1;
    reg                  skid_valid0, skid_valid1;
    reg                  fetch_pending;   // 1 Takt nach ram_re_o: Ergebnis kommt an

    wire skid_free_slots_gt0 = !(skid_valid0 && skid_valid1);
    // Praefetch nur anstossen, wenn noch ungelesene Daten im RAM liegen UND
    // im Skid-Puffer (inkl. bereits laufender Anfrage) noch Platz ist.
    wire can_issue_fetch = (items_in_ram != {(RAM_ADDR_WIDTH+1){1'b0}}) &&
                            skid_free_slots_gt0 && !fetch_pending;

    assign rd_valid_o = skid_valid0;
    assign rd_data_o  = skid_data0;
    wire   do_pop      = rd_valid_o && rd_ready_i;

    // -------------------------------------------------------------------
    // RAM-Port-Arbitrierung: Lesen (Praefetch) hat Prioritaet vor Schreiben,
    // da die Leseseite (kontinuierlicher DAC-Takt) zeitkritisch ist.
    // -------------------------------------------------------------------
    wire want_write   = wr_valid_i && !full;
    wire grant_fetch  = can_issue_fetch;
    wire grant_write  = want_write && !grant_fetch;

    assign wr_ready_o = grant_write;

    assign ram_re_o    = grant_fetch;
    assign ram_addr_o  = grant_fetch ? fetch_count[RAM_ADDR_WIDTH-1:0]
                                      : wr_count[RAM_ADDR_WIDTH-1:0];
    assign ram_we_o    = grant_write;
    assign ram_wdata_o = wr_data_i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_count         <= {(RAM_ADDR_WIDTH+1){1'b0}};
            fetch_count       <= {(RAM_ADDR_WIDTH+1){1'b0}};
            retire_count      <= {(RAM_ADDR_WIDTH+1){1'b0}};
            skid_valid0       <= 1'b0;
            skid_valid1       <= 1'b0;
            skid_data0        <= {DATA_WIDTH{1'b0}};
            skid_data1        <= {DATA_WIDTH{1'b0}};
            fetch_pending     <= 1'b0;
            overflow_count_o  <= 32'd0;
            underflow_count_o <= 32'd0;
        end else begin
            // ---- Schreibseite ----
            if (grant_write) begin
                wr_count <= wr_count + {{RAM_ADDR_WIDTH{1'b0}}, 1'b1};
            end
            if (wr_valid_i && full) begin
                overflow_count_o <= overflow_count_o + 32'd1; // Schreibversuch verworfen
            end

            // ---- Praefetch anstossen ----
            if (grant_fetch) begin
                fetch_count   <= fetch_count + {{RAM_ADDR_WIDTH{1'b0}}, 1'b1};
                fetch_pending <= 1'b1;
            end

            // ---- Praefetch-Ankunft und Pop gemeinsam behandeln (verhindert
            //      widerspruechliche Mehrfachzuweisungen auf die Skid-Register,
            //      falls beides im selben Takt passiert) ----
            if (fetch_pending) begin
                fetch_pending <= 1'b0;
            end

            if (do_pop) begin
                retire_count <= retire_count + {{RAM_ADDR_WIDTH{1'b0}}, 1'b1};
            end

            case ({fetch_pending, do_pop})
                2'b10: begin
                    // Nur Praefetch-Ergebnis kommt an, kein Pop diesen Takt
                    if (!skid_valid0) begin
                        skid_data0  <= ram_rdata_i;
                        skid_valid0 <= 1'b1;
                    end else begin
                        skid_data1  <= ram_rdata_i;
                        skid_valid1 <= 1'b1;
                    end
                end
                2'b01: begin
                    // Nur Pop, kein Praefetch-Ergebnis diesen Takt
                    if (skid_valid1) begin
                        skid_data0  <= skid_data1;
                        skid_valid0 <= 1'b1;
                        skid_valid1 <= 1'b0;
                    end else begin
                        skid_valid0 <= 1'b0;
                    end
                end
                2'b11: begin
                    // Praefetch-Ergebnis UND Pop im selben Takt: skid0 wird
                    // konsumiert, skid1 rutscht nach skid0, das neue Datum
                    // landet in skid1 (Reihenfolge bleibt FIFO-korrekt).
                    if (skid_valid1) begin
                        skid_data0  <= skid_data1;
                        skid_data1  <= ram_rdata_i;
                        skid_valid0 <= 1'b1;
                        skid_valid1 <= 1'b1;
                    end else begin
                        skid_data0  <= ram_rdata_i;
                        skid_valid0 <= 1'b1;
                        skid_valid1 <= 1'b0;
                    end
                end
                default: ; // 2'b00: nichts zu tun
            endcase

            if (rd_ready_i && !rd_valid_o) begin
                underflow_count_o <= underflow_count_o + 32'd1; // Abnehmer wollte, Puffer leer
            end
        end
    end

endmodule
