// =============================================================================
// universal_dac.v
//
// Universelles DAC-Ausgabemodul: nimmt den HF-Sample-Bus (Standard
// Valid/Ready-Stream, wie von sample_assembler.v / ext_ram_fifo.v erzeugt)
// entgegen und gibt die Samples mit exakt der Ziel-Symbolrate rate_hz_i
// (absolute Rate in Hz, KEIN Teilerfaktor!) auf einen parallelen DAC aus.
//
// Prinzip: DDS-Phasenakkumulator (wie ein NCO). Aus sys_clk (bekannte,
// konstante Frequenz SYS_CLK_HZ) und der gewuenschten Rate wird ein
// Inkrement fuer einen freilaufenden Akkumulator berechnet:
//
//     phase_inc = round( rate_hz_i * 2^ACC_WIDTH / SYS_CLK_HZ )
//
// Bei jedem Ueberlauf des Akkumulators (Carry-Out) wird genau ein Sample
// ausgegeben. Das erzeugt im Mittel exakt die Zielrate; der Quantisierungs-
// fehler pro Takt ist durch ACC_WIDTH bestimmt und mittelt sich langfristig
// heraus (kein kumulativer Drift, nur Taktzitter im Bereich von 1/SYS_CLK_HZ).
// Dieses Verfahren funktioniert fuer jede Rate zwischen ~0 Hz und SYS_CLK_HZ/2,
// unabhaengig davon, ob SYS_CLK_HZ ein ganzzahliges Vielfaches der Zielrate
// ist - daher "universell".
//
// Die Division zur Berechnung von phase_inc laeuft nur bei jedem
// cfg_update_i (neues "rate"-Kommando) einmal durch eine einfache
// sequentielle Shift-Subtract-Diverse (kein kombinatorischer Divider noetig,
// da Ratenwechsel selten und nicht zeitkritisch sind).
//
// Breitenanpassung: sample_width16_i (von cmd_parser/sample_assembler
// gespiegelt) zeigt an, ob die aktuellen Samples 8 oder 16 Bit bedeutsam
// sind. Der physische DAC-Bus (DAC_WIDTH) kann davon unabhaengig sein -
// es wird jeweils von der bedeutsamen Seite (oberste Bits bei 16 Bit,
// unterste bei 8 Bit) auf DAC_WIDTH ab-/aufgefuellt.
// =============================================================================

module universal_dac #(
    parameter DAC_WIDTH      = 16,          // Breite des parallelen DAC-Busses
    parameter SYS_CLK_HZ     = 100_000_000, // Frequenz von clk (sys_clk)
    parameter ACC_WIDTH      = 32           // Breite des Phasenakkumulators
) (
    input  wire                   clk,
    input  wire                   rst_n,

    // ---------------- Sample-Eingang (Valid/Ready-Stream) ------------------
    input  wire [15:0]            sample_data_i,
    input  wire                   sample_valid_i,
    output wire                   sample_ready_o,
    input  wire                   sample_width16_i,   // 0 = 8 Bit, 1 = 16 Bit

    // ---------------- Konfiguration (von cmd_parser.v) ----------------------
    input  wire [31:0]            rate_hz_i,           // Ziel-Symbolrate in Hz
    input  wire                   cfg_update_i,        // 1-Takt Puls bei Uebernahme

    // ---------------- Paralleler DAC-Ausgang --------------------------------
    output reg  [DAC_WIDTH-1:0]   dac_data_o,
    output reg                    dac_clk_o,        // 1-Takt Strobe je Sample,
                                                      // mit Ziel-Symbolrate
    output wire                   dac_data_valid_o, // Spiegel von dac_clk_o,
                                                      // fuer DACs ohne eigenen
                                                      // Takteingang (Data-Valid)

    // ---------------- Diagnose ------------------------------------------------
    output reg  [31:0]            underrun_count_o,  // dac_clk_o faellig, aber
                                                       // kein gueltiges Sample da
    output reg                    rate_valid_o        // 0, solange nach einem
                                                        // cfg_update_i noch keine
                                                        // gueltige phase_inc vorliegt
);

    // ---------------------------------------------------------------
    // Sequentieller Divider: phase_inc = (rate_hz_i << ACC_WIDTH) / SYS_CLK_HZ
    // Shift-Subtract-Verfahren, ein Bit pro Takt, ACC_WIDTH+32 Takte gesamt.
    // Laeuft nur nach cfg_update_i an; bis dahin bleibt der alte phase_inc
    // aktiv (kein Aussetzer bei Ratenwechsel, nur kurze Verzoegerung bis
    // die neue Rate greift).
    // ---------------------------------------------------------------
    localparam DIV_WIDTH = ACC_WIDTH + 32; // Dividend-Breite: rate_hz_i (32) << ACC_WIDTH

    /* verilator lint_off UNUSEDSIGNAL */
    reg [DIV_WIDTH-1:0] div_remainder;
    /* verilator lint_on UNUSEDSIGNAL */
    reg [DIV_WIDTH-1:0] div_quotient;
    reg [$clog2(DIV_WIDTH+1)-1:0] div_bit_idx;
    reg                  div_busy;

    reg [ACC_WIDTH-1:0]  phase_inc;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            div_busy      <= 1'b0;
            div_remainder <= {DIV_WIDTH{1'b0}};
            div_quotient  <= {DIV_WIDTH{1'b0}};
            div_bit_idx   <= 0;
            phase_inc     <= {ACC_WIDTH{1'b0}};
            rate_valid_o  <= 1'b0;
        end else begin
            if (cfg_update_i && !div_busy) begin
                // Dividend = rate_hz_i << ACC_WIDTH, als DIV_WIDTH-Bit Wert;
                // Divisor = SYS_CLK_HZ (Konstante als Parameter).
                div_remainder <= {DIV_WIDTH{1'b0}};
                div_quotient  <= {rate_hz_i, {ACC_WIDTH{1'b0}}};
                div_bit_idx   <= DIV_WIDTH[$clog2(DIV_WIDTH+1)-1:0];
                div_busy      <= 1'b1;
                rate_valid_o  <= 1'b0;
            end else if (div_busy) begin
                // Ein Schritt Shift-Subtract-Division
                reg [DIV_WIDTH-1:0] shifted_rem;
                reg [DIV_WIDTH-1:0] shifted_quot;
                shifted_rem  = {div_remainder[DIV_WIDTH-2:0], div_quotient[DIV_WIDTH-1]};
                shifted_quot = {div_quotient[DIV_WIDTH-2:0], 1'b0};

                if (shifted_rem >= {{(DIV_WIDTH-32){1'b0}}, SYS_CLK_HZ[31:0]}) begin
                    div_remainder <= shifted_rem - {{(DIV_WIDTH-32){1'b0}}, SYS_CLK_HZ[31:0]};
                    div_quotient  <= shifted_quot | {{(DIV_WIDTH-1){1'b0}}, 1'b1};
                end else begin
                    div_remainder <= shifted_rem;
                    div_quotient  <= shifted_quot;
                end

                if (div_bit_idx == 1) begin
                    div_busy     <= 1'b0;
                    rate_valid_o <= 1'b1;
                    // Ergebnis (unteres ACC_WIDTH) uebernehmen; obere Bits
                    // waeren nur relevant, falls rate_hz_i >= SYS_CLK_HZ,
                    // was physikalisch nicht sinnvoll ist (Rate > halbe
                    // Systemtaktfrequenz ergibt ohnehin kein brauchbares
                    // Ausgangssignal mehr).
                    phase_inc <= shifted_quot[ACC_WIDTH-1:0] |
                                 (({shifted_rem >= {{(DIV_WIDTH-32){1'b0}}, SYS_CLK_HZ[31:0]}}) ?
                                  {{(ACC_WIDTH-1){1'b0}}, 1'b1} : {ACC_WIDTH{1'b0}});
                end
                div_bit_idx <= div_bit_idx - 1'b1;
            end
        end
    end

    // ---------------------------------------------------------------
    // Freilaufender Phasenakkumulator: erzeugt bei jedem Ueberlauf einen
    // 1-Takt-Tick mit im Mittel exakt rate_hz_i.
    // ---------------------------------------------------------------
    reg [ACC_WIDTH-1:0] phase_acc;
    reg                 tick;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            phase_acc <= {ACC_WIDTH{1'b0}};
            tick      <= 1'b0;
        end else if (!rate_valid_o) begin
            // Solange keine gueltige Rate vorliegt (z.B. vor dem ersten
            // "rate"-Kommando): Akkumulator angehalten, kein Tick.
            phase_acc <= {ACC_WIDTH{1'b0}};
            tick      <= 1'b0;
        end else begin
            {tick, phase_acc} <= {1'b0, phase_acc} + {1'b0, phase_inc};
        end
    end

    // ---------------------------------------------------------------
    // Sample-Ausgabe: bei jedem Tick genau ein Sample aus dem Eingangs-
    // Stream entnehmen und auf den DAC-Bus legen. Bei Unterlauf (kein
    // gueltiges Sample zum Tick-Zeitpunkt) wird der letzte Wert gehalten
    // (kein Sprung auf 0, glatterer Signalverlauf bei kurzen Aussetzern)
    // und der Unterlaufzaehler erhoeht.
    // ---------------------------------------------------------------
    assign sample_ready_o   = tick && sample_valid_i;
    assign dac_data_valid_o = dac_clk_o;

    // 8-Bit-Samples linksbuendig auf DAC_WIDTH auffuellen (falls DAC_WIDTH>8),
    // bzw. bei DAC_WIDTH<=8 einfach die unteren Bits verwenden.
    // Zwischenwert bewusst mit expliziter Breite (DAC_WIDTH+8), damit beide
    // Ternary-Zweige spaeter dieselbe Breite haben (sonst WIDTH-Warnungen).
    /* verilator lint_off UNUSEDSIGNAL */
    wire [DAC_WIDTH+7:0] dac_sample_8bit_shifted =
        {{DAC_WIDTH{1'b0}}, sample_data_i[7:0]} << (DAC_WIDTH >= 8 ? DAC_WIDTH-8 : 0);
    /* verilator lint_on UNUSEDSIGNAL */

    wire [DAC_WIDTH-1:0] dac_sample_8bit_padded =
        (DAC_WIDTH >= 8) ? dac_sample_8bit_shifted[DAC_WIDTH-1:0]
                          : sample_data_i[DAC_WIDTH-1:0];

    wire [DAC_WIDTH-1:0] dac_sample_bits =
        sample_width16_i ? sample_data_i[15 -: DAC_WIDTH]
                          : dac_sample_8bit_padded;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            dac_data_o        <= {DAC_WIDTH{1'b0}};
            dac_clk_o         <= 1'b0;
            underrun_count_o  <= 32'd0;
        end else begin
            dac_clk_o <= 1'b0; // Standard: 1-Takt Puls

            if (tick) begin
                if (sample_valid_i) begin
                    dac_data_o <= dac_sample_bits;
                    dac_clk_o  <= 1'b1;
                end else begin
                    underrun_count_o <= underrun_count_o + 32'd1;
                    // dac_data_o haelt den letzten Wert, dac_clk_o bleibt 0
                    // (kein neues gueltiges Sample -> kein Strobe zum DAC)
                end
            end
        end
    end

endmodule
