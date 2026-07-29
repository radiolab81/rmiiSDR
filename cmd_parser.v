// =============================================================================
// cmd_parser.v
//
// Parst ASCII-Kommandos aus dem Kommando-Kanal (UDP-Port 5000) und setzt
// daraus die Konfigurationsregister fuer nachgeschaltete Module:
//
//   "rate 5"     -> rate_hz_o    = 5_000_000
//   "rate 10"    -> rate_hz_o    = 10_000_000
//   "rate 12.5"  -> rate_hz_o    = 12_500_000  (bis zu 2 Nachkommastellen)
//   "width 8"    -> width_is16_o = 0
//   "width 16"   -> width_is16_o = 1
//
// Annahme: jedes UDP-Datagramm auf Port 5000 enthaelt genau EIN Kommando
// (so, wie es in der Aufgabenstellung beschrieben ist). Ein optionales
// Zeilenende (\n oder \r) am Ende wird toleriert, ist aber nicht
// erforderlich.
//
// Die Zahl wird als reine ASCII-Ziffernfolge interpretiert (keine Vorzeichen,
// keine Exponentialschreibweise), was fuer den beschriebenen Anwendungsfall
// (Sample-Raten in MSps) ausreicht.
// =============================================================================

module cmd_parser (
    input  wire        clk,
    input  wire        rst_n,

    // Byte-Strom vom port_router.v (Kommando-Kanal)
    input  wire [7:0]  in_byte_i,
    input  wire        in_byte_vld_i,
    input  wire        in_sof_i,
    input  wire        in_eof_i,

    output reg  [31:0] rate_hz_o,       // Samplerate in Hz
    output reg         width_is16_o,    // 0 = 8 Bit, 1 = 16 Bit
    output reg         cfg_update_o,    // 1 Takt Puls, wenn ein Register uebernommen wurde

    output reg  [31:0] cmd_error_count_o
);

    // ASCII-Codes als lesbare Konstanten
    localparam [7:0] CHAR_a = 8'h61, CHAR_d = 8'h64, CHAR_e = 8'h65,
                      CHAR_h = 8'h68, CHAR_i = 8'h69, CHAR_r = 8'h72,
                      CHAR_t = 8'h74, CHAR_w = 8'h77, CHAR_SPACE = 8'h20,
                      CHAR_DOT = 8'h2E, CHAR_CR = 8'h0D, CHAR_LF = 8'h0A,
                      CHAR_0 = 8'h30, CHAR_9 = 8'h39;

    wire is_digit     = (in_byte_i >= CHAR_0) && (in_byte_i <= CHAR_9);
    wire [3:0] digit  = in_byte_i[3:0]; // gueltig nur wenn is_digit

    localparam [3:0]
        S_C0     = 4'd0,   // erstes Zeichen: 'r' oder 'w'
        S_R      = 4'd1,   // "r" gesehen, erwarte 'a'
        S_RA     = 4'd2,   // "ra" gesehen, erwarte 't'
        S_RAT    = 4'd3,   // "rat" gesehen, erwarte 'e'
        S_RATE   = 4'd4,   // "rate" gesehen, erwarte ' '
        S_W      = 4'd5,   // "w" gesehen, erwarte 'i'
        S_WI     = 4'd6,   // "wi" gesehen, erwarte 'd'
        S_WID    = 4'd7,   // "wid" gesehen, erwarte 't'
        S_WIDT   = 4'd8,   // "widt" gesehen, erwarte 'h'
        S_WIDTH  = 4'd9,   // "width" gesehen, erwarte ' '
        S_NUM    = 4'd10,  // Zahl wird eingelesen (Ganzzahl- und optional Nachkommateil)
        S_DONE   = 4'd11,  // fertig geparst, Rest des Datagramms wird ignoriert
        S_ERROR  = 4'd12;  // unbekanntes/fehlerhaftes Kommando, Rest wird ignoriert

    reg [3:0]  state;
    reg        cmd_is_rate;    // 1 = aktuelles Kommando ist "rate", 0 = "width"
    reg        in_decimals;    // 1 = wir befinden uns nach dem '.'
    reg [1:0]  dec_digit_idx;  // 0,1 = welche Nachkommastelle als naechstes
    reg [31:0] int_acc;        // Ganzzahlteil
    reg [31:0] dec_acc;        // vorberechneter Nachkommabeitrag (in Hz)
    reg        committed;      // Kommando fuer dieses Datagramm bereits uebernommen?

    // Terminator, der eine Zahl (und damit das Kommando) beendet, ohne
    // dass das Datagramm selbst zu Ende sein muss (z.B. \n am Zeilenende).
    wire is_terminator = (in_byte_i == CHAR_SPACE) || (in_byte_i == CHAR_CR) ||
                          (in_byte_i == CHAR_LF);

    // ---------------------------------------------------------------
    // WICHTIG - Bugfix (gleiche Ursache wie zuvor in ipv4_udp_rx.v):
    // ip_router.v / ipv4_udp_rx.v pulsen "in_sof_i" und "in_byte_vld_i"
    // fuer das allererste Byte eines neuen Datagramms IM SELBEN Takt.
    // Ein direktes case(state) bzw. die commit_now-Bedingung wuerden in
    // diesem Takt noch den ALTEN (vom vorherigen Kommando uebrig
    // gebliebenen) Registerwert von "state"/"committed" lesen - z.B.
    // S_NUM, falls das vorherige Kommando per EOF (ohne Terminator-
    // Byte) committet wurde. Das erste Zeichen des neuen Kommandos
    // wurde dadurch im S_NUM-Zweig stillschweigend verworfen (weder
    // Ziffer noch '.'), und das zweite Zeichen landete faelschlich in
    // S_C0 -> S_ERROR.
    //
    // Fix: state_cur/committed_cur bilden kombinatorisch den fuer
    // DIESEN Takt gueltigen Wert (S_C0 bzw. 0 bei in_sof_i, sonst der
    // Registerwert) und werden ausschliesslich dafuer in commit_now
    // und im case-Statement verwendet.
    // ---------------------------------------------------------------
    wire [3:0] state_cur     = in_sof_i ? S_C0  : state;
    wire       committed_cur = in_sof_i ? 1'b0  : committed;

    // Soll jetzt (in diesem Takt) das Kommando uebernommen werden?
    wire commit_now = (state_cur == S_NUM) && !committed_cur &&
                       (in_byte_vld_i ? is_terminator : in_eof_i);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state             <= S_C0;
            cmd_is_rate       <= 1'b0;
            in_decimals       <= 1'b0;
            dec_digit_idx     <= 2'd0;
            int_acc           <= 32'd0;
            dec_acc           <= 32'd0;
            committed         <= 1'b0;
            rate_hz_o         <= 32'd5_000_000; // sinnvoller Default: 5 MSps
            width_is16_o      <= 1'b0;          // Default: 8 Bit
            cfg_update_o      <= 1'b0;
            cmd_error_count_o <= 32'd0;
        end else begin
            cfg_update_o <= 1'b0; // Standard: Puls

            if (in_sof_i) begin
                // Neues Datagramm: Parser-Zustand zuruecksetzen
                // ("state" wird NICHT hier zugewiesen - das passiert
                // weiter unten einheitlich ueber state_cur, siehe
                // Bugfix-Kommentar oben)
                in_decimals   <= 1'b0;
                dec_digit_idx <= 2'd0;
                int_acc       <= 32'd0;
                dec_acc       <= 32'd0;
                committed     <= 1'b0;
            end

            // -----------------------------------------------------
            // Zahl uebernehmen (Terminator ODER Ende des Datagramms)
            // -----------------------------------------------------
            if (commit_now) begin
                committed    <= 1'b1;
                cfg_update_o <= 1'b1;
                if (cmd_is_rate) begin
                    rate_hz_o <= int_acc * 32'd1_000_000 + dec_acc;
                end else begin
                    if (int_acc == 32'd16) begin
                        width_is16_o <= 1'b1;
                    end else if (int_acc == 32'd8) begin
                        width_is16_o <= 1'b0;
                    end else begin
                        // ungueltiger Breitenwert: Register unveraendert lassen
                        cmd_error_count_o <= cmd_error_count_o + 32'd1;
                    end
                end
                if (in_byte_vld_i) begin
                    // Terminator war ein echtes Byte (nicht das eof selbst):
                    // restliche Bytes bis zum Datagrammende ignorieren.
                    state <= S_DONE;
                end
            end else if (in_byte_vld_i) begin
                case (state_cur)
                    // ---------------------------------------------
                    S_C0: begin
                        if (in_byte_i == CHAR_r) state <= S_R;
                        else if (in_byte_i == CHAR_w) state <= S_W;
                        else begin
                            state             <= S_ERROR;
                            cmd_error_count_o <= cmd_error_count_o + 32'd1;
                        end
                    end
                    S_R:   state <= (in_byte_i == CHAR_a) ? S_RA   : S_ERROR;
                    S_RA:  state <= (in_byte_i == CHAR_t) ? S_RAT  : S_ERROR;
                    S_RAT: state <= (in_byte_i == CHAR_e) ? S_RATE : S_ERROR;
                    S_RATE: begin
                        if (in_byte_i == CHAR_SPACE) begin
                            state       <= S_NUM;
                            cmd_is_rate <= 1'b1;
                        end else begin
                            state <= S_ERROR;
                        end
                    end
                    S_W:     state <= (in_byte_i == CHAR_i) ? S_WI    : S_ERROR;
                    S_WI:    state <= (in_byte_i == CHAR_d) ? S_WID   : S_ERROR;
                    S_WID:   state <= (in_byte_i == CHAR_t) ? S_WIDT  : S_ERROR;
                    S_WIDT:  state <= (in_byte_i == CHAR_h) ? S_WIDTH : S_ERROR;
                    S_WIDTH: begin
                        if (in_byte_i == CHAR_SPACE) begin
                            state       <= S_NUM;
                            cmd_is_rate <= 1'b0;
                        end else begin
                            state <= S_ERROR;
                        end
                    end

                    // ---------------------------------------------
                    S_NUM: begin
                        if (is_digit) begin
                            if (!in_decimals) begin
                                int_acc <= int_acc * 32'd10 + {28'd0, digit};
                            end else begin
                                case (dec_digit_idx)
                                    2'd0: dec_acc <= dec_acc + ({28'd0, digit} * 32'd100_000);
                                    2'd1: dec_acc <= dec_acc + ({28'd0, digit} * 32'd10_000);
                                    default: ; // weitere Nachkommastellen werden ignoriert
                                endcase
                                if (dec_digit_idx != 2'd2) begin
                                    dec_digit_idx <= dec_digit_idx + 2'd1;
                                end
                            end
                        end else if ((in_byte_i == CHAR_DOT) && !in_decimals) begin
                            in_decimals   <= 1'b1;
                            dec_digit_idx <= 2'd0;
                        end
                        // is_terminator wurde bereits oben ueber commit_now behandelt;
                        // sonstige unerwartete Zeichen werden schlicht ignoriert.
                    end

                    S_DONE, S_ERROR: begin
                        // Rest des Datagramms wird bis zum naechsten sof ignoriert
                    end

                    default: state <= S_C0;
                endcase
            end else if (in_sof_i) begin
                // Defensiver Fallback: sof ohne begleitendes Byte im selben
                // Takt (im aktuellen Systemdesign kommt das nicht vor, da
                // ipv4_udp_rx.v sof und das erste Byte immer gemeinsam
                // pulsed - siehe state_cur oben). Ohne diesen Zweig wuerde
                // "state" in so einem Takt gar nicht aktualisiert.
                state <= S_C0;
            end
        end
    end

endmodule
