// =============================================================================
// ipv4_udp_rx.v
//
// Parst den IP-Nutzlast-Byte-Strom von eth_frame_rx.v als IPv4-Paket und
// extrahiert daraus - falls es sich um UDP handelt - den UDP-Zielport und
// den reinen UDP-Nutzlast-Byte-Strom.
//
// Unterstuetzt / beachtet:
//   - variable IHL (IP-Header-Optionen werden ueberlesen)
//   - Protokollfeld muss UDP (17) sein, sonst wird das Paket verworfen
//   - fragmentierte Pakete (MF-Bit gesetzt oder Fragment-Offset != 0)
//     werden verworfen (Neuzusammensetzung ist bewusst nicht implementiert,
//     da GNU Radio UDP-Sinks ueblicherweise unfragmentierte Datagramme
//     passender Groesse senden)
//   - optionaler Zieladressfilter (ENABLE_IP_FILTER)
//
// NICHT geprueft (dokumentierte Vereinfachung):
//   - IP-Header-Pruefsumme
//   - UDP-Pruefsumme (bei IPv4 laut RFC 768 optional; 0x0000 bedeutet
//     "keine Pruefsumme verwendet", was GNU-Radio-UDP-Sinks typischerweise
//     senden)
// =============================================================================

module ipv4_udp_rx #(
    parameter        ENABLE_IP_FILTER = 0,
    parameter [31:0] LOCAL_IP         = {8'd192, 8'd168, 8'd1, 8'd10}
) (
    input  wire        clk,
    input  wire        rst_n,

    // Eingang: IP-Nutzlast-Byte-Strom von eth_frame_rx.v
    input  wire [7:0]  ip_byte_i,
    input  wire        ip_byte_vld_i,
    input  wire        ip_sof_i,
    input  wire        ip_eof_i,

    // Ausgang: UDP-Nutzlast-Byte-Strom
    output reg  [7:0]  udp_byte_o,
    output reg         udp_byte_vld_o,
    output reg         udp_sof_o,        // 1 Takt Puls: erstes Nutzlastbyte
    output reg         udp_eof_o,        // 1 Takt Puls: Datagramm komplett
    output reg  [15:0] udp_dst_port_o,   // gueltig ab udp_sof_o
    output reg  [15:0] udp_length_o,     // reine UDP-Nutzlastlaenge (ohne 8 Byte Header)

    output reg  [31:0] udp_pkt_count_o,
    output reg  [31:0] drop_count_o
);

    // ---------------------------------------------------------------
    // Laufender Byte-Offset innerhalb des IP-Pakets (0 = erstes Byte,
    // das "Version/IHL"-Feld)
    // ---------------------------------------------------------------
    reg [15:0] offset;
    reg [15:0] udp_off;         // = IHL * 4 = Beginn des UDP-Headers, in Byte

    reg        version_ok;
    reg        frag_ok;
    reg        proto_ok;
    reg        ip_filter_ok;
    reg        drop_pkt;

    reg [4:0]  frag_flags_hi;   // oberstes Byte von Flags/Fragment-Offset (Byte 6)
    // Wie bei dst_mac_sr in eth_frame_rx.v: das oberste Byte wird nur
    // durchgeschoben, der eigentliche Vergleich nutzt {dst_ip_sr[23:0], byte}.
    /* verilator lint_off UNUSEDSIGNAL */
    reg [31:0] dst_ip_sr;       // Schieberegister fuer Ziel-IP (Byte 16..19)
    /* verilator lint_on UNUSEDSIGNAL */

    reg [15:0] dst_port_sr;
    reg [15:0] udp_len_sr;
    reg [15:0] payload_remaining;
    reg        payload_active;  // 1, sobald wir im UDP-Nutzlastbereich sind

    // ---------------------------------------------------------------
    // WICHTIG - Bugfix: "offset" darf pro Takt nur EINMAL beschrieben
    // werden. Vorher gab es zwei nichtblockierende Zuweisungen auf
    // offset im selben always-Block (eine im ip_sof_i-Zweig auf 0,
    // eine im ip_byte_vld_i-Zweig auf offset+1). Da eth_frame_rx.v
    // ip_sof_i und ip_byte_vld_i fuer das allererste Byte eines neuen
    // Pakets IM SELBEN Takt pulsed, hat bei nichtblockierenden
    // Zuweisungen die zuletzt im Code stehende Zuweisung (offset+1)
    // gewonnen - der Reset auf 0 ging verloren. Ab dem zweiten Paket
    // lief "offset" dadurch mit einem falschen (naemlich dem alten,
    // fortgeschriebenen) Wert weiter, wodurch keiner der
    // Feld-Vergleiche (case(offset), udp_off+N) mehr traf und ab dem
    // zweiten Paket weder UDP-Header noch Nutzlast erkannt wurden.
    //
    // Fix: der fuer DIESEN Takt gueltige Offset (offset_cur) wird
    // kombinatorisch bestimmt (0 bei ip_sof_i, sonst der alte
    // Registerwert) und ausschliesslich darueber wird sowohl der
    // naechste Registerwert als auch jeder Vergleich in diesem Takt
    // gebildet - so gibt es nur noch eine einzige Zuweisung auf
    // "offset" pro Takt.
    // ---------------------------------------------------------------
    wire [15:0] offset_cur = ip_sof_i ? 16'd0 : offset;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            offset            <= 16'd0;
            udp_off           <= 16'd20;
            version_ok        <= 1'b1;
            frag_ok           <= 1'b1;
            proto_ok          <= 1'b1;
            ip_filter_ok      <= 1'b1;
            drop_pkt          <= 1'b0;
            frag_flags_hi     <= 5'd0;
            dst_ip_sr         <= 32'd0;
            dst_port_sr       <= 16'd0;
            udp_len_sr        <= 16'd0;
            payload_remaining <= 16'd0;
            payload_active    <= 1'b0;
            udp_byte_o        <= 8'd0;
            udp_byte_vld_o    <= 1'b0;
            udp_sof_o         <= 1'b0;
            udp_eof_o         <= 1'b0;
            udp_dst_port_o    <= 16'd0;
            udp_length_o      <= 16'd0;
            udp_pkt_count_o   <= 32'd0;
            drop_count_o      <= 32'd0;
        end else begin
            // Standardwerte: reine Pulse
            udp_byte_vld_o <= 1'b0;
            udp_sof_o      <= 1'b0;
            udp_eof_o      <= 1'b0;

            if (ip_sof_i) begin
                // Neues IP-Paket beginnt - Zustand zuruecksetzen
                // ("offset" wird NICHT hier zugewiesen - das passiert
                // weiter unten einheitlich ueber offset_cur, siehe
                // Bugfix-Kommentar oben)
                version_ok        <= 1'b1;
                frag_ok           <= 1'b1;
                proto_ok          <= 1'b1;
                ip_filter_ok      <= ENABLE_IP_FILTER ? 1'b0 : 1'b1;
                drop_pkt          <= 1'b0;
                payload_active    <= 1'b0;
                payload_remaining <= 16'd0;
            end

            if (ip_eof_i) begin
                if (payload_active) begin
                    udp_eof_o <= 1'b1;
                end
                payload_active <= 1'b0;
            end

            if (ip_byte_vld_i) begin
                // Einzige Zuweisung auf "offset" pro Takt: setzt bei
                // Paketstart korrekt auf 1 (Byte 0 wird ja in diesem
                // Takt bereits verarbeitet), sonst normales Weiterzaehlen.
                offset <= offset_cur + 16'd1;

                // -----------------------------------------------------
                // Feste IPv4-Header-Felder (Byte-Offsets 0..19)
                // -----------------------------------------------------
                case (offset_cur)
                    16'd0: begin
                        version_ok <= (ip_byte_i[7:4] == 4'd4);
                        udp_off    <= {10'd0, ip_byte_i[3:0], 2'b00}; // IHL * 4
                    end
                    16'd6: begin
                        frag_flags_hi <= ip_byte_i[4:0]; // Bit5=MF, Bit[4:0]=obere Frag-Offset-Bits
                    end
                    16'd7: begin
                        // Fragment nur akzeptieren, wenn MF=0 UND kompletter Offset=0
                        frag_ok <= (frag_flags_hi[4] == 1'b0) &&
                                   (frag_flags_hi[3:0] == 4'd0) &&
                                   (ip_byte_i == 8'd0);
                    end
                    16'd9: begin
                        proto_ok <= (ip_byte_i == 8'd17); // UDP
                    end
                    16'd16, 16'd17, 16'd18: begin
                        dst_ip_sr <= {dst_ip_sr[23:0], ip_byte_i};
                    end
                    16'd19: begin
                        if (ENABLE_IP_FILTER) begin
                            ip_filter_ok <= ({dst_ip_sr[23:0], ip_byte_i} == LOCAL_IP) ||
                                            ({dst_ip_sr[23:0], ip_byte_i} == 32'hFFFF_FFFF);
                        end
                    end
                    default: begin
                        // Byte 1..5, 8, 10..15, 20+ (IP-Optionen): keine Aktion
                        // noetig, wird nur ueberlesen.
                    end
                endcase

                // -----------------------------------------------------
                // UDP-Header (beginnt bei udp_off, Laenge variabel wegen
                // moeglicher IP-Optionen)
                // -----------------------------------------------------
                if (offset_cur == udp_off + 16'd2) begin
                    dst_port_sr[15:8] <= ip_byte_i;
                end else if (offset_cur == udp_off + 16'd3) begin
                    dst_port_sr[7:0] <= ip_byte_i;
                end else if (offset_cur == udp_off + 16'd4) begin
                    udp_len_sr[15:8] <= ip_byte_i;
                end else if (offset_cur == udp_off + 16'd5) begin
                    udp_len_sr[7:0] <= ip_byte_i;
                end else if (offset_cur == udp_off + 16'd7) begin
                    // letztes Byte der UDP-Pruefsumme: hier entscheiden wir,
                    // ob und wie die Nutzlast weitergereicht wird.
                    drop_pkt <= !(version_ok && frag_ok && proto_ok && ip_filter_ok);

                    if (version_ok && frag_ok && proto_ok && ip_filter_ok) begin
                        udp_dst_port_o    <= {dst_port_sr[15:8], dst_port_sr[7:0]};
                        // UDP-Laenge enthaelt den 8 Byte UDP-Header mit;
                        // reine Nutzlastlaenge = udp_len - 8 (mit Sicherheitsgrenze).
                        udp_length_o      <= ({udp_len_sr[15:8], udp_len_sr[7:0]} > 16'd8) ?
                                             ({udp_len_sr[15:8], udp_len_sr[7:0]} - 16'd8) : 16'd0;
                        payload_remaining <= ({udp_len_sr[15:8], udp_len_sr[7:0]} > 16'd8) ?
                                             ({udp_len_sr[15:8], udp_len_sr[7:0]} - 16'd8) : 16'd0;
                        udp_pkt_count_o   <= udp_pkt_count_o + 32'd1;
                    end else begin
                        drop_count_o <= drop_count_o + 32'd1;
                    end
                end else if ((offset_cur >= udp_off + 16'd8) && !drop_pkt &&
                             (payload_remaining != 16'd0)) begin
                    // UDP-Nutzlast-Byte weiterreichen
                    udp_byte_o     <= ip_byte_i;
                    udp_byte_vld_o <= 1'b1;
                    if (!payload_active) begin
                        udp_sof_o      <= 1'b1;
                        payload_active <= 1'b1;
                    end
                    payload_remaining <= payload_remaining - 16'd1;
                end
            end
        end
    end

endmodule
