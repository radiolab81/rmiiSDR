// =============================================================================
// eth_frame_rx.v
//
// Ethernet-Rahmen-Parser (Schicht 2). Liest den Byte-Strom aus dem
// asynchronen CDC-FIFO (Ausgang von rmii_phy_rx.v ueber cdc_fifo_async.v)
// und extrahiert daraus den IP-Nutzlast-Byte-Strom.
//
// Ablauf je Rahmen:
//   1. Preamble (0x55 wiederholt) ueberlesen
//   2. Start-Frame-Delimiter (0xD5) erkennen
//   3. Ziel-MAC (6 Byte)   - optional gegen LOCAL_MAC filtern
//   4. Quell-MAC (6 Byte)  - wird nur ueberlesen
//   5. EtherType (2 Byte)  - nur 0x0800 (IPv4) wird weitergereicht
//   6. Nutzlast            - wird Byte fuer Byte weitergereicht
//   7. FCS (4 Byte)        - wird NICHT als Nutzlast weitergereicht
//
// Da Ethernet-II-Rahmen keine explizite Laengenangabe im MAC-Header tragen,
// ist zur Laufzeit nicht bekannt, wann die Nutzlast endet und die 4
// FCS-Bytes beginnen. Geloest wird dies mit einer klassischen 4-Byte
// Verzoegerungsleitung: ein Byte wird erst dann als Nutzlast weitergereicht,
// wenn bereits 4 juengere Bytes empfangen wurden. Die letzten 4 Bytes eines
// Rahmens werden dadurch NIE als Nutzlast ausgegeben, sondern verbleiben bis
// zum Rahmenende in der Verzoegerungsleitung - genau dort liegt dann die FCS.
//
// FCS-Pruefung: Wird als reine Diagnose mitgefuehrt (crc_error_o zaehlt
// Fehler), aber verwirft standardmaessig KEINE Rahmen. Das ist eine bewusste
// Entwurfsentscheidung: ein Fehler in der Restwert-Konstante wuerde damit
// nicht die gesamte Nutzdatenkette lahmlegen. Der Restwert sollte gegen
// einen realen Traffic-Mitschnitt (z.B. Wireshark) verifiziert werden, siehe
// Kommentar an der Vergleichsstelle unten.
// =============================================================================

module eth_frame_rx #(
    parameter        ENABLE_MAC_FILTER = 0,             // 1 = nur LOCAL_MAC/Broadcast akzeptieren
    parameter [47:0] LOCAL_MAC         = 48'h00_11_22_33_44_55
) (
    input  wire        clk,           // Systemtakt (sys_clk Domaene)
    input  wire        rst_n,

    // Byte-Strom aus dem CDC-FIFO (Lese-Interface, sys_clk Domaene)
    input  wire        fifo_empty,
    input  wire [8:0]  fifo_rd_data,  // Bit8 = End-of-Frame-Marker, Bit[7:0] = Byte
    output wire        fifo_rd_en,

    // IP-Nutzlast-Byte-Strom (an ipv4_udp_rx.v)
    output reg  [7:0]  ip_byte_o,
    output reg         ip_byte_vld_o,
    output reg         ip_sof_o,      // 1 Takt Puls: erstes Byte eines neuen IP-Pakets
    output reg         ip_eof_o,      // 1 Takt Puls: Rahmen zu Ende (IP-Paket komplett)

    // Diagnose
    output reg  [31:0] frame_count_o,
    output reg  [31:0] crc_error_count_o
);

    // ---------------------------------------------------------------
    // FIFO-Leseansteuerung: so oft wie moeglich lesen (1 Element/Takt).
    //
    // WICHTIG: fifo_rd_data ist bereits ein REGISTRIERTER Ausgang von
    // cdc_fifo_async (dort gilt: rd_data ist erst 1 Takt NACH rd_en
    // gueltig, siehe cdc_fifo_async.v). Es darf hier deshalb KEIN
    // weiteres Register auf fifo_rd_data folgen - das wuerde eine
    // zweite, zusaetzliche Taktverzoegerung einfuehren, waehrend der
    // zugehoerige Gueltigkeitspuls nur einmal verzoegert wird. Die
    // Folge waere ein Versatz von 1 Takt zwischen "gueltig"-Anzeige
    // und tatsaechlichen Daten - bei nicht-durchgehenden Lesezugriffen
    // (Normalfall hier, da RMII-Byterate << sys_clk) fuehrt das zu
    // verlorenen bzw. um ein Byte verschobenen Daten.
    //
    // Der Gueltigkeitspuls (data_vld) wird daher EINMAL registriert
    // (kompensiert exakt die 1-Takt-FIFO-Latenz), waehrend die Daten
    // selbst DIREKT (kombinatorisch) aus fifo_rd_data uebernommen
    // werden - beide beziehen sich so auf denselben Lesevorgang.
    // ---------------------------------------------------------------
    assign fifo_rd_en = !fifo_empty;

    reg data_vld;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            data_vld <= 1'b0;
        end else begin
            data_vld <= fifo_rd_en;
        end
    end

    wire        cur_eof  = data_vld && fifo_rd_data[8];
    wire        cur_vld  = data_vld && !fifo_rd_data[8];
    wire [7:0]  cur_byte = fifo_rd_data[7:0];

    // ---------------------------------------------------------------
    // Zustandsautomat
    // ---------------------------------------------------------------
    localparam [2:0]
        S_PREAMBLE = 3'd0,
        S_SFD      = 3'd1,
        S_DST_MAC  = 3'd2,
        S_SRC_MAC  = 3'd3,
        S_ETYPE    = 3'd4,
        S_PAYLOAD  = 3'd5,
        S_DROP     = 3'd6;

    reg [2:0] state;
    reg [2:0] byte_idx;          // Zaehler innerhalb MAC/EtherType-Feldern (0..5)
    // Hinweis zu den beiden folgenden Schieberegistern: das jeweils oberste
    // Byte wird nur "durchgeschoben" und nie direkt gelesen - der Vergleich
    // erfolgt stattdessen ueber {reg[..:0], cur_byte} im selben Takt, in dem
    // das letzte Byte des Feldes eintrifft. Verilator meldet das oberste
    // Byte daher (zurecht) als ungenutzt; das ist hier beabsichtigt.
    /* verilator lint_off UNUSEDSIGNAL */
    reg [47:0] dst_mac_sr;       // Schieberegister fuer die Ziel-MAC
    reg [15:0] ethertype_sr;
    /* verilator lint_on UNUSEDSIGNAL */
    reg        mac_ok;
    reg        payload_started;  // erstes Nutzlastbyte schon weitergereicht?

    // 4-Byte Verzoegerungsleitung fuer die FCS-Zurueckhaltung
    reg [7:0] dly0, dly1, dly2, dly3;
    reg [2:0] dly_cnt;           // 0..4, saettigt bei 4

    // Laufende CRC-32 Berechnung (Diagnose)
    reg  [31:0] crc_run;
    wire [31:0] crc_next;

    crc32_eth u_crc32 (
        .crc_in  (crc_run),
        .data_in (cur_byte),
        .crc_out (crc_next)
    );

    // Bekannter Restwert des reflektierten CRC-32 (Poly 0xEDB88320, Start
    // 0xFFFFFFFF) UEBER den kompletten Rahmen inklusive der eigenen FCS,
    // OHNE abschliessende Invertierung. Dieser Wert sollte anhand eines
    //
    // Empirisch verifiziert (siehe Python-Referenzmodell): fuehrt man den
    // rohen CRC-Registerlauf (Init 0xFFFFFFFF, KEINE XorOut-Invertierung
    // am Ende - exakt das, was crc_run hier tut) ueber beliebige
    // Nutzdaten plus deren eigene, little-endian angehaengte FCS aus,
    // ergibt sich unabhaengig von den Nutzdaten immer derselbe
    // Restwert 32'hDEBB20E3.
    localparam [31:0] CRC_MAGIC_RESIDUE = 32'hDEBB20E3;


    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state             <= S_PREAMBLE;
            byte_idx          <= 3'd0;
            dst_mac_sr        <= 48'd0;
            ethertype_sr      <= 16'd0;
            mac_ok            <= 1'b1;
            payload_started   <= 1'b0;
            dly0              <= 8'd0;
            dly1              <= 8'd0;
            dly2              <= 8'd0;
            dly3              <= 8'd0;
            dly_cnt           <= 3'd0;
            crc_run           <= 32'hFFFF_FFFF;
            ip_byte_o         <= 8'd0;
            ip_byte_vld_o     <= 1'b0;
            ip_sof_o          <= 1'b0;
            ip_eof_o          <= 1'b0;
            frame_count_o     <= 32'd0;
            crc_error_count_o <= 32'd0;
        end else begin
            // Standardwerte: reine Pulse
            ip_byte_vld_o <= 1'b0;
            ip_sof_o      <= 1'b0;
            ip_eof_o      <= 1'b0;

            if (cur_eof) begin
                // Rahmenende: nur relevant, falls wir tatsaechlich Nutzlast
                // weitergereicht haben (State war PAYLOAD).
                if (state == S_PAYLOAD) begin
                    ip_eof_o      <= 1'b1;
                    frame_count_o <= frame_count_o + 32'd1;
                    if (crc_run != CRC_MAGIC_RESIDUE) begin
                        crc_error_count_o <= crc_error_count_o + 32'd1;
                    end
                end
                // Zustand fuer den naechsten Rahmen zuruecksetzen
                state           <= S_PREAMBLE;
                byte_idx        <= 3'd0;
                dly_cnt         <= 3'd0;
                mac_ok          <= 1'b1;
                payload_started <= 1'b0;
                crc_run         <= 32'hFFFF_FFFF;
            end else if (cur_vld) begin
                case (state)
                    // ---------------------------------------------------
                    S_PREAMBLE: begin
                        if (cur_byte == 8'h55) begin
                            state <= S_SFD;
                        end
                        // andere Werte (Stoerungen vor der Praeambel)
                        // werden stillschweigend ignoriert.
                    end

                    S_SFD: begin
                        if (cur_byte == 8'hD5) begin
                            state      <= S_DST_MAC;
                            byte_idx   <= 3'd0;
                            crc_run    <= 32'hFFFF_FFFF;
                        end else if (cur_byte != 8'h55) begin
                            // weder weitere Praeambel noch SFD -> zurueck auf Anfang
                            state <= S_PREAMBLE;
                        end
                    end

                    // ---------------------------------------------------
                    S_DST_MAC: begin
                        crc_run    <= crc_next;
                        dst_mac_sr <= {dst_mac_sr[39:0], cur_byte};
                        if (byte_idx == 3'd5) begin
                            byte_idx <= 3'd0;
                            state    <= S_SRC_MAC;
                            if (ENABLE_MAC_FILTER) begin
                                mac_ok <= ({dst_mac_sr[39:0], cur_byte} == LOCAL_MAC) ||
                                          ({dst_mac_sr[39:0], cur_byte} == 48'hFF_FF_FF_FF_FF_FF);
                            end else begin
                                mac_ok <= 1'b1;
                            end
                        end else begin
                            byte_idx <= byte_idx + 3'd1;
                        end
                    end

                    // ---------------------------------------------------
                    S_SRC_MAC: begin
                        crc_run <= crc_next;
                        if (byte_idx == 3'd5) begin
                            byte_idx <= 3'd0;
                            state    <= S_ETYPE;
                        end else begin
                            byte_idx <= byte_idx + 3'd1;
                        end
                    end

                    // ---------------------------------------------------
                    S_ETYPE: begin
                        crc_run      <= crc_next;
                        ethertype_sr <= {ethertype_sr[7:0], cur_byte};
                        if (byte_idx == 3'd1) begin
                            byte_idx <= 3'd0;
                            dly_cnt  <= 3'd0;
                            if (mac_ok && ({ethertype_sr[7:0], cur_byte} == 16'h0800)) begin
                                state <= S_PAYLOAD;
                            end else begin
                                state <= S_DROP;
                            end
                        end else begin
                            byte_idx <= byte_idx + 3'd1;
                        end
                    end

                    // ---------------------------------------------------
                    S_PAYLOAD: begin
                        crc_run <= crc_next;

                        // 4-Byte Verzoegerungsleitung schieben
                        dly3 <= dly2;
                        dly2 <= dly1;
                        dly1 <= dly0;
                        dly0 <= cur_byte;

                        if (dly_cnt == 3'd4) begin
                            // aeltestes Byte der Leitung ist sicher Nutzlast
                            ip_byte_o     <= dly3;
                            ip_byte_vld_o <= 1'b1;
                            if (!payload_started) begin
                                ip_sof_o        <= 1'b1;
                                payload_started <= 1'b1;
                            end
                        end else begin
                            dly_cnt <= dly_cnt + 3'd1;
                        end
                    end

                    // ---------------------------------------------------
                    S_DROP: begin
                        // Rahmen mit falscher MAC/EtherType: nur auf
                        // Rahmenende warten, keine Weiterreichung.
                    end

                    default: state <= S_PREAMBLE;
                endcase
            end
        end
    end

endmodule
