// =============================================================================
// rmii_udp_top.v
//
// Top-Modul: RMII-Empfaenger -> Ethernet/IPv4/UDP-Parser -> Port-Router
//            -> Sample-Assembler (Port 1234) / Kommando-Parser (Port 5000)
//            -> RAM-Elastic-Buffer (ext_ram_fifo.v) -> Universeller DAC
//               (universal_dac.v), der mit der ueber "rate"-Kommando
//               gesetzten absoluten Zielrate (Hz, kein Teiler!) ausgibt.
//
// Zwei Takt-/Reset-Domaenen:
//   - ref_clk / ref_rst_n : RMII REF_CLK, 50 MHz (vom PHY oder vom FPGA
//                           erzeugt, je nach Beschaltung)
//   - sys_clk / sys_rst_n : interne Systemtaktdomaene, in der auch die
//                           nachgeschalteten HF-Verarbeitungsmodule laufen.
//                           Muss nicht mit ref_clk verwandt sein.
//
// Der gesamte Ethernet/IP/UDP-Parser sowie Sample-Assembler, Kommando-Parser,
// RAM-FIFO und DAC-Treiber laufen komplett in der sys_clk-Domaene; der
// Uebergang aus der RMII-Domaene erfolgt einmalig ueber den asynchronen
// FIFO (cdc_fifo_async.v).
//
// Externes RAM fuer den Elastic-Buffer (10-20 ms Ethernet-Pausen):
//   Per Parameter USE_INTERNAL_REF_RAM waehlbar:
//     1 (Default) : generic_sync_ram.v wird intern instanziiert (On-Chip-
//                   BRAM). Funktioniert sofort ohne externe Beschaltung,
//                   ist aber durch die BRAM-Groesse des FPGAs begrenzt -
//                   fuer die eigentlich gewuenschten 10-20 ms bei hohen
//                   Samplenraten i.d.R. NICHT ausreichend.
//     0           : Die RAM-Schnittstelle (ext_ram_addr_o/ext_ram_wdata_o/
//                   ext_ram_we_o/ext_ram_re_o/ext_ram_rdata_i) wird als
//                   Top-Level-Port herausgefuehrt; dort einen Adapter/
//                   Controller fuer echtes externes RAM (SRAM/SDRAM/PSRAM)
//                   anschliessen, der dasselbe einfache Sync-Interface
//                   bereitstellt (siehe ext_ram_fifo.v).
//
// Fuer den praktischen Einsatz an einem Cyclone II/IV/10-basierten FPGA:
//   - ref_clk kann direkt vom externen PHY (RMII REF_CLK Ausgang) kommen
//     oder von einer FPGA-PLL erzeugt und dem PHY zugefuehrt werden
//     (RMII erlaubt beides, je nach PHY-Baustein pruefen!).
//   - rst_n-Eingaenge sollten bereits extern/durch ein separates
//     Reset-Synchronisierungsmodul entprellt und je Taktdomaene
//     synchronisiert sein.
//   - SYS_CLK_HZ muss der tatsaechlichen sys_clk-Frequenz entsprechen,
//     sonst stimmt die vom DAC erzeugte Ausgaberate nicht.
// =============================================================================

module rmii_udp_top #(
    parameter        ENABLE_MAC_FILTER = 0,
    parameter [47:0] LOCAL_MAC         = 48'h00_11_22_33_44_55,
    parameter        ENABLE_IP_FILTER  = 0,
    parameter [31:0] LOCAL_IP          = {8'd192, 8'd168, 8'd1, 8'd10},
    parameter [15:0] SAMPLE_UDP_PORT   = 16'd1234,
    parameter [15:0] CMD_UDP_PORT      = 16'd5000,
    parameter        CDC_FIFO_AWIDTH   = 6,   // Tiefe des RMII->sys_clk CDC-FIFOs
    parameter        SAMPLE_FIFO_AWIDTH= 10,  // Tiefe des Sample-Ausgabe-FIFOs
                                               // im sample_assembler (kleiner
                                               // Vorpuffer, siehe dort)

    // -------- RAM-Elastic-Buffer (ext_ram_fifo.v) --------
    //parameter        RAM_ADDR_WIDTH     = 12,
    parameter        RAM_ADDR_WIDTH     = 17,  // Puffertiefe = 2**RAM_ADDR_WIDTH
                                               // Samples. Default 12 (4096
                                               // Samples) ist bewusst klein
                                               // gewaehlt, damit es mit
                                               // USE_INTERNAL_REF_RAM=1 auf
                                               // jedem FPGA sofort passt.
                                               // Fuer echte 10-20 ms Puffer
                                               // (z.B. 131072 Samples fuer
                                               // ~20ms @ 5 MSa/s) hochsetzen
                                               // und USE_INTERNAL_REF_RAM=0
                                               // mit echtem externen RAM
                                               // verwenden.
    parameter        USE_INTERNAL_REF_RAM = 1,// 1 = generic_sync_ram.v (BRAM)
                                               // 0 = externe RAM-Ports nutzen

    // -------- Universeller DAC-Treiber (universal_dac.v) --------
    parameter        DAC_WIDTH   = 16,        // Breite des parallelen DAC-Busses
    parameter        SYS_CLK_HZ  = 100_000_000 // tatsaechliche sys_clk-Frequenz (Hz)
) (
    // ---------------- RMII PHY Schnittstelle ----------------
    input  wire        ref_clk,
    input  wire        ref_rst_n,
    input  wire        crs_dv,
    input  wire [1:0]  rxd,

    // ---------------- Systemtakt-Domaene ----------------
    input  wire        sys_clk,
    input  wire        sys_rst_n,

    // Ausgehender HF-Sample-Bus fuer nachgeschaltete Verilog-Module
    //output wire [15:0] sample_data_o,
    //output wire        sample_valid_o,
    //input  wire        sample_ready_i,
    //output wire        sample_width16_o,   // 0 = 8 Bit, 1 = 16 Bit Samples

    // ---------------- Paralleler DAC-Ausgang (universal_dac.v) -------------
    output wire [DAC_WIDTH-1:0] dac_data_o,
    output wire        dac_clk_o,          // 1-Takt Strobe je Sample, mit der
                                            // per "rate"-Kommando gesetzten
                                            // Zielrate (sys_clk-synchron)
    output wire        dac_data_valid_o,   // Spiegel von dac_clk_o (fuer DACs
                                            // ohne eigenen Takteingang)
    output wire [31:0] dac_underrun_count_o,
    output wire        dac_rate_valid_o,   // 0, solange nach einem Ratenwechsel
                                            // die neue Rate noch nicht bereit ist

    // ---------------- RAM-Elastic-Buffer Diagnose ---------------------------
    output wire [RAM_ADDR_WIDTH:0] sample_buffer_fill_o,
    output wire        sample_buffer_almost_full_o,
    output wire        sample_buffer_almost_empty_o,
    output wire [31:0] sample_buffer_overflow_count_o,
    output wire [31:0] sample_buffer_underflow_count_o,

    // ---------------- Externe RAM-Schnittstelle (nur bei
    //                  USE_INTERNAL_REF_RAM = 0 tatsaechlich verwendet;
    //                  sonst bleiben diese Ports unbeschaltet/0) ------------
    output wire [RAM_ADDR_WIDTH-1:0] ext_ram_addr_o,
    output wire [15:0] ext_ram_wdata_o,
    output wire        ext_ram_we_o,
    output wire        ext_ram_re_o,
    // Nur bei USE_INTERNAL_REF_RAM=0 tatsaechlich verwendet (sonst treibt
    // generic_sync_ram intern ram_rdata); Lint-Warnung daher gezielt
    // unterdrueckt statt den Port fuer den Default-Fall zu verstecken.
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [15:0] ext_ram_rdata_i,
    /* verilator lint_on UNUSEDSIGNAL */

    // Konfigurationsregister (per "rate"/"width"-Kommando gesetzt)
    output wire [31:0] rate_hz_o,          // aktuelle Samplerate in Hz
    output wire        width_is16_o,       // Spiegel von sample_width16_o
    output wire        cfg_update_o,       // 1 Takt Puls bei jeder Uebernahme

    // Diagnose/Statistik (optional an ein Register-/Statusmodul anschliessen)
    output wire [31:0] eth_frame_count_o,
    output wire [31:0] eth_crc_error_count_o,
    output wire [31:0] udp_pkt_count_o,
    output wire [31:0] udp_drop_count_o,
    output wire [31:0] sample_overflow_count_o,
    output wire [31:0] cmd_error_count_o,

    // Zusaetzliche Diagnose
    output wire        rmii_link_active_o,     // 1 waehrend eine RMII-Traegeraktivitaet laeuft (ref_clk Domaene!)
    output reg  [31:0] cdc_overflow_count_o,    // ref_clk Domaene: verlorene Bytes durch vollen CDC-FIFO
    output wire [15:0] udp_last_length_o        // sys_clk Domaene: Nutzlastlaenge des zuletzt geparsten UDP-Datagramms
);

    // -----------------------------------------------------------
    // 1) RMII PHY-Empfang (ref_clk Domaene)
    // -----------------------------------------------------------
    wire [7:0] phy_byte;
    wire       phy_byte_vld;
    wire       phy_frame_end;
    wire       phy_active;

    assign rmii_link_active_o = phy_active; // Achtung: liegt in der ref_clk Domaene

    rmii_phy_rx u_rmii_phy_rx (
        .ref_clk      (ref_clk),
        .rst_n        (ref_rst_n),
        .crs_dv       (crs_dv),
        .rxd          (rxd),
        .rx_byte      (phy_byte),
        .rx_byte_vld  (phy_byte_vld),
        .rx_active    (phy_active),
        .rx_frame_end (phy_frame_end)
    );

    // -----------------------------------------------------------
    // 2) Taktdomaenenuebergang ref_clk -> sys_clk
    //    Bit 8 des FIFO-Wortes traegt die Rahmenende-Markierung.
    // -----------------------------------------------------------
    wire cdc_wr_en   = phy_byte_vld | phy_frame_end;
    wire [8:0] cdc_wr_data = phy_frame_end ? {1'b1, 8'h00} : {1'b0, phy_byte};
    wire cdc_full;

    // Zaehlt Bytes, die wegen eines vollen CDC-FIFOs verloren gegangen sind.
    // Bei korrekt dimensioniertem FIFO (>= 64 Byte Tiefe) und sys_clk deutlich
    // schneller als die Byte-Rate (12,5 MB/s bei 100 MBit/s RMII) sollte
    // dieser Zaehler im Betrieb bei 0 bleiben; ein Anstieg deutet auf zu
    // niedrige sys_clk-Frequenz oder einen zu kleinen FIFO hin.
    always @(posedge ref_clk or negedge ref_rst_n) begin
        if (!ref_rst_n) begin
            cdc_overflow_count_o <= 32'd0;
        end else if (cdc_wr_en && cdc_full) begin
            cdc_overflow_count_o <= cdc_overflow_count_o + 32'd1;
        end
    end

    wire       cdc_empty;
    wire [8:0] cdc_rd_data;
    wire       cdc_rd_en;

    cdc_fifo_async #(
        .DATA_WIDTH (9),
        .ADDR_WIDTH (CDC_FIFO_AWIDTH)
    ) u_cdc_fifo (
        .wr_clk   (ref_clk),
        .wr_rst_n (ref_rst_n),
        .wr_en    (cdc_wr_en),
        .wr_data  (cdc_wr_data),
        .wr_full  (cdc_full),

        .rd_clk   (sys_clk),
        .rd_rst_n (sys_rst_n),
        .rd_en    (cdc_rd_en),
        .rd_data  (cdc_rd_data),
        .rd_empty (cdc_empty)
    );

    // -----------------------------------------------------------
    // 3) Ethernet-Rahmen-Parser (sys_clk Domaene)
    // -----------------------------------------------------------
    wire [7:0] ip_byte;
    wire       ip_byte_vld, ip_sof, ip_eof;

    eth_frame_rx #(
        .ENABLE_MAC_FILTER (ENABLE_MAC_FILTER),
        .LOCAL_MAC         (LOCAL_MAC)
    ) u_eth_frame_rx (
        .clk               (sys_clk),
        .rst_n             (sys_rst_n),
        .fifo_empty        (cdc_empty),
        .fifo_rd_data      (cdc_rd_data),
        .fifo_rd_en        (cdc_rd_en),
        .ip_byte_o         (ip_byte),
        .ip_byte_vld_o     (ip_byte_vld),
        .ip_sof_o          (ip_sof),
        .ip_eof_o          (ip_eof),
        .frame_count_o     (eth_frame_count_o),
        .crc_error_count_o (eth_crc_error_count_o)
    );

    // -----------------------------------------------------------
    // 4) IPv4/UDP-Parser (sys_clk Domaene)
    // -----------------------------------------------------------
    wire [7:0]  udp_byte;
    wire        udp_byte_vld, udp_sof, udp_eof;
    wire [15:0] udp_dst_port;
    wire [15:0] udp_length;

    assign udp_last_length_o = udp_length;

    ipv4_udp_rx #(
        .ENABLE_IP_FILTER (ENABLE_IP_FILTER),
        .LOCAL_IP         (LOCAL_IP)
    ) u_ipv4_udp_rx (
        .clk             (sys_clk),
        .rst_n           (sys_rst_n),
        .ip_byte_i       (ip_byte),
        .ip_byte_vld_i   (ip_byte_vld),
        .ip_sof_i        (ip_sof),
        .ip_eof_i        (ip_eof),
        .udp_byte_o      (udp_byte),
        .udp_byte_vld_o  (udp_byte_vld),
        .udp_sof_o       (udp_sof),
        .udp_eof_o       (udp_eof),
        .udp_dst_port_o  (udp_dst_port),
        .udp_length_o    (udp_length),
        .udp_pkt_count_o (udp_pkt_count_o),
        .drop_count_o    (udp_drop_count_o)
    );

    // -----------------------------------------------------------
    // 5) Port-Router: Sample-Kanal (1234) vs. Kommando-Kanal (5000)
    // -----------------------------------------------------------
    wire [7:0] sample_ch_byte;
    wire       sample_ch_vld, sample_ch_sof, sample_ch_eof;
    wire [7:0] cmd_ch_byte;
    wire       cmd_ch_vld, cmd_ch_sof, cmd_ch_eof;

    port_router #(
        .SAMPLE_PORT (SAMPLE_UDP_PORT),
        .CMD_PORT    (CMD_UDP_PORT)
    ) u_port_router (
        .clk              (sys_clk),
        .rst_n            (sys_rst_n),
        .udp_byte_i       (udp_byte),
        .udp_byte_vld_i   (udp_byte_vld),
        .udp_sof_i        (udp_sof),
        .udp_eof_i        (udp_eof),
        .udp_dst_port_i   (udp_dst_port),
        .sample_ch_byte_o (sample_ch_byte),
        .sample_ch_vld_o  (sample_ch_vld),
        .sample_ch_sof_o  (sample_ch_sof),
        .sample_ch_eof_o  (sample_ch_eof),
        .cmd_ch_byte_o    (cmd_ch_byte),
        .cmd_ch_vld_o     (cmd_ch_vld),
        .cmd_ch_sof_o     (cmd_ch_sof),
        .cmd_ch_eof_o     (cmd_ch_eof)
    );

    // -----------------------------------------------------------
    // 6) Kommando-Parser (Port 5000): setzt rate_hz_o / width_is16_o
    // -----------------------------------------------------------
    cmd_parser u_cmd_parser (
        .clk               (sys_clk),
        .rst_n             (sys_rst_n),
        .in_byte_i         (cmd_ch_byte),
        .in_byte_vld_i     (cmd_ch_vld),
        .in_sof_i          (cmd_ch_sof),
        .in_eof_i          (cmd_ch_eof),
        .rate_hz_o         (rate_hz_o),
        .width_is16_o      (width_is16_o),
        .cfg_update_o      (cfg_update_o),
        .cmd_error_count_o (cmd_error_count_o)
    );
    
    /*
    // -----------------------------------------------------------
    // 7) Sample-Assembler (Port 1234): baut 8/16-Bit Samples zusammen
    //    und stellt sie als Valid/Ready-Bus fuer nachgeschaltete Module
    //    bereit.
    // -----------------------------------------------------------
    sample_assembler #(
        .ADDR_WIDTH (SAMPLE_FIFO_AWIDTH)
    ) u_sample_assembler (
        .clk               (sys_clk),
        .rst_n             (sys_rst_n),
        .in_byte_i         (sample_ch_byte),
        .in_byte_vld_i     (sample_ch_vld),
        .in_sof_i          (sample_ch_sof),
        .in_eof_i          (sample_ch_eof),
        .width_is16_i      (width_is16_o),
        .sample_data_o     (sample_data_o),
        .sample_valid_o    (sample_valid_o),
        .sample_ready_i    (sample_ready_i),
        .sample_width16_o  (sample_width16_o),
        .overflow_count_o  (sample_overflow_count_o)
    ); */

    // -----------------------------------------------------------
    // 7) Sample-Assembler (Port 1234): baut 8/16-Bit Samples zusammen
    //    und stellt sie als Valid/Ready-Bus fuer den nachgeschalteten
    //    RAM-Elastic-Buffer bereit.
    // -----------------------------------------------------------
    wire [15:0] asm_sample_data;
    wire        asm_sample_valid;
    wire        asm_sample_ready;
    wire        asm_sample_width16; // 0 = 8 Bit, 1 = 16 Bit Samples

    sample_assembler #(
        .ADDR_WIDTH (SAMPLE_FIFO_AWIDTH)
    ) u_sample_assembler (
        .clk               (sys_clk),
        .rst_n             (sys_rst_n),
        .in_byte_i         (sample_ch_byte),
        .in_byte_vld_i     (sample_ch_vld),
        .in_sof_i          (sample_ch_sof),
        .in_eof_i          (sample_ch_eof),
        .width_is16_i      (width_is16_o),
        .sample_data_o     (asm_sample_data),
        .sample_valid_o    (asm_sample_valid),
        .sample_ready_i    (asm_sample_ready),
        .sample_width16_o  (asm_sample_width16),
        .overflow_count_o  (sample_overflow_count_o)
    );

    // -----------------------------------------------------------
    // 8) RAM-Elastic-Buffer: puffert 10-20 ms Ethernet-Pausen auf einem
    //    externen (oder wahlweise internen Referenz-) RAM ab.
    // -----------------------------------------------------------
    wire [15:0] ram_sample_data;
    wire        ram_sample_valid;
    wire        ram_sample_ready;

    wire [RAM_ADDR_WIDTH-1:0] ram_addr;
    wire [15:0] ram_wdata;
    wire        ram_we;
    wire        ram_re;
    wire [15:0] ram_rdata;

    ext_ram_fifo #(
        .DATA_WIDTH     (16),
        .RAM_ADDR_WIDTH (RAM_ADDR_WIDTH)
    ) u_ext_ram_fifo (
        .clk               (sys_clk),
        .rst_n             (sys_rst_n),
        .wr_data_i         (asm_sample_data),
        .wr_valid_i        (asm_sample_valid),
        .wr_ready_o        (asm_sample_ready),
        .rd_data_o         (ram_sample_data),
        .rd_valid_o        (ram_sample_valid),
        .rd_ready_i        (ram_sample_ready),
        .ram_addr_o        (ram_addr),
        .ram_wdata_o       (ram_wdata),
        .ram_we_o          (ram_we),
        .ram_re_o          (ram_re),
        .ram_rdata_i       (ram_rdata),
        .fill_count_o      (sample_buffer_fill_o),
        .almost_full_o     (sample_buffer_almost_full_o),
        .almost_empty_o    (sample_buffer_almost_empty_o),
        .overflow_count_o  (sample_buffer_overflow_count_o),
        .underflow_count_o (sample_buffer_underflow_count_o)
    );

    assign ext_ram_addr_o  = ram_addr;
    assign ext_ram_wdata_o = ram_wdata;
    assign ext_ram_we_o    = ram_we;
    assign ext_ram_re_o    = ram_re;

    generate
        if (USE_INTERNAL_REF_RAM) begin : g_internal_ref_ram
            // On-Chip-BRAM-Referenzimplementierung, siehe Hinweis am Kopf
            // dieser Datei sowie in generic_sync_ram.v.
            generic_sync_ram #(
                .DATA_WIDTH (16),
                .ADDR_WIDTH (RAM_ADDR_WIDTH)
            ) u_generic_sync_ram (
                .clk     (sys_clk),
                .addr_i  (ram_addr),
                .wdata_i (ram_wdata),
                .we_i    (ram_we),
                .re_i    (ram_re),
                .rdata_o (ram_rdata)
            );
        end else begin : g_external_ram
            // Echtes externes RAM wird ueber ext_ram_rdata_i angeschlossen;
            // ext_ram_addr_o/wdata_o/we_o/re_o sind bereits oben herausgefuehrt.
            assign ram_rdata = ext_ram_rdata_i;
        end
    endgenerate

    // -----------------------------------------------------------
    // 9) Universeller DAC-Treiber: gibt die gepufferten Samples mit der
    //    absoluten Zielrate rate_hz_o (kein Teiler!) auf den parallelen
    //    DAC-Bus aus.
    // -----------------------------------------------------------
    universal_dac #(
        .DAC_WIDTH  (DAC_WIDTH),
        .SYS_CLK_HZ (SYS_CLK_HZ)
    ) u_universal_dac (
        .clk               (sys_clk),
        .rst_n             (sys_rst_n),
        .sample_data_i     (ram_sample_data),
        .sample_valid_i    (ram_sample_valid),
        .sample_ready_o    (ram_sample_ready),
        .sample_width16_i  (asm_sample_width16),
        .rate_hz_i         (rate_hz_o),
        .cfg_update_i      (cfg_update_o),
        .dac_data_o        (dac_data_o),
        .dac_clk_o         (dac_clk_o),
        .dac_data_valid_o  (dac_data_valid_o),
        .underrun_count_o  (dac_underrun_count_o),
        .rate_valid_o      (dac_rate_valid_o)
    );

endmodule
