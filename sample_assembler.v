// =============================================================================
// sample_assembler.v
//
// Nimmt den Byte-Strom des Sample-Kanals (UDP-Port 1234) entgegen und setzt
// ihn - abhaengig von der aktuell konfigurierten Datenbreite (width_is16_i,
// von cmd_parser.v) - zu 8- oder 16-Bit HF-Samples zusammen.
//
//   width_is16_i = 0: jedes Byte ist ein eigenstaendiges 8-Bit Sample
//                     (wird unsigned in die unteren 8 Bit von sample_data
//                     eingetragen, obere 8 Bit = 0)
//   width_is16_i = 1: je zwei Bytes bilden ein 16-Bit Sample. Es wird
//                     Little-Endian angenommen (erstes Byte = niederwertiges
//                     Byte), wie es GNU Radios "interleaved short" UDP-Sink
//                     auf einer x86-Plattform ueblicherweise erzeugt.
//
// Die Byte-Paar-Ausrichtung wird bei jedem neuen UDP-Datagramm (sof) neu
// synchronisiert, damit ein eventuell verlorenes Datagramm nicht zu einer
// dauerhaften Verschiebung um ein Byte fuehrt.
//
// Die fertigen Samples werden in einen kleinen synchronen FIFO geschrieben
// und stehen auf der Leseseite als Standard-Valid/Ready-Stream fuer
// nachgeschaltete Module bereit. Ein Ueberlauf wird gezaehlt, aber die
// aeltesten Daten werden nicht verworfen (neue Schreibversuche bei vollem
// FIFO werden schlicht ignoriert - "letzte Daten gewinnen" waere fuer einen
// kontinuierlichen HF-Strom keine sinnvolle Alternative).
// =============================================================================

module sample_assembler #(
    parameter ADDR_WIDTH = 10          // FIFO-Tiefe = 2**ADDR_WIDTH Samples
) (
    input  wire        clk,
    input  wire        rst_n,

    // Byte-Strom vom port_router.v (Sample-Kanal)
    input  wire [7:0]  in_byte_i,
    input  wire        in_byte_vld_i,
    input  wire        in_sof_i,
    input  wire        in_eof_i,

    // Konfiguration von cmd_parser.v
    input  wire        width_is16_i,   // 0 = 8 Bit, 1 = 16 Bit

    // Ausgehender Sample-Bus (Valid/Ready-Stream) fuer nachgeschaltete Module
    output wire [15:0] sample_data_o,
    output wire        sample_valid_o,
    input  wire        sample_ready_i,
    output wire        sample_width16_o,  // Spiegel von width_is16_i, sample-synchron

    output reg  [31:0] overflow_count_o
);

    // ---------------------------------------------------------------
    // Byte-zu-Sample Zusammensetzung
    // ---------------------------------------------------------------
    reg        byte_pair_msb_pending; // 1 = das naechste Byte ist das High-Byte
    reg [7:0]  low_byte_hold;

    reg [15:0] fifo_wr_data;
    reg        fifo_wr_en;
    wire       fifo_wr_ack;           // = !fifo_full beim Schreibversuch

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            byte_pair_msb_pending <= 1'b0;
            low_byte_hold         <= 8'd0;
            fifo_wr_data          <= 16'd0;
            fifo_wr_en            <= 1'b0;
        end else begin
            fifo_wr_en <= 1'b0; // Standard: Puls

            if (in_sof_i) begin
                // Neue Paketgrenze: Byte-Paar-Ausrichtung neu starten
                byte_pair_msb_pending <= 1'b0;
            end

            if (in_eof_i && byte_pair_msb_pending) begin
                // Datagramm endete mit einer ungeraden Byte-Anzahl im
                // 16-Bit-Modus (sollte bei korrekt konfiguriertem Sender
                // nicht vorkommen): das verwaiste Low-Byte wird verworfen,
                // statt ein falsches Sample zu bilden.
                byte_pair_msb_pending <= 1'b0;
            end

            if (in_byte_vld_i) begin
                if (!width_is16_i) begin
                    // 8-Bit-Modus: jedes Byte ein eigenes Sample
                    fifo_wr_data <= {8'h00, in_byte_i};
                    fifo_wr_en   <= 1'b1;
                end else begin
                    // 16-Bit-Modus: Byte-Paare zusammensetzen (LSB zuerst)
                    if (!byte_pair_msb_pending) begin
                        low_byte_hold         <= in_byte_i;
                        byte_pair_msb_pending <= 1'b1;
                    end else begin
                        fifo_wr_data          <= {in_byte_i, low_byte_hold};
                        fifo_wr_en            <= 1'b1;
                        byte_pair_msb_pending <= 1'b0;
                    end
                end
            end
        end
    end

    // Ueberlaufzaehler: ein Schreibversuch, der wegen vollem FIFO verworfen
    // wurde (siehe fifo_wr_ack von cdc-freiem synchronen FIFO unten).
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            overflow_count_o <= 32'd0;
        end else if (fifo_wr_en && !fifo_wr_ack) begin
            overflow_count_o <= overflow_count_o + 32'd1;
        end
    end

    // ---------------------------------------------------------------
    // Synchroner Ausgabe-FIFO (ein Takt, daher kein Gray-Code noetig)
    // ---------------------------------------------------------------
    localparam DEPTH = (1 << ADDR_WIDTH);

    reg [15:0] mem [0:DEPTH-1];
    reg [ADDR_WIDTH-1:0] wr_ptr, rd_ptr;
    reg [ADDR_WIDTH:0]   fill_cnt; // ein Bit extra fuer 0..DEPTH (inklusive voll)

    wire fifo_full  = (fill_cnt == DEPTH[ADDR_WIDTH:0]);
    wire fifo_empty = (fill_cnt == {(ADDR_WIDTH+1){1'b0}});

    assign fifo_wr_ack     = !fifo_full;
    wire   do_write        = fifo_wr_en && !fifo_full;
    wire   do_read         = sample_ready_i && !fifo_empty;

    assign sample_valid_o    = !fifo_empty;
    assign sample_data_o     = mem[rd_ptr];
    assign sample_width16_o  = width_is16_i;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr   <= {ADDR_WIDTH{1'b0}};
            rd_ptr   <= {ADDR_WIDTH{1'b0}};
            fill_cnt <= {(ADDR_WIDTH+1){1'b0}};
        end else begin
            if (do_write) begin
                mem[wr_ptr] <= fifo_wr_data;
                wr_ptr      <= wr_ptr + {{(ADDR_WIDTH-1){1'b0}}, 1'b1};
            end
            if (do_read) begin
                rd_ptr <= rd_ptr + {{(ADDR_WIDTH-1){1'b0}}, 1'b1};
            end
            case ({do_write, do_read})
                2'b10:   fill_cnt <= fill_cnt + {{ADDR_WIDTH{1'b0}}, 1'b1};
                2'b01:   fill_cnt <= fill_cnt - {{ADDR_WIDTH{1'b0}}, 1'b1};
                default: fill_cnt <= fill_cnt; // 00 oder 11: unveraendert
            endcase
        end
    end

endmodule
