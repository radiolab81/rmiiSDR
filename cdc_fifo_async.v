// =============================================================================
// cdc_fifo_async.v
//
// Generischer asynchroner FIFO fuer den Taktdomaenenuebergang zwischen der
// RMII REF_CLK-Domaene (50 MHz) und der internen Systemtakt-Domaene.
//
// Klassische Implementierung nach Cliff-Cummings-Schema mit Gray-codierten
// Schreib-/Lesezeigern und Doppel-Flipflop-Synchronisierung. Zwei getrennte,
// unabhaengige asynchrone Resets (wr_rst_n / rd_rst_n).
//
// DATA_WIDTH : Breite eines Elements (hier: 8 Bit fuer den Byte-Strom)
// ADDR_WIDTH : log2(Tiefe). Tiefe = 2**ADDR_WIDTH.
// =============================================================================

module cdc_fifo_async #(
    parameter DATA_WIDTH = 8,
    parameter ADDR_WIDTH = 6            // Tiefe = 64 Elemente
) (
    // Schreibseite (ref_clk Domaene)
    input  wire                    wr_clk,
    input  wire                    wr_rst_n,
    input  wire                    wr_en,
    input  wire [DATA_WIDTH-1:0]   wr_data,
    output wire                    wr_full,

    // Leseseite (sys_clk Domaene)
    input  wire                    rd_clk,
    input  wire                    rd_rst_n,
    input  wire                    rd_en,
    output reg  [DATA_WIDTH-1:0]   rd_data,
    output wire                    rd_empty
);

    localparam DEPTH = (1 << ADDR_WIDTH);

    // Speicherarray - synthetisiert i.d.R. als Block-RAM
    reg [DATA_WIDTH-1:0] mem [0:DEPTH-1];

    // Binaer- und Gray-Zeiger, je ein Bit breiter als ADDR_WIDTH fuer die
    // Voll/Leer-Erkennung (Wrap-Around-Bit).
    reg  [ADDR_WIDTH:0] wr_bin,  wr_gray;
    reg  [ADDR_WIDTH:0] rd_bin,  rd_gray;

    // Synchronisierte (2 FF) Gray-Zeiger der jeweils anderen Domaene
    reg  [ADDR_WIDTH:0] wr_gray_rd_sync1, wr_gray_rd_sync2; // in rd_clk Domaene
    reg  [ADDR_WIDTH:0] rd_gray_wr_sync1, rd_gray_wr_sync2; // in wr_clk Domaene

    // WICHTIG: wr_full/rd_empty werden bewusst NUR aus bereits registrierten
    // (aktuellen) Zeigern gebildet, nicht aus den "naechsten" Zeigerwerten.
    // Wuerde man wr_bin_next von wr_full abhaengig machen (Look-Ahead-Voll-
    // Erkennung) UND gleichzeitig wr_full aus wr_bin_next ableiten, entstuende
    // eine kombinatorische Ringabhaengigkeit (von Verilator als UNOPTFLAT
    // gemeldet). Die hier gewaehlte, einfachere Variante vermeidet das:
    // der Schreib-/Lesevollzug (do_write/do_read) wird mit dem AKTUELLEN
    // Voll-/Leer-Flag gegated, die Zeiger schreiten nur bei tatsaechlichem
    // Vollzug fort.
    // wr_full/rd_empty haengen NUR von den bereits registrierten (aktuellen)
    // Gray-Zeigern ab - dadurch entsteht keine Ringabhaengigkeit zu
    // wr_bin_next/rd_bin_next, die ihrerseits von do_write/do_read abhaengen.
    wire do_write = wr_en && !wr_full;
    wire do_read  = rd_en && !rd_empty;

    wire [ADDR_WIDTH:0] wr_bin_next  = wr_bin + {{ADDR_WIDTH{1'b0}}, do_write};
    wire [ADDR_WIDTH:0] wr_gray_next = (wr_bin_next >> 1) ^ wr_bin_next;

    wire [ADDR_WIDTH:0] rd_bin_next  = rd_bin + {{ADDR_WIDTH{1'b0}}, do_read};
    wire [ADDR_WIDTH:0] rd_gray_next = (rd_bin_next >> 1) ^ rd_bin_next;

    // -------------------------------------------------------------------
    // Schreibseite
    // -------------------------------------------------------------------
    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            wr_bin  <= {(ADDR_WIDTH+1){1'b0}};
            wr_gray <= {(ADDR_WIDTH+1){1'b0}};
        end else begin
            if (wr_en && !wr_full) begin
                mem[wr_bin[ADDR_WIDTH-1:0]] <= wr_data;
            end
            wr_bin  <= wr_bin_next;
            wr_gray <= wr_gray_next;
        end
    end

    // Lesezeiger (Gray) in die Schreibdomaene synchronisieren
    always @(posedge wr_clk or negedge wr_rst_n) begin
        if (!wr_rst_n) begin
            rd_gray_wr_sync1 <= {(ADDR_WIDTH+1){1'b0}};
            rd_gray_wr_sync2 <= {(ADDR_WIDTH+1){1'b0}};
        end else begin
            rd_gray_wr_sync1 <= rd_gray;
            rd_gray_wr_sync2 <= rd_gray_wr_sync1;
        end
    end

    // "Voll", wenn der aktuelle (bereits registrierte) Schreib-Gray-Wert dem
    // (in den obersten 2 Bit invertierten) synchronisierten Lese-Gray-Wert
    // entspricht. Bewusst KEIN Look-Ahead auf wr_gray_next, um die
    // Ringabhaengigkeit zu vermeiden - dies kostet lediglich einen Takt
    // "verspaetete" Voll-Erkennung, was bei DEPTH >= 8 fuer diesen
    // Anwendungsfall unkritisch ist.
    assign wr_full = (wr_gray == {~rd_gray_wr_sync2[ADDR_WIDTH:ADDR_WIDTH-1],
                                     rd_gray_wr_sync2[ADDR_WIDTH-2:0]});

    // -------------------------------------------------------------------
    // Leseseite
    // -------------------------------------------------------------------
    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            rd_bin   <= {(ADDR_WIDTH+1){1'b0}};
            rd_gray  <= {(ADDR_WIDTH+1){1'b0}};
            rd_data  <= {DATA_WIDTH{1'b0}};
        end else begin
            if (rd_en && !rd_empty) begin
                rd_data <= mem[rd_bin[ADDR_WIDTH-1:0]];
            end
            rd_bin  <= rd_bin_next;
            rd_gray <= rd_gray_next;
        end
    end

    // Schreibzeiger (Gray) in die Lesedomaene synchronisieren
    always @(posedge rd_clk or negedge rd_rst_n) begin
        if (!rd_rst_n) begin
            wr_gray_rd_sync1 <= {(ADDR_WIDTH+1){1'b0}};
            wr_gray_rd_sync2 <= {(ADDR_WIDTH+1){1'b0}};
        end else begin
            wr_gray_rd_sync1 <= wr_gray;
            wr_gray_rd_sync2 <= wr_gray_rd_sync1;
        end
    end

    // "Leer", wenn der aktuelle (bereits registrierte) Lese-Gray-Wert dem
    // synchronisierten Schreib-Gray-Wert entspricht (siehe Kommentar bei
    // wr_full zur bewussten Vermeidung von Look-Ahead-Ringabhaengigkeiten).
    assign rd_empty = (rd_gray == wr_gray_rd_sync2);

endmodule
