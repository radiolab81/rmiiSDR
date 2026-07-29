// =============================================================================
// crc32_eth.v
//
// Ein-Byte-pro-Takt CRC-32 Aktualisierung fuer die Ethernet-Pruefsumme (FCS).
// Verwendet den "reflektierten" Algorithmus (Polynom 0xEDB88320, LSB-first je
// Bit), wie er bei Ethernet/zlib/PKZIP ueblich ist. Initialwert 0xFFFFFFFF,
// finale Invertierung erfolgt AUSSERHALB dieses Moduls durch den Aufrufer
// (siehe eth_frame_rx.v), da die Pruefung erst nach dem letzten Byte
// sinnvoll ist.
//
// Reines kombinatorisches Modul (keine eigene Takt-/Reset-Logik), damit es
// sowohl fuer die laufende Berechnung als auch fuer Selbsttests wiederverwendet
// werden kann.
// =============================================================================

module crc32_eth (
    input  wire [31:0] crc_in,   // aktueller CRC-Zustand
    input  wire [7:0]  data_in,  // naechstes Datenbyte
    output wire [31:0] crc_out   // neuer CRC-Zustand nach Verarbeitung von data_in
);

    // Bitweise Abarbeitung des Bytes, LSB zuerst (Standard-Ethernet-Bitreihenfolge)
    function [31:0] crc32_next_byte;
        input [31:0] crc;
        input [7:0]  data;
        reg   [31:0] c;
        reg   [7:0]  d;
        integer      i;
        reg          lsb;
        begin
            c = crc;
            d = data;
            for (i = 0; i < 8; i = i + 1) begin
                lsb = c[0] ^ d[0];
                c   = c >> 1;
                if (lsb) begin
                    c = c ^ 32'hEDB88320;
                end
                d = d >> 1;
            end
            crc32_next_byte = c;
        end
    endfunction

    assign crc_out = crc32_next_byte(crc_in, data_in);

endmodule
