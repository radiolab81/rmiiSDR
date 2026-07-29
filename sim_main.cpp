// =============================================================================
// sim_main.cpp
//
// Verilator Testbench fuer das RMII-UDP-Topmodul (rmii_udp_top.v)
// 
// Funktionen:
//  - Generiert Ethernet-Frames nach IEEE 802.3 (Preamble, SFD, FCS, Padding)
//  - Baut vollstaendige IPv4/UDP-Pakete mit korrekten Headern/Pruefsummen
//  - Simuliert das PHY-RMII-Interface (2 Bit pro Taktzyklus, 50 MHz)
//  - Liest GNU Radio Samples aus 'input_samples.bin' (Port 1234)
//  - Sendet Konfigurations-Kommandos vorab (Port 5000)
//  - Erfasst den parallelen DAC-Ausgang (dac_data_o / dac_clk_o) am Ende der
//    Kette sample_assembler -> ext_ram_fifo -> universal_dac und schreibt
//    die ausgegebenen Samples binär in 'output_samples.bin'. Die Ausgabe
//    erfolgt dadurch mit der ueber "rate"-Kommando konfigurierten
//    Ziel-Symbolrate, NICHT mehr 1:1 getaktet mit dem Eingangsdatenstrom -
//    das ist beabsichtigt (Elastic-Buffer entkoppelt Eingang und Ausgang).
//  - Ueberwacht den RAM-Puffer-Fuellstand und wartet nach dem letzten
//    gesendeten Paket, bis der Puffer leergelaufen ist (mit Timeout).
//  - Exportiert eine VCD Trace-Datei zur Signalanalyse
// =============================================================================

#include <iostream>
#include <fstream>
#include <vector>
#include <queue>
#include <deque>
#include <cstdint>
#include <string>
#include <cstring>
#include <iomanip>
#include <verilated.h>
#include <verilated_vcd_c.h>
#include <sys/stat.h>
#include "Vrmii_udp_top.h"

// --- Konfiguration ---
uint64_t MAX_SIM_TIME = 500000000; // Maximale Simulationszeit (in ns, 500ms)
std::string INPUT_FILE  = "input_samples.bin"; // per --input/-i ueberschreibbar
const char* OUTPUT_FILE = "output_samples.bin";
const char* VCD_FILE = "trace.vcd";

// Per Kommandozeile konfigurierbar (Defaults entsprechen dem bisherigen
// festverdrahteten Verhalten):
int      cfg_width_bits = 16;  // --width 8 oder 16
double   cfg_rate       = 5;   // --rate <MSps>, wird als Dezimalzahl im
                                // "rate <value>"-Kommando an Port 5000 gesendet
bool     cfg_vcd_enable = true;  // --no-vcd deaktiviert das Tracing komplett
uint64_t cfg_vcd_max_mb = 500;   // --vcd-max-mb <N>: Tracing stoppt automatisch,
                                 // sobald trace.vcd diese Groesse erreicht
                                 // (0 = unbegrenzt). Verhindert, dass laengere
                                 // Laeufe versehentlich den Datentraeger fuellen.

// Standardmaessig wird der Eingangsdatenstrom (Port 1234, Sample-Payload)
// nicht als Burst mit RMII-Leitungsgeschwindigkeit gesendet, sondern mit
// der Zielrate (cfg_rate) gedrosselt eingespeist - so wie es eine echte
// Quelle (z.B. GNU Radio via UDP) machen wuerde, die ungefaehr mit der
// tatsaechlichen Samplerate sendet. Das ist wichtig, damit der RAM-Puffer
// nur das testet, wofuer er gedacht ist (kurze Aussetzer/Pausen abfangen),
// statt eine dauerhafte, strukturelle Ueberlast verdauen zu muessen (die
// kein Puffer der Welt loesen kann). Mit --burst laesst sich das alte
// Verhalten (alles sofort mit Leitungsgeschwindigkeit) wiederherstellen,
// z.B. um den Overflow-Schutz selbst gezielt zu testen.
bool     cfg_pace_enabled = true;   // --burst deaktiviert die Drosselung
double   cfg_pace_rate    = -1.0;   // --pace-rate <MSps>: eigene Sende-Rate,
                                     // falls abweichend von --rate (Default:
                                     // == cfg_rate, siehe Initialisierung
                                     // weiter unten nach dem Argument-Parsing)

// --- Simulierter Ethernet-Aussetzer (fuer den urspruenglichen Use-Case:
//     "10-20ms Pause vom Ethernet abpuffern") ---
// Bei rate==pace_rate (Quelle sendet exakt mit Zielrate) baut sich im
// Normalbetrieb praktisch KEIN Vorrat im RAM-Puffer auf - ein Aussetzer
// wuerde also sofort zum Underrun fuehren, unabhaengig von der Puffergroesse.
// Reale Systeme fahren deshalb mit einem kleinen staendigen Sendevorlauf
// (Latenz-Reserve). --headroom-ms simuliert genau das: die Quelle sendet
// so viel ms frueher, wie hier angegeben, wodurch sich ein entsprechender
// Vorrat im Puffer haelt, der dann einen Aussetzer abfedern kann.
double   cfg_headroom_ms   = 0.0;   // --headroom-ms <ms>
double   cfg_gap_ms        = 0.0;   // --gap-ms <ms>: Dauer des simulierten
                                     // Ethernet-Aussetzers (0 = kein Aussetzer)
double   cfg_gap_at_ms     = -1.0;  // --gap-at-ms <ms>: Zeitpunkt (in der
                                     // NOMINALEN, ungedrosselten Zeitachse
                                     // der Quelle) an dem der Aussetzer
                                     // beginnt. -1 = automatisch die Mitte
                                     // des Streams verwenden.

// Wie oft (in ns Sim-Zeit) die VCD-Dateigroesse geprueft wird. Ein stat()
// pro Takt waere unnoetig teuer, daher nur alle 100 us Sim-Zeit pruefen.
const uint64_t VCD_SIZE_CHECK_INTERVAL_NS = 100000;

// Takteigenschaften (in ns)
const uint64_t REF_CLK_PERIOD = 20; // 50 MHz (RMII)
const uint64_t SYS_CLK_PERIOD = 10; // 100 MHz (System)

// Wie lange (in ns Sim-Zeit) maximal auf das Leerlaufen des RAM-Puffers
// gewartet wird, nachdem das letzte Paket auf den RMII-Bus geschrieben
// wurde. Verhindert eine Endlos-Simulation, falls z.B. eine sehr niedrige
// Rate konfiguriert oder der Puffer versehentlich nie leer wird.
const uint64_t DRAIN_TIMEOUT_NS = 2000000000ULL; // 2 s

// Hilfsfunktion: Ethernet CRC-32 (FCS) berechnen
uint32_t calculate_crc32(const std::vector<uint8_t>& data) {
    uint32_t crc = 0xFFFFFFFF;
    for (uint8_t byte : data) {
        crc ^= byte;
        for (int i = 0; i < 8; ++i) {
            if (crc & 1) crc = (crc >> 1) ^ 0xEDB88320;
            else crc >>= 1;
        }
    }
    return crc ^ 0xFFFFFFFF;
}

// Baut ein fertiges UDP-Ethernet-Paket
std::vector<uint8_t> build_udp_packet(uint16_t dst_port, const std::vector<uint8_t>& payload) {
    std::vector<uint8_t> frame;

    // 1. MAC Destination (00:11:22:33:44:55 aus Verilog Default)
    frame.insert(frame.end(), {0x00, 0x11, 0x22, 0x33, 0x44, 0x55});
    // 2. MAC Source (Dummy)
    frame.insert(frame.end(), {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF});
    // 3. EtherType (IPv4 = 0x0800)
    frame.insert(frame.end(), {0x08, 0x00});

    // 4. IP Header
    size_t ip_start = frame.size();
    uint16_t ip_len = 20 + 8 + static_cast<uint16_t>(payload.size());
    frame.push_back(0x45); // Version 4, IHL 5 (20 Bytes Header)
    frame.push_back(0x00); // DSCP/ECN
    frame.push_back((ip_len >> 8) & 0xFF); frame.push_back(ip_len & 0xFF);
    frame.push_back(0x00); frame.push_back(0x00); // Identification
    frame.push_back(0x40); frame.push_back(0x00); // Flags (Don't Fragment), Offset 0
    frame.push_back(64);   // TTL
    frame.push_back(17);   // Protocol (UDP)
    
    // IP Header Checksum (vorerst 0)
    size_t csum_offset = frame.size();
    frame.push_back(0x00); frame.push_back(0x00);
    
    // Source IP (192.168.1.100)
    frame.insert(frame.end(), {192, 168, 1, 100});
    // Destination IP (192.168.1.10 - aus Verilog Default)
    frame.insert(frame.end(), {192, 168, 1, 10});

    // Checksumme berechnen
    uint32_t ip_csum = 0;
    for (size_t i = 0; i < 10; i++) {
        ip_csum += (frame[ip_start + i*2] << 8) | frame[ip_start + i*2 + 1];
    }
    while (ip_csum >> 16) {
        ip_csum = (ip_csum & 0xFFFF) + (ip_csum >> 16);
    }
    ip_csum = ~ip_csum;
    frame[csum_offset] = (ip_csum >> 8) & 0xFF;
    frame[csum_offset + 1] = ip_csum & 0xFF;

    // 5. UDP Header
    uint16_t udp_len = 8 + static_cast<uint16_t>(payload.size());
    frame.push_back(0x30); frame.push_back(0x39); // Src Port 12345
    frame.push_back((dst_port >> 8) & 0xFF); frame.push_back(dst_port & 0xFF); // Dst Port
    frame.push_back((udp_len >> 8) & 0xFF); frame.push_back(udp_len & 0xFF); // Length
    frame.push_back(0x00); frame.push_back(0x00); // Checksum (optional bei IPv4)

    // 6. Payload
    frame.insert(frame.end(), payload.begin(), payload.end());

    // --- Korrektur: Ethernet Padding ---
    // IEEE 802.3 fordert mindestens 60 Bytes vom Dest-MAC bis einschließlich Payload/Padding (vor FCS).
    // Kurze Pakete (wie Steuerbefehle) müssen mit Nullen auf 60 Bytes aufgefüllt werden.
    while (frame.size() < 60) {
        frame.push_back(0x00);
    }

    // 7. Ethernet FCS (CRC32 über den gesamten Frame inklusive Padding)
    uint32_t fcs = calculate_crc32(frame);
    frame.push_back(fcs & 0xFF);
    frame.push_back((fcs >> 8) & 0xFF);
    frame.push_back((fcs >> 16) & 0xFF);
    frame.push_back((fcs >> 24) & 0xFF);

    // 8. Preamble (7x 0x55) & SFD (0xD5) voranstellen
    std::vector<uint8_t> final_frame;
    final_frame.reserve(8 + frame.size());
    final_frame.insert(final_frame.end(), 7, 0x55);
    final_frame.push_back(0xD5);
    final_frame.insert(final_frame.end(), frame.begin(), frame.end());

    return final_frame;
}

// RMII Sende-Queue
std::queue<std::vector<uint8_t>> rmii_queue;
std::vector<uint8_t> current_tx_frame;

// Zeitgesteuerte Warteschlange fuer die Sample-Payload (Port 1234), wenn
// Pacing aktiv ist (Default): Pakete werden erst dann in rmii_queue
// verschoben, wenn ihre "geplante" Sendezeit erreicht ist, statt alle
// sofort auf einmal. Simuliert eine Quelle, die ungefaehr mit der
// tatsaechlichen Samplerate sendet, statt die Datei als Burst rauszuhauen.
std::deque<std::pair<uint64_t, std::vector<uint8_t>>> pending_sample_packets;
size_t tx_byte_idx = 0;
int tx_dibit_idx = 0;
int ipg_counter = 0; // Inter-Packet Gap Zaehler

// Treibt das RMII Interface (muss synchron zu ref_clk aufgerufen werden)
void drive_rmii(Vrmii_udp_top* dut) {
    if (ipg_counter > 0) {
        ipg_counter--;
        dut->crs_dv = 0;
        dut->rxd = 0;
        return;
    }

    if (current_tx_frame.empty()) {
        if (!rmii_queue.empty()) {
            current_tx_frame = rmii_queue.front();
            rmii_queue.pop();
            tx_byte_idx = 0;
            tx_dibit_idx = 0;
        } else {
            dut->crs_dv = 0;
            dut->rxd = 0;
            return;
        }
    }

    // Dibit uebertragen (LSB first)
    dut->crs_dv = 1;
    uint8_t byte = current_tx_frame[tx_byte_idx];
    dut->rxd = (byte >> (tx_dibit_idx * 2)) & 0x03;

    tx_dibit_idx++;
    if (tx_dibit_idx == 4) {
        tx_dibit_idx = 0;
        tx_byte_idx++;
        if (tx_byte_idx >= current_tx_frame.size()) {
            current_tx_frame.clear();
            ipg_counter = 48; // IPG: 96 Bit-Zeiten = 48 RMII-Zyklen
        }
    }
}

// Einfache Kommandozeilen-Optionen:
//   -i, --input <datei>   Eingabedatei mit GNU Radio Samples (Default: input_samples.bin)
//   -r, --rate  <MSps>    Wert fuer das "rate"-Kommando an Port 5000 (Default: 10)
//   -w, --width <8|16>    Datenbreite fuer das "width"-Kommando an Port 5000 (Default: 16)
//       --burst           Eingangsdatei sofort mit RMII-Leitungsgeschwindigkeit
//                         senden statt gedrosselt (altes Verhalten; nuetzlich
//                         um den Ueberlaufschutz des RAM-Puffers gezielt zu
//                         testen, aber NICHT repraesentativ fuer eine reale
//                         Quelle)
//       --pace-rate <MSps> Sende-Drosselung auf eine andere Rate als --rate
//                         setzen (Default: gleich --rate)
//       --headroom-ms <ms> Staendiger Sendevorlauf, damit sich im Puffer ein
//                         Vorrat haelt (noetig, damit ein --gap-ms ueberhaupt
//                         etwas zu testen hat, siehe Erlaeuterung oben)
//       --gap-ms <ms>     Simulierten Ethernet-Aussetzer dieser Dauer einfuegen
//       --gap-at-ms <ms>  Zeitpunkt des Aussetzers auf der nominalen
//                         Quellen-Zeitachse (Default: Mitte des Streams)
//       --no-vcd          VCD-Tracing komplett deaktivieren (spart Zeit & Platz)
//       --vcd-max-mb <N>  Tracing automatisch stoppen, sobald trace.vcd diese
//                         Groesse in MB erreicht (Default: 500, 0 = unbegrenzt)
//   -h, --help            Hilfe anzeigen
//
// Alle Optionen sind optional - ohne Angabe verhaelt sich die Testbench wie
// bisher (inkl. automatischer Dummy-Datei, falls die Eingabedatei fehlt),
// mit der Ausnahme, dass die Sample-Payload jetzt standardmaessig gedrosselt
// statt als Burst gesendet wird (siehe --burst).
void print_usage(const char* prog) {
    std::cout << "Verwendung: " << prog << " [Optionen]\n"
              << "  -i, --input <datei>   Eingabedatei mit Samples (Default: input_samples.bin)\n"
              << "  -r, --rate  <MSps>    Samplerate fuer das 'rate'-Kommando (Default: 10)\n"
              << "  -w, --width <8|16>    Datenbreite fuer das 'width'-Kommando (Default: 16)\n"
              << "      --burst           Eingangsdatei als Burst senden statt gedrosselt\n"
              << "      --pace-rate <MSps> Sende-Drosselrate abweichend von --rate setzen\n"
              << "      --headroom-ms <ms> Staendiger Sendevorlauf (Puffervorrat aufbauen)\n"
              << "      --gap-ms <ms>     Simulierten Ethernet-Aussetzer dieser Dauer einfuegen\n"
              << "      --gap-at-ms <ms>  Zeitpunkt des Aussetzers (Default: Mitte des Streams)\n"
              << "      --no-vcd          VCD-Tracing komplett deaktivieren\n"
              << "      --vcd-max-mb <N>  Trace stoppt ab dieser Groesse in MB (Default: 500, 0=unbegrenzt)\n"
              << "  -h, --help            Diese Hilfe anzeigen\n";
}

void parse_cli_args(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];

        auto next_value = [&](const char* opt_name) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Fehler: " << opt_name << " benoetigt einen Wert." << std::endl;
                std::exit(1);
            }
            return argv[++i];
        };

        if (arg == "-i" || arg == "--input") {
            INPUT_FILE = next_value(arg.c_str());
        } else if (arg == "-r" || arg == "--rate") {
            std::string val = next_value(arg.c_str());
            try {
                cfg_rate = std::stod(val);
            } catch (const std::exception&) {
                std::cerr << "Fehler: ungueltiger Wert fuer " << arg << ": " << val << std::endl;
                std::exit(1);
            }
        } else if (arg == "-w" || arg == "--width") {
            std::string val = next_value(arg.c_str());
            int w = std::atoi(val.c_str());
            if (w != 8 && w != 16) {
                std::cerr << "Fehler: --width muss 8 oder 16 sein, nicht: " << val << std::endl;
                std::exit(1);
            }
            cfg_width_bits = w;
        } else if (arg == "--no-vcd") {
            cfg_vcd_enable = false;
        } else if (arg == "--burst") {
            cfg_pace_enabled = false;
        } else if (arg == "--pace-rate") {
            std::string val = next_value(arg.c_str());
            try {
                cfg_pace_rate = std::stod(val);
            } catch (const std::exception&) {
                std::cerr << "Fehler: ungueltiger Wert fuer " << arg << ": " << val << std::endl;
                std::exit(1);
            }
        } else if (arg == "--headroom-ms") {
            cfg_headroom_ms = std::stod(next_value(arg.c_str()));
        } else if (arg == "--gap-ms") {
            cfg_gap_ms = std::stod(next_value(arg.c_str()));
        } else if (arg == "--gap-at-ms") {
            cfg_gap_at_ms = std::stod(next_value(arg.c_str()));
        } else if (arg == "--vcd-max-mb") {
            std::string val = next_value(arg.c_str());
            long n = std::atol(val.c_str());
            if (n < 0) {
                std::cerr << "Fehler: --vcd-max-mb darf nicht negativ sein: " << val << std::endl;
                std::exit(1);
            }
            cfg_vcd_max_mb = static_cast<uint64_t>(n);
        } else if (arg == "-h" || arg == "--help") {
            print_usage(argv[0]);
            std::exit(0);
        }
        // Unbekannte/Verilator-eigene Argumente (z.B. +verilator...) werden
        // ignoriert und weiterhin an Verilated::commandArgs() durchgereicht.
    }
}

// Formatiert cfg_rate als kompakte Dezimalzahl ohne unnoetige Nachkommastellen
// (cmd_parser.v unterstuetzt einen Dezimalpunkt mit einigen Nachkommastellen).
std::string format_rate(double rate) {
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.3f", rate);
    std::string s(buf);
    // Nachfolgende Nullen (und ggf. den Punkt) entfernen
    size_t last_non_zero = s.find_last_not_of('0');
    if (last_non_zero != std::string::npos && s[last_non_zero] == '.') {
        last_non_zero--;
    }
    s.erase(last_non_zero + 1);
    return s;
}



int main(int argc, char** argv) {
    parse_cli_args(argc, argv);
    Verilated::commandArgs(argc, argv);
    Verilated::traceEverOn(true);

    Vrmii_udp_top* dut = new Vrmii_udp_top;
    VerilatedVcdC* tfp = nullptr;

    if (cfg_vcd_enable) {
        tfp = new VerilatedVcdC;
        dut->trace(tfp, 99);
        tfp->open(VCD_FILE);
        std::cout << "VCD Tracing aktiviert. Ausgabe: " << VCD_FILE << std::endl;
    }

    // 1. Konfigurations-Kommandos via Port 5000 in Queue legen
    std::string cmd1 = "width " + std::to_string(cfg_width_bits); // Bit-Modus aktivieren
    std::string cmd2 = "rate " + format_rate(cfg_rate);           // Samplerate setzen
    std::cout << "Konfiguration: " << cmd1 << " / " << cmd2 << std::endl;
    rmii_queue.push(build_udp_packet(5000, std::vector<uint8_t>(cmd1.begin(), cmd1.end())));
    rmii_queue.push(build_udp_packet(5000, std::vector<uint8_t>(cmd2.begin(), cmd2.end())));

    // 2. Payload Datei lesen und als UDP Pakete (Port 1234) vorbereiten
    std::ifstream infile(INPUT_FILE, std::ios::binary);
    std::ofstream outfile(OUTPUT_FILE, std::ios::binary);

    if (!infile.is_open()) {
        std::cerr << "WARNUNG: Konnte " << INPUT_FILE << " nicht oeffnen." << std::endl;
        std::cerr << "Erzeuge temporaere Dummy-Datei fuer den Test..." << std::endl;
        std::ofstream dummy(INPUT_FILE, std::ios::binary);
        for(int i=0; i<4096; i++) {
            dummy.put(i & 0xFF);
            dummy.put((i >> 8) & 0xFF);
        }
        dummy.close();
        infile.open(INPUT_FILE, std::ios::binary);
    }

    // --- Korrektur: Idiomatisches Einlesen von Binaerdateien ---
    // Sende-Byteraten fuer die Pacing-Berechnung: bei --burst irrelevant.
    double pace_msps = (cfg_pace_rate >= 0.0) ? cfg_pace_rate : cfg_rate;
    double bytes_per_sample = (cfg_width_bits == 16) ? 2.0 : 1.0;
    double pace_bytes_per_sec = pace_msps * 1.0e6 * bytes_per_sample;

    size_t total_bytes_read = 0;
    uint64_t headroom_ns = static_cast<uint64_t>(cfg_headroom_ms * 1.0e6);
    uint64_t gap_ns       = static_cast<uint64_t>(cfg_gap_ms * 1.0e6);
    // Aussetzer-Startzeitpunkt: falls nicht explizit angegeben, automatisch
    // die Mitte des (gedrosselten) Streams verwenden, sobald deren Dauer
    // bekannt ist (nach dem Einlesen weiter unten neu berechnet, falls -1).
    double gap_at_ms_resolved = cfg_gap_at_ms;

    while (infile) {
        std::vector<uint8_t> chunk(1024);
        infile.read(reinterpret_cast<char*>(chunk.data()), chunk.size());
        size_t bytes_read = infile.gcount();
        if (bytes_read == 0) break;
        chunk.resize(bytes_read);

        auto packet = build_udp_packet(1234, chunk);
        if (cfg_pace_enabled && pace_bytes_per_sec > 0.0) {
            // Nominale Sendezeit (ohne Vorlauf/Aussetzer): Zeitpunkt, zu dem
            // eine Quelle mit pace_msps gerade an dieser Byteposition waere.
            uint64_t nominal_ns = static_cast<uint64_t>(
                (static_cast<double>(total_bytes_read) / pace_bytes_per_sec) * 1.0e9);
            pending_sample_packets.push_back({nominal_ns, std::move(packet)});
        } else {
            rmii_queue.push(std::move(packet));
        }
        total_bytes_read += bytes_read;
    }

    // Falls ein Aussetzer gewuenscht, aber kein Zeitpunkt angegeben ist:
    // automatisch die Mitte des gedrosselten Streams verwenden.
    if (cfg_gap_ms > 0.0 && gap_at_ms_resolved < 0.0 && !pending_sample_packets.empty()) {
        gap_at_ms_resolved = (pending_sample_packets.back().first / 1.0e6) / 2.0;
    }
    uint64_t gap_at_ns = static_cast<uint64_t>(gap_at_ms_resolved * 1.0e6);

    // Zweiter Durchlauf ueber die geplanten Sendezeiten: Aussetzer einbauen
    // (alles, was nominal in den Aussetzer-Zeitraum faellt, verschiebt sich
    // nach hinten) und danach den staendigen Sendevorlauf abziehen.
    if (cfg_pace_enabled && (gap_ns > 0 || headroom_ns > 0)) {
        for (auto& entry : pending_sample_packets) {
            uint64_t t = entry.first;
            if (gap_ns > 0 && t >= gap_at_ns) {
                t += gap_ns;
            }
            entry.first = (t > headroom_ns) ? (t - headroom_ns) : 0;
        }
    }
    std::cout << "Geladene Input Bytes: " << total_bytes_read << std::endl;
    if (cfg_pace_enabled && pace_bytes_per_sec > 0.0) {
        std::cout << "Sende-Drosselung aktiv: " << pace_msps << " MSps ("
                   << (pace_bytes_per_sec / 1.0e6) << " MByte/s), "
                   << pending_sample_packets.size() << " Sample-Pakete geplant" << std::endl;
        if (cfg_headroom_ms > 0.0) {
            std::cout << "Sendevorlauf (Headroom): " << cfg_headroom_ms << " ms" << std::endl;
        }
        if (cfg_gap_ms > 0.0) {
            std::cout << "Simulierter Ethernet-Aussetzer: " << cfg_gap_ms << " ms"
                       << " ab t_nominal = " << gap_at_ms_resolved << " ms" << std::endl;
        }
    } else {
        std::cout << "Sende-Modus: Burst (ungedrosselt)" << std::endl;
    }
    std::cout << "Zu sendende Pakete: " << (rmii_queue.size() + pending_sample_packets.size()) << std::endl;

    if (!pending_sample_packets.empty()) {
        uint64_t last_release_ns = pending_sample_packets.back().first;
        uint64_t needed = last_release_ns + DRAIN_TIMEOUT_NS;
        if (needed > MAX_SIM_TIME) {
            MAX_SIM_TIME = needed;
            std::cout << "Simulationszeit-Obergrenze auf " << MAX_SIM_TIME
                       << " ns angehoben, um die gedrosselte Sendedauer abzudecken." << std::endl;
        }
    }

    // Start-Bedingungen
    uint64_t main_time = 0;
    uint64_t last_vcd_size_check = 0;
    dut->ref_clk = 0;
    dut->sys_clk = 0;
    dut->ref_rst_n = 0;
    dut->sys_rst_n = 0;
    dut->crs_dv = 0;
    dut->rxd = 0;
    dut->ext_ram_rdata_i = 0; // nur relevant, falls USE_INTERNAL_REF_RAM=0

    size_t samples_received = 0;
    bool all_packets_sent = false;
    bool draining          = false;   // true: warten, bis Puffer leerlaeuft
    uint64_t drain_start_time = 0;

    // Hauptschleife
    while (!Verilated::gotFinish() && main_time < MAX_SIM_TIME) {
        
        // --- Korrektur: Reset-Freigabe zwischen Taktflanken ---
        // Das Aufheben des Resets bei t=105ns (statt t=100ns) verhindert
        // Simulations-Races mit der zeitgleichen steigenden Taktflanke.
        if (main_time == 105) {
            dut->ref_rst_n = 1;
            dut->sys_rst_n = 1;
        }

        // Taktgenerierung: System Clock (100 MHz)
        if (main_time % (SYS_CLK_PERIOD / 2) == 0) {
            dut->sys_clk = !dut->sys_clk;
        }

        // Taktgenerierung: RMII Clock (50 MHz)
        if (main_time % (REF_CLK_PERIOD / 2) == 0) {
            dut->ref_clk = !dut->ref_clk;
            
            // RMII Daten auf der fallenden Flanke des ref_clk anlegen,
            // damit sie zur steigenden Flanke stabil sind.
            if (!dut->ref_clk && dut->ref_rst_n) {
                drive_rmii(dut);
            }
        }

        // Modul evaluieren
        dut->eval();

        // Signale tracen
        if (tfp) {
            tfp->dump(main_time);

            // Groessenschutz: verhindert, dass laengere Laeufe (z.B. mit
            // grossen --input-Dateien) versehentlich den Datentraeger fuellen.
            if (cfg_vcd_max_mb > 0 && main_time - last_vcd_size_check >= VCD_SIZE_CHECK_INTERVAL_NS) {
                last_vcd_size_check = main_time;
                struct stat st;
                if (stat(VCD_FILE, &st) == 0) {
                    uint64_t size_mb = static_cast<uint64_t>(st.st_size) / (1024 * 1024);
                    if (size_mb >= cfg_vcd_max_mb) {
                        std::cout << "WARNUNG: trace.vcd hat " << size_mb
                                  << " MB erreicht (Limit " << cfg_vcd_max_mb
                                  << " MB) - Tracing wird ab t = " << main_time
                                  << " ns beendet." << std::endl;
                        tfp->close();
                        delete tfp;
                        tfp = nullptr;
                    }
                }
            }
        }

        // DAC-Ausgang auslesen (auf steigender System-Taktflanke). dac_clk_o
        // ist ein 1-Takt-Strobe, der genau dann kommt, wenn universal_dac ein
        // neues Sample mit der konfigurierten Zielrate ausgibt - das ist der
        // Endpunkt der gesamten Kette (Assembler -> RAM-FIFO -> DAC).
        //
        // WICHTIG: Der DAC-Bus ist unabhaengig vom Sample-Format immer
        // DAC_WIDTH=16 Bit breit (Default-Parameter). Im 8-Bit-Modus legt
        // universal_dac.v den 8-Bit-Wert linksbuendig ins OBERE Byte
        // (dac_data_o[15:8]), das untere Byte ist 0 (siehe
        // dac_sample_8bit_padded in universal_dac.v). Fuer einen fairen
        // Byte-Vergleich mit der Eingabedatei muss hier daher je nach
        // width_is16_o unterschiedlich viele/welche Bytes geschrieben werden -
        // sonst waere die Ausgabedatei im 8-Bit-Modus doppelt so gross wie
        // die Eingabe (ein 16-Bit-Wert pro urspruenglich 8-Bit-Sample).
        if ((main_time % SYS_CLK_PERIOD == 0) && dut->sys_clk && dut->sys_rst_n) {
            if (dut->dac_clk_o) {
                uint16_t sample = dut->dac_data_o;
                if (dut->width_is16_o) {
                    // 16-Bit-Modus: kompletter Bus, Little-Endian wie die
                    // Eingabedatei.
                    outfile.put(sample & 0xFF);
                    outfile.put((sample >> 8) & 0xFF);
                    samples_received += 2;
                } else {
                    // 8-Bit-Modus: nur das obere Byte ist das eigentliche
                    // Sample (linksbuendige Ausrichtung in universal_dac.v).
                    outfile.put((sample >> 8) & 0xFF);
                    samples_received += 1;
                }
            }
        }

        // Faellige Sample-Pakete (Pacing) freigeben: sobald ihre geplante
        // Sendezeit erreicht ist, wandern sie von pending_sample_packets in
        // die eigentliche RMII-Sendewarteschlange.
        while (!pending_sample_packets.empty() &&
               pending_sample_packets.front().first <= main_time) {
            rmii_queue.push(std::move(pending_sample_packets.front().second));
            pending_sample_packets.pop_front();
        }

        main_time++;

        // Abbruchbedingung: Alle Daten gesendet, danach aktiv auf das
        // Leerlaufen des RAM-Puffers warten (statt einer festen, ggf. bei
        // niedrigen Raten zu kurzen Nachlaufzeit).
        if (!all_packets_sent && rmii_queue.empty() && current_tx_frame.empty() &&
            pending_sample_packets.empty()) {
            all_packets_sent = true;
            draining         = true;
            drain_start_time = main_time;
            std::cout << "Alle Daten auf den RMII-Bus geschrieben bei t = " << main_time << " ns"
                      << " - warte auf Pufferleerlauf..." << std::endl;
            MAX_SIM_TIME = main_time + DRAIN_TIMEOUT_NS;
        }

        // Hinweis: bewusst NICHT auf eine bestimmte sys_clk-Flanke gegated -
        // dies ist reine Simulationssteuerung (wann beenden wir?), keine
        // funktionale Abtastung, daher reicht ein einfacher Pegel-Poll auf
        // dut->sys_rst_n. Eine Flankenbindung wie beim DAC-Sample-Capture
        // oben ist hier unnoetig und fehleranfaellig (main_time wurde durch
        // main_time++ bereits weitergezaehlt, die Taktumschaltung oben
        // arbeitet dagegen mit dem Wert vor der Inkrementierung).
        if (draining && dut->sys_rst_n) {
            if (dut->sample_buffer_fill_o == 0) {
                draining = false;
                // noch etwas nachlaufen, damit ein evtl. bereits im DAC
                // "in Bearbeitung" befindliches letztes Sample sicher noch
                // ausgegeben wird
                MAX_SIM_TIME = main_time + 20000;
                std::cout << "RAM-Puffer leergelaufen bei t = " << main_time << " ns" << std::endl;
            } else if (main_time - drain_start_time >= DRAIN_TIMEOUT_NS) {
                std::cout << "WARNUNG: Drain-Timeout (" << DRAIN_TIMEOUT_NS
                          << " ns) erreicht, Puffer-Fuellstand noch "
                          << dut->sample_buffer_fill_o << " Samples." << std::endl;
                draining = false;
            }
        }
    }

    std::cout << "Simulation beendet bei t = " << main_time << " ns" << std::endl;
    std::cout << "Empfangene Sample-Bytes gespeichert: " << samples_received << std::endl;
    
    // Statusregister/Fehlerzähler ausgeben
    std::cout << "\n--- Diagnose Register ---" << std::endl;
    std::cout << "Frame Count (Eth):  " << dut->eth_frame_count_o << std::endl;
    std::cout << "CRC Errors (Eth):   " << dut->eth_crc_error_count_o << std::endl;
    std::cout << "UDP Packet Count:   " << dut->udp_pkt_count_o << std::endl;
    std::cout << "UDP Drop Count:     " << dut->udp_drop_count_o << std::endl;
    std::cout << "Cmd Error Count:    " << dut->cmd_error_count_o << std::endl;
    std::cout << "FIFO OVF (CDC):     " << dut->cdc_overflow_count_o << std::endl;
    std::cout << "FIFO OVF (Assembler):     " << dut->sample_overflow_count_o << std::endl;
    std::cout << "RAM-Puffer OVF:           " << dut->sample_buffer_overflow_count_o << std::endl;
    std::cout << "RAM-Puffer UVF:           " << dut->sample_buffer_underflow_count_o << std::endl;
    std::cout << "RAM-Puffer Fuellstand:    " << dut->sample_buffer_fill_o
               << (dut->sample_buffer_fill_o == 0 ? " (leer)" : " (NICHT leer - Timeout!)") << std::endl;
    std::cout << "DAC Underrun Count:       " << dut->dac_underrun_count_o << std::endl;
    std::cout << "DAC Rate Valid:           " << (dut->dac_rate_valid_o ? "ja" : "NEIN") << std::endl;

    // Underrun-Quote bezogen auf die gesamten DAC-Takte (gueltige Samples +
    // Unterlaeufe). Ein GERINGER Anteil kurz nach Simulationsstart (bevor
    // das erste Sample eingetroffen ist) ist normal. Ein HOHER Dauer-Anteil
    // bedeutet: die konfigurierte Zielrate kann durch den Eingangsdatenstrom
    // (RMII/Ethernet-Bandbreite!) gar nicht dauerhaft bedient werden - das
    // ist dann KEIN Fehler im RAM-Puffer/DAC, sondern eine grundsaetzliche
    // Bandbreitengrenze, die kein noch so grosser Puffer beheben kann.
    uint64_t bytes_per_sample_out = (cfg_width_bits == 16) ? 2 : 1;
    uint64_t total_dac_ticks = (samples_received / bytes_per_sample_out) + dut->dac_underrun_count_o;
    double underrun_ratio = total_dac_ticks ? (double)dut->dac_underrun_count_o / total_dac_ticks : 0.0;
    std::cout << "DAC Underrun Quote:       " << (underrun_ratio * 100.0) << " %";
    if (underrun_ratio > 0.01) {
        if (cfg_gap_ms > cfg_headroom_ms) {
            // schlicht ein Test, bei dem der simulierte
            // Aussetzer (--gap-ms) laenger ist als der eingeplante Vorrat
            // (--headroom-ms) - dann sind Unterlaeufe fuer die Differenz
            // erwartet und kein Bandbreitenproblem.
            std::cout << "  <-- erwartbar: --gap-ms (" << cfg_gap_ms
                       << " ms) ist groesser als --headroom-ms (" << cfg_headroom_ms
                       << " ms); die Differenz kann der Puffer nicht abdecken";
        } else {
            std::cout << "  <-- konfigurierte Rate wird dauerhaft nicht bedient"
                          " (Eingangsbandbreite/RMII-Link zu langsam fuer diese Zielrate,"
                          " oder Puffer/Headroom zu klein fuer die tatsaechlichen Aussetzer)";
        }
    }
    std::cout << std::endl;

    // Grobe Plausibilitaetspruefung: bei korrekter Konfiguration sollte am
    // Ende weder der RAM-Puffer noch der DAC einen Unterlauf/Ueberlauf
    // gemeldet haben und der Puffer sollte leergelaufen sein.
    bool ok = (dut->sample_buffer_overflow_count_o == 0) &&
              (dut->sample_buffer_underflow_count_o == 0) &&
              (dut->sample_buffer_fill_o == 0) &&
              (dut->dac_rate_valid_o != 0) &&
              (underrun_ratio <= 0.01);
    std::cout << "\nGesamtergebnis: " << (ok ? "OK" : "AUFFAELLIGKEITEN SIEHE OBEN") << std::endl;

    dut->final();
    
    if (tfp) {
        tfp->close();
        delete tfp;
    }
    
    outfile.close();
    infile.close();
    delete dut;
    
    return 0;
}
