# Variablen
VERILATOR = verilator
PYTHON = python3

# Hier das oberste Modul angeben (das, was die Pins nach außen führt)
TOP_MODULE = rmii_udp_top  #top_system

# Automatisch alle .v Dateien im aktuellen Verzeichnis finden
V_SRC = $(wildcard *.v)
CPP_SRC = sim_main.cpp

OBJ_DIR = obj_dir
BIN_NAME = V$(TOP_MODULE)
BIN = $(OBJ_DIR)/$(BIN_NAME)

# Zielverzeichnis (übergeordneter Ordner) und finaler Pfad
TARGET_DIR = .
FINAL_BIN = $(TARGET_DIR)/$(BIN_NAME)

# Standard-Ziel: Alles bauen, kopieren und aus dem übergeordneten Ordner starten
all: $(FINAL_BIN)
	@echo "--- Simulation wird gestartet ---"
	$(FINAL_BIN)

# Verilator aufrufen, C++ Binary bauen UND kopieren
$(BIN): $(V_SRC) $(CPP_SRC) 
	$(VERILATOR) -Wall --cc --exe --build -j 0 --trace \
		--top-module $(TOP_MODULE) \
		$(CPP_SRC) $(V_SRC)

# ieses Target triggert den Build und kopiert das Binary nur bei Änderungen
$(FINAL_BIN): $(BIN)
	cp $(BIN) $(FINAL_BIN)


# Testsignal-Verzeichnis und einzelne Testdateien
TESTSIG_DIR = ./testsignals
SIG_5MS16  = $(TESTSIG_DIR)/synth_mw_5MS16Bit.hf
SIG_5MS8  = $(TESTSIG_DIR)/synth_mw_5MS8Bit.hf
SIG_10MS16  = $(TESTSIG_DIR)/synth_mw_10MS16Bit.hf
SIG_10MS8  = $(TESTSIG_DIR)/synth_mw_10MS8Bit.hf
SIG_IBS  = $(TESTSIG_DIR)/testsignal_with_IBS_16Bit_1250ks.iq
 
# -----------------------------------------------------------------------
# Hilfsfunktion (als Make-Rezept, nicht als "echte" Funktion): fuehrt einen
# Testlauf aus und vergleicht Ein- und Ausgabedatei. $(1)=Name, $(2)=Datei,
# $(3)=zusaetzliche Simulator-Argumente.
# Nutzung siehe Testfaelle weiter unten.
# -----------------------------------------------------------------------
define RUN_TEST
	@echo ""
	@echo "=== Testfall: $(1) ==="
	@rm -f output_samples.bin
	@$(FINAL_BIN) -i $(2) $(3)
	@echo "--- Vergleich Eingabe/Ausgabe ---"
	@ls -la $(2) output_samples.bin
	@if cmp -s $(2) output_samples.bin; then \
		echo "[OK]   $(1): Ausgabedatei ist byte-identisch zur Eingabe."; \
	else \
		echo "[FAIL] $(1): Ausgabedatei weicht von der Eingabe ab!"; \
		exit 1; \
	fi
endef
 
# -----------------------------------------------------------------------
# Einzelne Testfaelle. Jeder ist auch einzeln aufrufbar, z.B.:
#   make test-rate-match
# -----------------------------------------------------------------------
 
# Fall 1: Quell- und Zielrate passen exakt zusammen (Normalfall)
test-rate-match: $(FINAL_BIN)
	$(call RUN_TEST,Rate-Match 5MS/s 16 Bit,$(SIG_5MS16),-r 5 -w 16)
	$(call RUN_TEST,Rate-Match 5MS/s  8 Bit,$(SIG_5MS8),-r 5 -w 8)
	$(call RUN_TEST,Rate-Match 10MS/s 16 Bit - zu schnell für rmii-Link,$(SIG_10MS16),-r 10 -w 16)
	$(call RUN_TEST,Rate-Match 10MS/s  8 Bit,$(SIG_10MS8),-r 10 -w 8)
	$(call RUN_TEST,Rate-Match 1250kS/s I/Q interleaved 16 Bit with Inband signaling,$(SIG_IBS),-r 2.5 -w 16)

# Fall 2: Kurzer Ethernet-Aussetzer (15ms), ausreichend Headroom (20ms)
# -> darf KEINE zusaetzlichen Unterlaeufe erzeugen
test-gap-absorbed: $(FINAL_BIN)
	$(call RUN_TEST,Gap 15ms mit 20ms Headroom (sollte absorbiert werden),$(SIG_IBS),-r 5 --headroom-ms 20 --gap-ms 15)
 
# Fall 3: Zu langer Aussetzer (150ms) fuer den vorhandenen Headroom (20ms)
# -> Unterlaeufe SIND hier erwartet (Differenz 130ms), gilt trotzdem als
#    "bestandener" Test, weil Byte-Identitaet unabhaengig von Timing gilt
#    (siehe Erlaeuterung unten)
test-gap-exceeds-headroom: $(FINAL_BIN)
	$(call RUN_TEST,Gap 150ms > 20ms Headroom (Unterlauf erwartet),$(SIG_IBS),-r 5 --headroom-ms 20 --gap-ms 150)
 
# Fall 4: Burst-Modus (alte Logik), um den Ueberlaufschutz selbst zu pruefen
# -> hier ist der Puffer bewusst ueberfordert; kein cmp-Vergleich sinnvoll,
#    da Samples durch Overflow verloren gehen (siehe eigenes Target unten)
test-burst-overflow: $(FINAL_BIN)
	@echo ""
	@echo "=== Testfall: Burst-Overflow (RAM-Puffer bewusst ueberfordert) ==="
	@$(FINAL_BIN) -i $(SIG_IBS) -r 5 --burst
 
# Sammel-Target: alle "echten" Testfaelle (mit cmp-Pruefung) nacheinander.
# Bricht beim ersten Fehlschlag ab (Standard-Make-Verhalten).
test: test-rate-match test-gap-absorbed test-gap-exceeds-headroom
	@echo ""
	@echo "=== Alle Testfaelle mit cmp-Pruefung erfolgreich durchgelaufen ==="
 
.PHONY: test test-rate-match test-gap-absorbed test-gap-exceeds-headroom test-burst-overflow
 

# Aufräumen (löscht jetzt auch das kopierte Binary im übergeordneten Ordner)
clean:
	rm -rf $(OBJ_DIR) waveform.vcd $(FINAL_BIN)

.PHONY: all clean
