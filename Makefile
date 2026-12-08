# Caneta Ultrassonica - STM8S003F3P6 (SDCC)
TARGET  = Caneta_Ultrassonica
SRC     = src/main.c
BUILD   = build
CFLAGS  = -mstm8 --std-sdcc99 --opt-code-size

all: $(TARGET).hex

$(BUILD)/main.ihx: $(SRC)
	mkdir -p $(BUILD)
	sdcc $(CFLAGS) -o $(BUILD)/ $(SRC)

$(TARGET).hex: $(BUILD)/main.ihx
	packihx $< > $@

flash: $(TARGET).hex
	stm8flash -c stlinkv2 -p stm8s003f3 -w $(TARGET).hex

clean:
	rm -rf $(BUILD)

.PHONY: all flash clean
