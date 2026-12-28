# --- Configuration ---
SKETCH      := arduino.ino
FQBN        := esp32:esp32:esp32
PORT        := /dev/ttyUSB0
BAUD        := 921600

ESP32_VERSION := 3.3.7

# ESP32 Board Manager URL
ESP32_URL := https://espressif.github.io/arduino-esp32/package_esp32_index.json

# CYD (ESP32-2432S028R) TFT_eSPI Build Flags (avoids editing User_Setup.h manually)
TFT_FLAGS   := -DUSER_SETUP_LOADED=1 \
               -DILI9341_2_DRIVER=1 \
               -DTFT_WIDTH=240 \
               -DTFT_HEIGHT=320 \
               -DTFT_MISO=12 \
               -DTFT_MOSI=13 \
               -DTFT_SCLK=14 \
               -DTFT_CS=15 \
               -DTFT_DC=2 \
               -DTFT_RST=-1 \
               -DTFT_BL=21 \
               -DTFT_BACKLIGHT_ON=HIGH \
               -DLOAD_GLCD=1 \
               -DLOAD_FONT2=1 \
               -DLOAD_FONT4=1 \
               -DSPI_FREQUENCY=55000000

.PHONY: all setup compile upload monitor clean

all: compile upload

# 1. One-time setup: installs ESP32 core and required libraries
# 1. One-time setup: installs ESP32 core and required libraries
setup:
	arduino-cli config init 2>/dev/null || true
	#arduino-cli core update-index --additional-urls $(ESP32_URL)
	arduino-cli core install esp32:esp32@$(ESP32_VERSION) --additional-urls $(ESP32_URL)
	arduino-cli core install esp32:esp32 --additional-urls $(ESP32_URL)
	arduino-cli lib install "TFT_eSPI"
	arduino-cli lib install "XPT2046_Touchscreen"

# 2. Compile the sketch with CYD pin definitions injected
compile:
	arduino-cli compile \
		--fqbn $(FQBN) \
		--build-property "compiler.cpp.extra_flags=$(TFT_FLAGS)" \
		--build-property "compiler.c.extra_flags=$(TFT_FLAGS)" \
		.

# 3. Flash to the CYD board
upload:
	arduino-cli upload -p $(PORT) --fqbn $(FQBN) --upload-field upload.speed=$(BAUD) .

# 4. Open serial monitor
monitor:
	arduino-cli monitor -p $(PORT) -c baudrate=115200

# 5. Clean local build cache
clean:
	rm -rf build

