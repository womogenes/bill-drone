# Native USB-to-ESP-NOW relay for the controller ESP32. Writes only the application partition.
.DEFAULT_GOAL := flash
IDF_PATH ?= $(HOME)/esp/esp-idf
PORT ?= /dev/serial/by-path/pci-0000:c1:00.3-usb-0:1:1.0-port0
IDF = bash -c 'source $(IDF_PATH)/export.sh >/dev/null && "$$@"' idf

.PHONY: build flash build-s3 flash-s3
build:
	$(IDF) idf.py build

flash: build
	$(IDF) esptool.py --chip esp32 --port $(PORT) --baud 921600 write_flash 0x10000 build/relay.bin

# The ESP32-S3 relay (the NULLLAB ESP32S3-CAM with its u.FL antenna), on the chip's own USB (a /dev/ttyACM device), built in build-s3.
build-s3:
	$(IDF) idf.py -B build-s3 -D IDF_TARGET=esp32s3 -D SDKCONFIG=build-s3/sdkconfig build

flash-s3: build-s3
	$(IDF) esptool.py --chip esp32s3 --port $(PORT) write_flash 0x10000 build-s3/relay.bin
