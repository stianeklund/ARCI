# UsbCdc Class Documentation

## Overview

The `UsbCdc` class provides a static interface for managing the USB CDC (Communications Device Class) functionality on the ESP32. It is designed to be used as a singleton, and all its methods are static.

## Features

- Initializes TinyUSB with two CDC-ACM instances that carry CAT traffic.
- Queues outbound frames whole or not at all (`writeData`), with a TX ring and drain timer.
- Wakes the reader (`CdcSerialHandler`) through the RX callback; frames are split by `CatFrameAssembler<256>`.
- Mirrors the host's DTR to `PIN_USB_DTR`; a DTR edge discards stale TX.

## Class Members

### Public Methods

- **`init()`**: Initializes the USB CDC driver, both CDC instances and the DTR pin.
- **`writeData(const uint8_t* data, size_t length, uint8_t instance)`**: Queues a block of data whole, or returns `ESP_ERR_NO_MEM`.
- **`setDTR(bool state)`**: Drives the DTR mirror pin.
- **`isConnected(uint8_t instance)`**: USB mounted and host DTR asserted.
- **`setRxCallback(RxCallback cb)`**: Registers the RX wake callback.

## Usage

1.  **Initialize the USB CDC driver** by calling `UsbCdc::init()`.
2.  **Register the RX callback** with `UsbCdc::setRxCallback()` and read frames through `CdcSerialHandler::getMessageView()`.
3.  **Write frames** with `CdcSerialHandler::sendMessage()` (which calls `UsbCdc::writeData()`).
