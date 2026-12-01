/*
  serial_mux.h - ESP3D serial multiplex framing (working draft V1)

  Copyright (c) 2026 ESP3D contributors.
  LGPL-2.1-or-later.
*/

#pragma once

#include <stddef.h>
#include <stdint.h>

#define ESP3D_SERIAL_MUX_SOF0 0xE5
#define ESP3D_SERIAL_MUX_SOF1 0x3D
#define ESP3D_SERIAL_MUX_VERSION 1
#define ESP3D_SERIAL_MUX_PAYLOAD_MAX 1536
#define ESP3D_SERIAL_MUX_FRAME_MAX (7 + ESP3D_SERIAL_MUX_PAYLOAD_MAX)

class ESP3DSerialMux {
 public:
  enum Class : uint8_t {
    CMD = 0x01,
    RSP = 0x02,
    FILE = 0x10
  };

  typedef void (*ReceiveCallback)(Class message_class,
                                  const uint8_t *payload,
                                  size_t length,
                                  void *context);
  typedef void (*RawCallback)(const uint8_t *payload,
                              size_t length,
                              void *context);

  ESP3DSerialMux();

  void setCallback(ReceiveCallback callback, void *context);
  void setRawCallback(RawCallback callback, void *context);
  void reset();
  bool feed(const uint8_t *data, size_t length);
  bool feedByte(uint8_t data);
  void flushRaw();

  static size_t frame(Class message_class,
                      const uint8_t *payload,
                      size_t length,
                      uint8_t *output,
                      size_t output_size);

 private:
  enum State : uint8_t {
    RESYNC,
    SOF1,
    VERSION,
    CLASS,
    FLAGS,
    LEN_LOW,
    LEN_HIGH,
    PAYLOAD
  };

  State _state;
  uint8_t _message_class;
  uint16_t _payload_length;
  uint16_t _payload_received;
  uint8_t _payload[ESP3D_SERIAL_MUX_PAYLOAD_MAX];
  ReceiveCallback _callback;
  RawCallback _raw_callback;
  void *_context;
  void *_raw_context;
  uint8_t _raw[ESP3D_SERIAL_MUX_PAYLOAD_MAX];
  uint16_t _raw_received;

  void resyncTo(uint8_t data);
  void dispatch();
};

extern ESP3DSerialMux esp3d_serial_mux;
