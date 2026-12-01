/*
  serial_mux.cpp - ESP3D serial multiplex framing (working draft V1)

  LGPL-2.1-or-later.
*/

#include "serial_mux.h"

ESP3DSerialMux esp3d_serial_mux;

ESP3DSerialMux::ESP3DSerialMux()
    : _state(RESYNC), _message_class(0), _payload_length(0),
      _payload_received(0), _callback(nullptr), _context(nullptr),
      _raw_callback(nullptr), _raw_context(nullptr), _raw_received(0) {}

void ESP3DSerialMux::setCallback(ReceiveCallback callback, void *context) {
  _callback = callback;
  _context = context;
}

void ESP3DSerialMux::setRawCallback(RawCallback callback, void *context) {
  _raw_callback = callback;
  _raw_context = context;
}

void ESP3DSerialMux::reset() {
  _state = RESYNC;
  _message_class = 0;
  _payload_length = 0;
  _payload_received = 0;
}

void ESP3DSerialMux::flushRaw() {
  if (_raw_callback && _raw_received) {
    _raw_callback(_raw, _raw_received, _raw_context);
  }
  _raw_received = 0;
}

bool ESP3DSerialMux::feed(const uint8_t *data, size_t length) {
  if (!data) return false;
  for (size_t i = 0; i < length; ++i)
    if (!feedByte(data[i])) return false;
  return true;
}

void ESP3DSerialMux::resyncTo(uint8_t data) {
  _state = data == ESP3D_SERIAL_MUX_SOF0 ? SOF1 : RESYNC;
}

void ESP3DSerialMux::dispatch() {
  if (!_callback) return;

  if (_message_class != CMD &&
      _message_class != RSP &&
      _message_class != FILE)
    return;

  _callback(static_cast<Class>(_message_class), _payload,
            _payload_length, _context);
}

bool ESP3DSerialMux::feedByte(uint8_t data) {
  switch (_state) {
    case RESYNC:
      if (data == ESP3D_SERIAL_MUX_SOF0) {
        _state = SOF1;
      } else {
        if (_raw_received < ESP3D_SERIAL_MUX_PAYLOAD_MAX) {
          _raw[_raw_received++] = data;
        }
        if (data == '\n' || _raw_received >= ESP3D_SERIAL_MUX_PAYLOAD_MAX) flushRaw();
      }
      break;

    case SOF1:
      if (data == ESP3D_SERIAL_MUX_SOF1) {
        _state = VERSION;
      } else {
        if (_raw_received < ESP3D_SERIAL_MUX_PAYLOAD_MAX) {
          _raw[_raw_received++] = ESP3D_SERIAL_MUX_SOF0;
        }
        if (_raw_received < ESP3D_SERIAL_MUX_PAYLOAD_MAX) {
          _raw[_raw_received++] = data;
        }
        _state = RESYNC;
      }
      break;

    case VERSION:
      if (data == ESP3D_SERIAL_MUX_VERSION)
        _state = CLASS;
      else
        reset();
      break;

    case CLASS:
      if (data == CMD || data == RSP || data == FILE) {
        _message_class = data;
        _state = FLAGS;
      } else {
        reset();
      }
      break;

    case FLAGS:
      if (data == 0)
        _state = LEN_LOW;
      else
        reset();
      break;

    case LEN_LOW:
      _payload_length = data;
      _payload_received = 0;
      _state = LEN_HIGH;
      break;

    case LEN_HIGH:
      _payload_length |= ((uint16_t)data << 8);
      if (_payload_length > ESP3D_SERIAL_MUX_PAYLOAD_MAX) {
        reset();
      } else if (_payload_length == 0) {
        dispatch();
        reset();
      } else {
        _state = PAYLOAD;
      }
      break;

    case PAYLOAD:
      _payload[_payload_received++] = data;
      if (_payload_received == _payload_length) {
        dispatch();
        reset();
      }
      break;
  }

  return true;
}

size_t ESP3DSerialMux::frame(Class message_class,
                             const uint8_t *payload,
                             size_t length,
                             uint8_t *output,
                             size_t output_size) {
  if (message_class != CMD && message_class != RSP && message_class != FILE)
    return 0;
  if (length > ESP3D_SERIAL_MUX_PAYLOAD_MAX)
    return 0;

  const size_t frame_size = 7 + length;
  if (!output || output_size < frame_size)
    return 0;

  output[0] = ESP3D_SERIAL_MUX_SOF0;
  output[1] = ESP3D_SERIAL_MUX_SOF1;
  output[2] = ESP3D_SERIAL_MUX_VERSION;
  output[3] = message_class;
  output[4] = 0;
  output[5] = (uint8_t)(length & 0xFF);
  output[6] = (uint8_t)((length >> 8) & 0xFF);

  if (length && payload)
    for (size_t i = 0; i < length; ++i)
      output[7 + i] = payload[i];

  return frame_size;
}
