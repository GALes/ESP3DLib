/*
  serial2socket.cpp -  serial 2 socket functions class

  Copyright (c) 2014 Luc Lebosse. All rights reserved.

  This library is free software; you can redistribute it and/or
  modify it under the terms of the GNU Lesser General Public
  License as published by the Free Software Foundation; either
  version 2.1 of the License, or (at your option) any later version.

  This library is distributed in the hope that it will be useful,
  but WITHOUT ANY WARRANTY; without even the implied warranty of
  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
  Lesser General Public License for more details.

  You should have received a copy of the GNU Lesser General Public
  License along with this library; if not, write to the Free Software
  Foundation, Inc., 51 Franklin St, Fifth Floor, Boston, MA  02110-1301  USA
*/

//#define ESP_DEBUG_FEATURE DEBUG_OUTPUT_SERIAL0
#include "../../include/esp3d_config.h"

#if defined(ESP3DLIB_ENV) && COMMUNICATION_PROTOCOL == SOCKET_SERIAL
#include <Arduino.h>
#include "serial2socket.h"
#include "../../core/esp3doutput.h"
#include "../../core/commands.h"

Serial_2_Socket Serial2Socket;

// Ring size: one slot more than the capacity, so head == tail means empty
#define S2S_RXRING (S2S_RXBUFFERSIZE + 1)
// The host task never waits longer than this for the TX buffer
#define S2S_LOCK_TIMEOUT_MS 10

Serial_2_Socket::Serial_2_Socket()
{
    // Static mutexes: no heap needed, so this is safe in a global constructor
    _TXmutex = xSemaphoreCreateMutexStatic(&_TXmutexBuffer);
    _RXmutex = xSemaphoreCreateMutexStatic(&_RXmutexBuffer);
    end();
}
Serial_2_Socket::~Serial_2_Socket()
{
    end();
}
void Serial_2_Socket::begin(long speed)
{
    end();
}

void Serial_2_Socket::enable(bool enable)
{
    _started = enable;
}

// Called from the ESP3DLib task (uploads, firmware update)
void Serial_2_Socket::pause(bool state)
{
    _paused = state;
    if (_paused) {
        // Drop what is pending, as before. The host no longer reads RX while paused.
        if (xSemaphoreTake(_TXmutex, pdMS_TO_TICKS(S2S_LOCK_TIMEOUT_MS)) == pdTRUE) {
            _TXbufferSize = 0;
            _flushrequested = false;
            xSemaphoreGive(_TXmutex);
        }
        if (xSemaphoreTake(_RXmutex, pdMS_TO_TICKS(S2S_LOCK_TIMEOUT_MS)) == pdTRUE) {
            _RXhead = _RXtail;
            xSemaphoreGive(_RXmutex);
        }
    } else {
        _lastflush = millis();
    }
}

bool Serial_2_Socket::isPaused()
{
    return _paused;
}

// Only called before the tasks use the object (constructor), so no locking
void Serial_2_Socket::end()
{
    _TXbufferSize = 0;
    _flushrequested = false;
    _RXhead = 0;
    _RXtail = 0;
    _started = false;
    _paused = false;
    _lastflush = millis();
}

long Serial_2_Socket::baudRate()
{
    return 0;
}

bool Serial_2_Socket::started()
{
    return _started;
}

Serial_2_Socket::operator bool() const
{
    return true;
}

int Serial_2_Socket::available()
{
    if (_paused || !_started) {
        return 0;
    }
    const uint16_t head = _RXhead, tail = _RXtail;
    return (head + S2S_RXRING - tail) % S2S_RXRING;
}


size_t Serial_2_Socket::write(uint8_t c)
{
    if (!_started || _paused) {
        return 1;
    }
    return write(&c,1);
}

// Runs in the host's task (Marlin's loop). It must never wait on the network,
// so it only copies into the TX buffer. handle() sends from the ESP3DLib task.
// Output that doesn't fit, or that can't get the buffer quickly, is dropped.
size_t Serial_2_Socket::write(const uint8_t *buffer, size_t size)
{
    if(buffer == NULL || size == 0 || !_started || _paused) {
        return size;
    }
    if (xSemaphoreTake(_TXmutex, pdMS_TO_TICKS(S2S_LOCK_TIMEOUT_MS)) != pdTRUE) {
        return size;
    }
    if (_TXbufferSize == 0) {
        _lastflush = millis();
    }
    const size_t room = S2S_TXBUFFERSIZE - _TXbufferSize;
    const size_t n = size < room ? size : room;
    memcpy(&_TXbuffer[_TXbufferSize], buffer, n);
    _TXbufferSize += n;
    if (memchr(buffer, '\n', n) || memchr(buffer, '\r', n)) {
        _flushrequested = true;
    }
    xSemaphoreGive(_TXmutex);
    return size;
}

int Serial_2_Socket::peek(void)
{
    if (available() > 0) {
        __sync_synchronize();
        return _RXbuffer[_RXtail];
    }
    return -1;
}

// Producer side: ESP3DLib task (web, gcode host). Only moves _RXhead.
// Rejects a command that doesn't fit whole, as before.
bool Serial_2_Socket::push (const uint8_t *buffer, size_t size)
{
    if (buffer == NULL || size == 0 || !_started || _paused) {
        return false;
    }
    if (xSemaphoreTake(_RXmutex, pdMS_TO_TICKS(S2S_LOCK_TIMEOUT_MS)) != pdTRUE) {
        return false;
    }
    uint16_t head = _RXhead;
    const uint16_t used = (head + S2S_RXRING - _RXtail) % S2S_RXRING;
    if (size > (size_t)(S2S_RXBUFFERSIZE - used)) {
        xSemaphoreGive(_RXmutex);
        return false;
    }
    for (size_t i = 0; i < size; i++) {
        _RXbuffer[head] = buffer[i];
        head = (head + 1) % S2S_RXRING;
    }
    __sync_synchronize();   // Data before index
    _RXhead = head;
    xSemaphoreGive(_RXmutex);
    return true;
}

// Consumer side: the host task (Marlin's loop). Only moves _RXtail.
int Serial_2_Socket::read(void)
{
    if (!_started || _paused) {
        return -1;
    }
    const uint16_t tail = _RXtail;
    if (tail == _RXhead) {
        return -1;
    }
    __sync_synchronize();   // Index before data
    const int v = _RXbuffer[tail];
    __sync_synchronize();   // Data read before the slot is given back
    _RXtail = (tail + 1) % S2S_RXRING;
    return v;
}

// Called from the ESP3DLib task
void Serial_2_Socket::handle()
{
    handle_flush();
}

void Serial_2_Socket::handle_flush()
{
    dispatch_tx();
}

// May be called from any task, including the host's: only ask the ESP3DLib task to send
void Serial_2_Socket::flush(void)
{
    _flushrequested = true;
}

// ESP3DLib task only. Takes the complete lines out of the TX buffer and dispatches
// them one line at a time, like the old flush on each end of line.
void Serial_2_Socket::dispatch_tx()
{
    if (_TXbufferSize == 0 || !_started || _paused) {
        return;
    }
    const bool timeout = (millis() - _lastflush) > S2S_FLUSHTIMEOUT;
    const bool pressure = _TXbufferSize >= S2S_TXBUFFERSIZE / 2;
    if (!_flushrequested && !timeout && !pressure) {
        return;
    }
    if (xSemaphoreTake(_TXmutex, pdMS_TO_TICKS(S2S_LOCK_TIMEOUT_MS)) != pdTRUE) {
        return;
    }
    const uint16_t size = _TXbufferSize;
    uint16_t len = size;
    // Keep a partial line for later, unless it has waited too long or there is no room
    while (len > 0 && _TXbuffer[len - 1] != '\n' && _TXbuffer[len - 1] != '\r') {
        len--;
    }
    if (len == 0 && (timeout || pressure || _flushrequested)) {
        len = size;
    }
    if (len == 0) {
        xSemaphoreGive(_TXmutex);
        return;
    }
    memcpy(_TXsendbuffer, _TXbuffer, len);
    if (len < size) {
        memmove(_TXbuffer, &_TXbuffer[len], size - len);
    }
    _TXbufferSize = size - len;
    _flushrequested = false;
    _lastflush = millis();
    xSemaphoreGive(_TXmutex);

    ESP3DOutput output(ESP_SOCKET_SERIAL_CLIENT);
    size_t start = 0;
    for (size_t i = 0; i < len; i++) {
        const uint8_t c = _TXsendbuffer[i];
        if (c == '\n' || c == '\r' || i + 1 == len) {
            // process() reads the line as a C string
            const uint8_t saved = _TXsendbuffer[i + 1];
            _TXsendbuffer[i + 1] = 0;
            esp3d_commands.process(&_TXsendbuffer[start], i + 1 - start, &output);
            _TXsendbuffer[i + 1] = saved;
            start = i + 1;
        }
    }
}

#endif // ESP3DLIB_ENV
